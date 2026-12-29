#pragma once
// 发动机声实时合成。纯 C++，不依赖引擎；游戏与 stage3/sound_test 编译同一份源码。
// 按点火事件产生排气脉冲 → 每缸歧管 → 集合处 → 左右排汇合 → 催化/涡轮 → 膨胀腔消音器 → 尾管辐射，全部用双向波导计算；
// 进气、机械、涡轮、回火各为独立声层。怠速与断油转速由调用方从车辆 Spec 填入，不写在声学参数表里。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace sas
{
constexpr float Pi = 3.14159265f;
inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
inline float satf(float v) { return clampf(v, 0, 1); }
inline float mixf(float a, float b, float t) { return a + (b - a) * t; }

struct Rng { uint32_t s = 1; uint32_t n() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; } float u() { return float(n() >> 8) * (1.f / 16777216.f); } float b() { return u() * 2 - 1; } float g() { return (u() + u() + u() + u() - 2) * 1.732f; } };   // u 0~1，b −1~1，g 近似正态
struct LP1 { float a = 1, z = 0; void set(float f, float sr) { a = 1 - std::exp(-2 * Pi * std::min(f, sr * .45f) / sr); } float operator()(float x) { return z += a * (x - z); } };
/** 梯形积分状态变量滤波器：调参时不爆音 */
struct Svf
{
	float k = 1, a1 = 1, a2 = 0, a3 = 0, s1 = 0, s2 = 0, v1 = 0, v2 = 0;
	void set(float f, float q, float sr) { const float g = std::tan(Pi * std::min(f, sr * .45f) / sr); k = 1 / q; a1 = 1 / (1 + g * (g + k)); a2 = g * a1; a3 = g * a2; }
	void run(float x) { const float v3 = x - s2; v1 = a1 * s1 + a2 * v3; v2 = s2 + a2 * s1 + a3 * v3; s1 = 2 * v1 - s1; s2 = 2 * v2 - s2; }
	float bp(float x) { run(x); return v1 * k; } float lp(float x) { run(x); return v2; } float hp(float x) { run(x); return x - k * v1 - v2; }
};
struct Line
{
	std::vector<float> b; int w = 0, m = 0; void init(int n) { int c = 64; while (c < n) c *= 2; b.assign(size_t(c), 0.f); m = c - 1; w = 0; }
	void put(float x) { w = (w + 1) & m; b[size_t(w)] = x; }
	float get(float d) const { const int i = int(d); const float f = d - float(i); const float p = b[size_t((w - i) & m)], q = b[size_t((w - i - 1) & m)]; return p + (q - p) * f; }   // d ≥ 0
};

struct EngineSpec
{
	std::string id; int cyl = 4; bool rotary = false; std::vector<int> order, bank; float idle = 850, red = 7000;   // idle、red 来自车辆 Spec
	float runLen = .45f, runDiff = .08f, runDia = .038f, pipeLen = 1.4f, pipeDiff = 0, pipeDia = .055f, join = 1;   // 歧管长、缸间差、管径；集合后到汇合处长度、左右差、管径；join 0 双排独立 1 合一
	float cat = 0, turbine = 0, mid = 1.6f, tail = .5f, tailDia = .055f; float ch[3][3] = {}; int nCh = 0;   // 催化 0~1，涡轮平滑 0~1；膨胀腔：截面比、长、吸声
	float rasp = .5f, flow = .3f, rad = 500, cylVar = .06f, cycVar = .035f, idleVar = .13f, blow = 75;         // 波形变陡、气流噪声、辐射拐点、缸间差、循环差（全负荷/怠速）、脉冲宽（曲轴角）
	float inGain = .3f, inF[3] = { 180, 420, 900 }, inQ = 3, inDirect = .15f; float camRpm = 0, camGain = 0;     // 进气：增益、三个腔体频率、Q、直达；凸轮/进气道切换转速与增量
	float mech = .1f, whine = 0, fan = 0; int turbos = 0; float whistle = 0, wLo = 2500, wHi = 7500, bov = 0, wg = 0;   // 机械、齿轮啸叫、风扇；涡轮哨、泄压、独立废气旁通管
	float low = .5f, enh = .3f, eq[4][3] = {}; int nEq = 0; float level = 0;                                       // 低频层、低频谐波、频响（Hz dB Q）、总电平 dB
	float rich = .3f, popGain = .3f, dfco = .4f, burble = .2f, direct = .1f; float tipY = .4f;      // 回火：油气、强度、断油延迟秒（≥9 表示不断油）、咕噜、尾口直达；尾口横向位置
	static std::map<std::string, EngineSpec> load(const std::string& text);
};

/** 每帧（约 60 Hz）给一次；ramp 为到下一次更新的预计时间，合成器在此期间线性过渡 */
struct EngineIn { float rpm = 850, throttle = 0, load = 0, boost = 0, cut = 0, shift = 0, speed = 0, ramp = .017f; };   // load 为断油、换挡后的有效油门；cut 断油程度；shift 换挡断油中

class EngineSynth
{
public:
	void init(const EngineSpec& s, float sampleRate, uint32_t seed = 1);
	void set(const EngineIn& in);
	/** 输出：排气左右、车头一侧（进气+机械+涡轮）。覆盖写入 */
	void render(float* exL, float* exR, float* front, int n);
	const EngineSpec& spec() const { return S; }
	// 只读状态
	float egt = 300, fuel = 0, rpmNow = 850, crank = 0; int pops = 0; float popE = 0; double fired = 0; std::vector<float>* popLog = nullptr; double time = 0;
private:
	struct Ev { bool on = false; float deg = 0, amp = 0, disp = 0, width = 70, rise = .25f; int run = 0; float phase = 0, gain = 1; bool iOn = false; float iDeg = 0, iAmp = 0; };
	struct Seg { Line f, b; float d = 10, A = 1, loss = 1; LP1 lf, lb; float of = 0, ob = 0; };
	struct Run { Line f, b; float d = 10; LP1 l; float A = 1; int bank = 0; };
	struct Pop { bool on = false; float t = 0, amp = 0, rise = 0, dec = 0, nDec = 0, nAmp = 0; int bank = 0, where = 0; };
	void control(float dt); void fire(Ev& e); void pop(float e);
	EngineSpec S; float sr = 48000; Rng R; EngineIn I; float vRpm = 850, dRpm = 0, vThr = 0, vLoad = 0, vBoost = 0, vCut = 0, vSpeed = 0; int rampN = 0;
	float phase = 0, revs = 2, hunt = 0, huntV = 0; std::vector<Ev> E; std::vector<Run> Rn; std::vector<Seg> Sg[2]; int nBank = 1, nChain = 1, nSeg = 0; LP1 turb[2], catL[2], tailR[2], radH[2]; float Aj[2] = {}, pj[2] = {}, valve[16] = {};
	Svf inR[3], nzF[2], low2, enhB, eqF[4][2], mechB[2], bovB, whB, fanB, wgB, dcF[2], dcI, wgH; float eqG[4] = {}; LP1 inLp, popLp[2], bovL, wgL; Pop P[8];
	float film = 0, over = 0, refr = 0, tel = 0; bool telOn = false; float bovT = 9, bovA = 0, spin = 0, wPh = 0, gPh = 0, lastThr = 0, lvl = 1, cam = 0, mEnv = 0, lowE = 0, wgOn = 0, wj = 0, dRun = 70, dPipe = 90, dTail = 100, src[12] = {}, fr[12] = {}, nf[10] = {}; int blk = 0;
};
}
