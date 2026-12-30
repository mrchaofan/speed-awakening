#pragma once
// 整车与环境的混音核心：玩家发动机、轮胎、风、碰撞、换挡、车流、轻轨、环境底声、隧道混响、限幅。纯 C++，在音频线程运行，运行中不分配内存。
#include "SAEngineSynth.h"
#include <array>
#include <memory>

namespace sas
{
constexpr int MaxNpc = 6, MaxHit = 6;
struct WheelIn { float slip = 0, power = 0, omega = 0, load = 0, rough = 0; };   // 滑动速度 m/s、滑动功率 kW、轮周速度 m/s、相对静载、粗糙路面 0~1
struct NpcIn { int id = -1; float rpm = 900, load = 0, speed = 0, dist = 60, pan = 0, dop = 1, slip = 0, big = 0; };
struct HitIn { float energy = 0, pan = 0, dist = 5; int kind = 0; };                // 焦耳；kind 0 车身对硬物 1 车对车 2 塑料/锥桶 3 钢管护栏 4 换挡 5 手刹拉起 6 手刹放下
struct MixIn
{
	EngineIn eng; float dist = 6, pan = 0, behind = 1, inside = 0, enclosed = 0, wall = 12;   // 听者到车距离、左右、是否在车后(1 车后 −1 车头)、座舱视角、顶盖封闭度、侧墙距离
	WheelIn w[4]; float speed = 0, scrape = 0; NpcIn npc[MaxNpc]; float train = 0, trainPan = 0, trainV = 0, trainDop = 1, river = 0, city = .5f, night = 0; float rain = 0, rainRoof = 0, siren = 0, sirenPan = 0, sirenDop = 1;   // 雨势；雨打车顶（驾驶舱里）；最近一辆警车的警笛响度、左右、多普勒
	float vMaster = 1, vEngine = 1, vSfx = 1, car = 1, amb = 1; bool off = false;   // car、amb：菜单与片头的淡入淡出目标
};

class Mixer
{
public:
	void init(float sampleRate);
	void setEngine(std::unique_ptr<EngineSynth>& e) { next.swap(e); }                  // 换车：旧声淡出后换入；换下来的由调用方取回释放
	std::unique_ptr<EngineSynth> old; bool wantOld() const { return bool(old); }
	void set(const MixIn& in); void hit(const HitIn& h);
	void render(float* out, int frames);                                               // 交错立体声
	const EngineSynth* engine() const { return eng.get(); }
	float peak = 0, reduce = 0; float* tap = nullptr; int tapN = 0, tapMax = 0;                                                         // 限幅前峰值、最大压低量 dB
	static constexpr int Lat = 96;
private:
	struct Tyre { float ph = 0, f = 700, j = 0, a = 0, amp = 0, rub = 0; Svf r1, r2, n; };
	struct Npc { int id = -1; float ph = 0, g = 0, gT = 0, pan = 0, rpm = 900, load = 0, sp = 0, slip = 0, big = 0, dop = 1, amp = 1, env = 0, lpA = .3f, tp = 0; Svf body, res, tyre, sq; LP1 lp; };
	struct Hit { bool on = false; float t = 0, a = 0, pan = 0, thud = 0, nz = 0, nd = .03f; int n = 0; float s1[7] = {}, s2[7] = {}, c1[7] = {}, c2[7] = {}, g[7] = {}; LP1 lp; Svf b; };
	/** 撞车：低频闷响 + 钣金逐处屈曲的咔嗒声（能量按幂律分布、成串出现）+ 塑料碎裂 + 高能量时的玻璃碎裂与碎片落地。每次撞击的板件频率、咔嗒的时刻与大小都随机，不会两次一样 */
	struct Crash
	{
		static constexpr int Nm = 16, Ns = 4; bool on = false; float t = 0, end = 1, a = 0, pan = 0, e = 0, crush = .1f, glass = 0, dens = 0, rail = 0, burst = 0, env = 0, push = 0; float s1[Nm] = {}, s2[Nm] = {}, c1[Nm] = {}, c2[Nm] = {}, g[Nm] = {}; float h1[Ns] = {}, h2[Ns] = {}, k1[Ns] = {}, k2[Ns] = {}; int hn = 0; Svf low, mid, hi; LP1 body, top;
	};
	void crash(const HitIn& h); float crash(Crash& c);
	void block(float* out, int n);
	std::unique_ptr<EngineSynth> eng, next; float sr = 48000, swap = 1; Rng R; MixIn I; std::array<float, 64> eL{}, eR{}, eF{};
	Tyre T[4]; Npc N[MaxNpc]; Hit H[MaxHit]; Crash K[MaxHit]; Svf rollB[2], windB[2], whis, scr, scr2, cabB[2], riv[2], cit[2], rainB[2], roofB, sirB, trB[2], trW; LP1 windL[2], frontL, inL[2], revLp[4], ambL[2], rollL[2], citM[2]; Line fdn[4], ap[2], er;
	float gM = 0, gE = 0, gS = 0, gCar = 0, gAmb = 0, sEnc = 0, sIn = 0, sPan = 0, sDist = 6, sBeh = 1, sWall = 12, sSpeed = 0, sScr = 0, sTr = 0, sTrP = 0, sRiv = 0, sCit = 0, sRain = 0, sRoof = 0, sSir = 0, sSirP = 0, sirT = 0, sirPh = 0, dropA = 0, gust = 0, gustV = 0, swell[2] = { .5f, .5f }, trPh = 0, trF = 0, lim = 1, crk = 0, hold = 1, limA = 0; int holdN = 0;
	std::array<float, Lat * 2> dl{}; int dw = 0;
};
}
