#pragma once
// 车辆动力学模型。纯 C++，不依赖引擎；游戏与 stage3/physics_test 编译同一份源码。
// 单位 SI；坐标与引擎一致（x 前、y 右、z 上），叉积按代数式计算，绕 z 正转为右转。
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace sa
{
constexpr double G = 9.81, Pi = 3.14159265358979;
struct V3
{
	double x = 0, y = 0, z = 0;
	V3 operator+(const V3& b) const { return { x + b.x, y + b.y, z + b.z }; } V3 operator-(const V3& b) const { return { x - b.x, y - b.y, z - b.z }; }
	V3 operator*(double k) const { return { x * k, y * k, z * k }; } V3& operator+=(const V3& b) { x += b.x; y += b.y; z += b.z; return *this; }
	double dot(const V3& b) const { return x * b.x + y * b.y + z * b.z; } V3 cross(const V3& b) const { return { y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x }; }
	double len() const { return std::sqrt(dot(*this)); } V3 unit() const { const double l = len(); return l > 1e-9 ? *this * (1 / l) : V3{}; }
};
inline double clamp(double v, double a, double b) { return v < a ? a : v > b ? b : v; }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double sat(double v) { return clamp(v, 0, 1); }
/** 0~1 平滑过渡，两端斜率为 0 */
inline double smooth(double v) { v = sat(v); return v * v * (3 - 2 * v); }
inline double sgn(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }

struct Axle { double x = 0, y = 0, r = .32, w = .2, bump = .05; };
enum class Drive { FF, RWD, AwdRear, AwdCenter, AwdFront };

struct Spec
{
	std::string id; double mass = 1400, a = 1.3, b = 1.3, h = .5; V3 I{ 500, 2000, 2000 }; double L = 4.4, W = 1.8, H = 1.4;
	double mu[2] = { 1, 1 }, freq[2] = { 1.8, 1.8 }, CdA = .65, ClA[2] = {}; std::vector<double> gears; double final = 4, reverse = 3.5, red = 7000, idle = 850; bool turbo = false;
	std::vector<std::pair<double, double>> torque; Drive drive = Drive::RWD; double centerCap = 0; int diff = 0; double preload = 0, lock = 0, vmax = 0; Axle ax[2]; double ref0100 = 0, refTop = 0;
	double maxLock = 38 * Pi / 180;
	// 以下为逐车实测或估算参数（physics.txt 新增键），缺省值等同旧模型，旧文件仍能读
	double mux = 1, slipK = .105, slipA[2] = { .125, .125 }, relax[2] = { .35, .35 }, loadSens[2] = { .11, .11 };   // 纵/横抓地比；峰值滑移率与侧偏角；松弛长度；载荷敏感度
	double spring[2] = {}, rollGrad = 0, rollFront = 0;                       // 轮端刚度 N/m；侧倾梯度 °/g；前轴侧倾刚度占比
	double shift = .13, engineI = 0, eff = .88, converter = 1;                 // 换挡动力中断 s；发动机与飞轮惯量 kg·m²；传动效率；液力变矩器失速增扭比（1 为普通离合）
	double naShare = .55, spoolTau = .35, spoolRpm = 0;                       // 涡轮：没有增压时的扭矩份额、转子加速时间常数、对应转速
	double steerRatio = 15.5, steerTurns = 2.8, steerAssist = .7, torqueSteer = 0, rearLat = 0, rearLon = 0;   // 转向比、打满圈数、助力比例；左右半轴不等长折算的主销力臂差 m；后悬柔性转向 rad/kN（侧向力、制动或拖滞力让后轮外倾向张开，越大越容易松油甩尾）
	double brakeMax[2] = {}, brakeHeat[2] = {}, brakeFade = 420;               // 每轮制动力矩上限 N·m、热容 J/K、开始衰退的温度 °C
	double refBrake = 0, refLat = 0, refTurn = 0; bool refAbs = true;                             // 实车对照：100-0 m、侧向 g、转弯直径 m（只供离线验收）
	double wb() const { return a + b; }
	double engineTorque(double rpm) const;
	static std::map<std::string, Spec> load(const std::string& text);
};

struct Ray { bool hit = false; double t = 0; V3 n{ 0, 0, 1 }; double mu = 1; V3 vel; };
using RayFn = std::function<Ray(const V3& from, const V3& dir, double len)>;

struct Body { V3 p; V3 f{ 1, 0, 0 }, r{ 0, 1, 0 }, u{ 0, 0, 1 }; V3 v, w; };   // p 为重心
struct Input { double steer = 0; double throttle = 0, brake = 0; bool handbrake = false; int shift = 0; double clutch = 0; bool keepGear = false; };   // clutch 离合踏板 0~1，踩下分开；keepGear 漂移中自动挡不因空转断油或松油升挡，车速到该挡红线仍升；转速还够就不降挡。steer 为前轮转角，弧度，右为正
enum class Mode { Stable, Sport, Off };

/** 胎面热量与摩擦，取自真车漂移实测辨识（丰田 Supra A90，胎面红外测温，arXiv 2407.12989 式 20–22 与表 I）；原文是整根后轴，这里每轮一半。拟合数据约 30～80 °C，范围外不外推 */
constexpr double TyreCold = 30, TyreHot = 80, TyreHeatCap = 4905. / 2, TyreCool = 762. / 2, TyreShare = .5, TyreRoll = .01;   // 起始与环境温度、上限 °C；热容 J/K；散热 W/K；滑动功率进轮胎的份额；滚动阻力系数
/** 相对起始温度的抓地。slide=0 取峰值附近的实测曲线（arXiv 2305.18422 图 26，30～70 °C），slide=1 取完全滑动时的实测直线（arXiv 2407.12989，30～80 °C）；范围外不外推 */
inline double tyreGrip(double temp, double slide) { const double x = clamp(temp, TyreCold, 70) - TyreCold, peak = 1 - (1.675e-3 * x + 4.125e-5 * x * x) / 1.228, full = 1 - 3.967e-3 * (clamp(temp, TyreCold, TyreHot) - TyreCold) / .951; return lerp(peak, full, slide); }

struct Wheel { double omega = 0, angle = 0, comp = 0, compV = 0, fz = 0, fx = 0, fy = 0, kappa = 0, alpha = 0, steer = 0, slip = 0, abs = 1, tcs = 0, esc = 0; bool contact = false; V3 point, normal{ 0, 0, 1 }; double mu = 1; V3 gvel;
	double slipX = 0, slipY = 0, heat = 0; double temp = TyreCold; };   // 只读输出，不参与计算：接地点纵向/横向滑动速度 m/s，累计滑动摩擦功 J（重置归零）。temp 参与计算：胎面温度 °C

class Vehicle
{
public:
	Spec s; Wheel w[4]; Mode mode = Mode::Off; bool abs = false, tcs = false, autoGear = true;   // 电子系统默认全关，由玩家打开
	double grip = 1;   // 轮胎等级（原厂 1，性能街胎约 1.12），只乘在轮胎抓地上
	double engine = 90, boost = 0, clutch = 0, shiftT = 0, limitT = 0; int gear = 1; double tcCut = 1; bool tcActive = false, absActive = false, escActive = false;
	/** 新增只读状态：turbo 涡轮转子转速 0..1（收油后靠惯性慢慢降，boost 是进气管增压、收油立刻泄掉）；load 实际节气门 0..1（换挡、断油为 0）；cutRev 断油中；
	 *  steerTorque 方向盘手上力矩 N·m；brakeTemp 每轮制动盘温度 °C；brakeK 每轮热衰退系数 */
	double turbo = 0, load = 0, steerTorque = 0, brakeTemp[4] = { 40, 40, 40, 40 }, brakeK[4] = { 1, 1, 1, 1 }; bool cutRev = false;
	void init(const Spec& x); void reset();
	/** 推进一个物理步，返回重心处的合力与合力矩（世界坐标） */
	void step(double dt, const Body& b, const Input& in, const RayFn& ray, V3& F, V3& T);
	double rpm() const { return engine * 30 / Pi; } int contacts() const { int n = 0; for (auto& x : w) n += x.contact; return n; }
	/** 供输入层与仪表使用。没有“是否漂移”的标记：漂移就是后轮侧偏角越过峰值后的受力结果。
	 *  frontDir/rearDir 前后轴实际行进方向与车头的夹角；slide 后轮侧偏角越过峰值的程度，0 为抓地，1 为到两倍峰值，由上一步轮胎状态算出的连续量 */
	double dBeta = 0, vx = 0, vy = 0, yaw = 0, beta = 0, frontDir = 0, rearDir = 0, slide = 0, axG = 0, ayG = 0;
	double kSpring[2] = {}, cBump[2] = {}, cReb[2] = {}, arb[2] = {}, Iw[2] = {}, Fs[2] = {}, brakeT[2] = {}, handT = 0; double upCool = 0;
	double ratio() const { return gear == 0 ? 0 : (gear < 0 ? -s.reverse : s.gears[gear - 1]) * s.final; }
private:
	void gearbox(double dt, const Input& in, double speed); void assists(double dt, const Input& in); double prevBeta = 0, rearToe[2] = {};
};
}
