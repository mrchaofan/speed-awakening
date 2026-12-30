#pragma once
// 输入层：把按键或摇杆变成前轮转角与踏板。纯 C++，不依赖引擎。
// 顺序：死区与曲线 → 按车速与前轮滑移缩放范围 → 限速（打方向与归零两套速率）→ 前轮转角。键盘与手柄同一套流程，参数各自一组。
// 侧滑时玩家自己按着反打方向，可用转角与打方向速率才放大，放大多少由后轮滑移角与车速连续算出；滑移角没越过后胎峰值就不放大。
// 松开就归零，归零比打方向快。只读车辆状态，从不写回；不补油，没按的键不产生动作，车往哪走全由物理模拟决定。
// 油门踩多少就是多少。侧滑还没结束时重新踩油，离合短暂分开让发动机先冲上去，后轮马上空转；侧滑中自动挡不因松油或空转升挡。没有侧滑时这两条都不起作用。
#include <algorithm>
#include <cmath>
#include "SAVehicleModel.h"

namespace sa
{
struct Telemetry { double vx = 0, vy = 0, yaw = 0, beta = 0, frontDir = 0, wheelbase = 2.6, maxLock = 38 * Pi / 180, mu = 1, ratio = 15.5, peak = .108, rearDir = 0, rearPeak = .108, spin = 0; bool rearDriven = true, hand = false; double over = 0, room = 0; };   // spin 车头转得比行车路线多出的角速度 rad/s，稳定过弯时为 0； frontDir/rearDir 前后轴实际行进方向（后轴的就是后轮滑移角）；ratio 转向比；peak/rearPeak 前后胎峰值侧偏角
/** over 发动机转速折算到后轮的线速度比车速高多少 m/s，room 到红线最多能高多少 */
inline Telemetry telemetry(const Vehicle& c) { const double k = c.s.ax[1].r / std::max(std::abs(c.ratio()), 1.); return { c.vx, c.vy, c.yaw, c.beta, c.frontDir, c.s.wb(), c.s.maxLock, (c.s.mu[0] + c.s.mu[1]) / 2 * c.grip, c.s.steerRatio, c.s.slipA[0] * .87, c.rearDir, c.s.slipA[1] * .87, -c.dBeta, c.s.drive != Drive::FF && c.s.drive != Drive::AwdFront, false, c.engine * k - std::abs(c.vx), c.s.red * .97 * Pi / 30 * k - std::abs(c.vx) }; }

/** 一种设备的转向响应。时间都是“整个可用范围”走完所需秒数，低速值 → 高速值 */
struct SteerResponse { double rise[2], fall[2], soft[2], softTime; };   // rise 打方向，按车速三次方过渡，市区车速几乎不放慢；fall 松手归零（比 rise 短）；soft 刚按下时的速率比例，高速更小，点按更细，softTime 秒后到全速

class DriverInput
{
public:
	// 可调参数。键盘只有 0/1，用时间换精度；摇杆本身有深浅，只做很轻的限速
	SteerResponse key{ { .11, .49 }, { .08, .09 }, { .80, .30 }, .08 }, stick{ { .09, .22 }, { .06, .08 }, { 1, 1 }, .01 };
	double speedScale = 1;                                      // 设置里的“键盘转向速度”，只影响按下，不影响归零
	double fullBelow = 7, blendTo = 13;                         // m/s：低于前者能打满舵；到后者完全按抓地范围
	double fastFrom = 17, fastTo = 55, fastPeak = .60;          // m/s：高速把峰值侧偏的余量收到这个比例，微调更细
	double slideFrom = 1, slideTo = 2.2;                        // 后轮滑移角是峰值的几倍时开始放大、放满
	double slideGain = .6, fullFrom = 1.3, fullTo = 2.4;        // 反打放大力度：刚越过峰值时只有这么多；滑移角到峰值的 fullFrom~fullTo 倍时增到 1，前轮能越过行进方向一份余量。力度不到 1，滑移大时前轮转不到行进方向，按死反打也没有回正的力
	double spinLag = .3, spinStop = 1.2, keepSoft = 2;        // 收小转角的时机：按此刻甩回的角速度估出还会转过多少角（反应时间 s、横摆能减速多快 rad/s²），剩下的滑移角比它多出 keepSoft 倍峰值以上就先不收，保住“前轮对准行进方向”；快要转过头了才收到底
	double spinFrom = .4, spinTo = .9, slideFade = .6;         // 侧滑收回时车头往反打方向甩得太快就收小转角：多余转速是抓地极限转速的几倍时开始、收完；侧滑过后几秒内有效
	double gripSlip = 1, inFloor = .35, capFrom = 7, capAt = 16;   // m/s：前轮滑移封顶从 capFrom 起逐渐生效，到 capAt 完全生效；前轮滑移最多到峰值的几倍；车尾外甩时往弯内至少还留多少转角
	double catchRise = .10;                                     // 反打时高速打满所需秒数：救车不能慢
	double slideRate = .25;                                     // 放满时打方向再快多少；高速减到四成
	double throttleUp = .11, throttleDown = .07, brakeUp = .11, brakeDown = .07, pedalCurve = 1.15;   // 踏板全行程时间；行程到开度前浅后深
	double padDead = .10, padCurve = 1.45;

	double react = .3, holdAngle = 30 * Pi / 180;               // 反应时间 s；常用漂移角。两者定出“侧滑到什么程度算完全滑开”

	double kickTime = .2, kickSlip = .7;                        // 弹离合：最多分开多久 s；让转速比车速高出“稳住此刻滑移角所需空转量”的几倍就接合。手感取值
	double clutch = 0, kick = 9, kickTo = 0; bool keepGear = false, gas = false;   // 离合踏板；重新踩油后过了多久、目标空转 m/s
	double recent = 0;                                          // 最近侧滑的程度 0~1，由后轮滑移角算出，随时间消退；没滑过就是 0，正常驾驶不受影响
	double steer = 0, held = 0, throttle = 0, brake = 0, throttleK = 0, brakeK = 0; bool pad = false;
	void reset() { kick = 9; kickTo = clutch = 0; keepGear = gas = false; recent = steer = held = throttle = brake = throttleK = brakeK = from = prev = 0; pad = false; }

	/** 高速把峰值侧偏的余量收窄 */
	double margin(const Telemetry& t) const { return t.peak * lerp(1, fastPeak, sat((std::abs(t.vx) - fastFrom) / (fastTo - fastFrom))); }
	/** 抓地行驶时 100% 输入对应的前轮转角：随车速与抓地缩小，左右相同 */
	double base(const Telemetry& t) const
	{
		const double v = std::abs(t.vx), low = t.maxLock * (1 - smooth((v - fullBelow) / (blendTo - fullBelow)));
		return std::min(t.maxLock, std::max(low, std::atan(t.wheelbase * t.mu * G / std::max(v * v, 1.)) + margin(t)));
	}
	/** 往 dir 方向抓地行驶可用的转角：在 base 之内，再按前轴此刻的行进方向封顶，前轮滑移不超过峰值，多打不会多出抓地力。低速不限 */
	double gripRange(const Telemetry& t, double dir) const
	{
		const double b = base(t), k = sat((std::abs(t.vx) - capFrom) / (capAt - capFrom)); return t.vx <= 0 ? b : lerp(b, clamp(dir * t.frontDir + t.peak * gripSlip, b * inFloor, b), k);
	}
	/** 反打放大的权重 0~1：dir 是反打方向（车尾往哪滑就往哪打）才有，随后轮滑移角平滑增长；低速与倒车渐隐 */
	double counter(const Telemetry& t, double dir) const { return smooth((dir * t.rearDir / t.rearPeak - slideFrom) / (slideTo - slideFrom)) * smooth((t.vx - 2) / 4); }
	/** 往 dir 方向 100% 输入对应的前轮转角。放满时朝“前轮对准行进方向再加一份随车速收窄的余量”靠近，靠近多少由 slideGain 起、随滑移角增到 1 */
	double range(const Telemetry& t, double dir) const
	{
		const double q = dir * t.rearDir / t.rearPeak, g = lerp(slideGain, 1, smooth((q - fullFrom) / (fullTo - fullFrom)));
		const double b = gripRange(t, dir), r = std::min(t.maxLock, b + g * counter(t, dir) * std::max(dir * t.frontDir + margin(t) - b, 0.));
		const double w = std::max(dir * t.spin, 0.), keep = clamp(dir * t.frontDir, 0, r) * smooth((q - w * (spinLag + w / (2 * spinStop)) / t.rearPeak) / keepSoft);
		return lerp(r, keep, recent * smooth((dir * t.spin * std::abs(t.vx) / (t.mu * G) - spinFrom) / (spinTo - spinFrom)));   // 只减不加，不会往另一边打
	}

	static double speed(const Telemetry& t) { return std::max(std::hypot(t.vx, t.vy), 1.); }
	/** 反应时间内车头按极限转向角速度能转过的角度 */
	double reactAngle(const Telemetry& t) const { return react * t.mu * G / speed(t); }
	/** 算作完全滑开的后轮滑移角：后轮峰值再加反应时间内会多出的角度，也不小于“前轮用尽抓地也必须反打”的角度；低速时这两个角度很大，最多取到峰值与目标漂移角的正中 */
	double slideFull(const Telemetry& t) const { return std::min(std::max(t.rearPeak + reactAngle(t), t.peak + t.wheelbase * t.mu * G / (speed(t) * speed(t))), (t.rearPeak + holdAngle) / 2); }
	/** 侧滑还没结束的程度 0~1：后轮滑移角回到峰值以内为 0，到 slideFull 为 1 */
	double sliding(const Telemetry& t) const { return t.rearDriven && !t.hand && t.vx > 2 ? smooth((std::abs(t.rearDir) - t.rearPeak) / std::max(slideFull(t) - t.rearPeak, .02)) * smooth((t.vx - 2) / 4) : 0; }

	/** 键：-1/0/1 与 0/1；摇杆与扳机为模拟量。返回前轮转角（弧度，右为正），踏板存于 throttle/brake。keySteer 取中间值时按无死区的摇杆处理，只有测试驾驶员会这样用 */
	double update(double dt, double keySteer, double keyThrottle, double keyBrake, double padSteer, double padThrottle, double padBrake, const Telemetry& t)
	{
		recent = std::max(recent - dt / slideFade, smooth(std::abs(t.rearDir) / t.rearPeak - 1) * smooth((std::abs(t.vx) - 2) / 4));
		// 1 归一化：死区重新缩放 → 响应曲线
		double x = keySteer; if (keySteer != 0) pad = std::abs(keySteer) < 1; else if (std::abs(padSteer) > padDead) { pad = true; x = std::copysign(std::pow(sat((std::abs(padSteer) - padDead) / (1 - padDead - .03)), padCurve), padSteer); }
		const SteerResponse& R = pad ? stick : key; const double fast = sat((std::abs(t.vx) - 6) / 30);
		// 2 按车速缩放成目标转角
		const double key1 = x != 0 ? (x > 0 ? 1 : -1) : (steer > 0 ? 1 : -1), goal = x * range(t, key1);
		const double dir = goal != 0 ? (goal > 0 ? 1 : -1) : key1, u = range(t, dir);
		// 3 限速：往外打用 rise，往中位走用 fall
		if (dir != prev || x == 0) held = 0; held += dt; prev = x != 0 ? dir : 0; double left = dt;
		if (steer != 0 && (goal * steer <= 0 || std::abs(goal) < std::abs(steer)))
		{
			from = std::max(from, std::abs(steer)); const double r = std::max(from, u * .5) / lerp(R.fall[0], R.fall[1], fast), end = goal * steer > 0 ? goal : 0, need = std::abs(steer - end) / r;   // 从松手时的角度匀速归零，多大角度都在 fall 之内到
			if (need > left) { steer += (end > steer ? r : -r) * left; left = 0; } else { steer = end; left -= need; from = 0; }
		}
		else from = 0;
		if (left > 0 && std::abs(goal) > std::abs(steer))
		{
			const double q = sat(held / R.softTime); const double c = counter(t, dir); double r = u / lerp(R.rise[0], lerp(R.rise[1], std::min(R.rise[1], catchRise), c), fast * fast * fast) * lerp(lerp(R.soft[0], R.soft[1], fast), 1.15, q * q); r *= 1 + slideRate * lerp(1, .4, fast) * c; if (!pad) r *= speedScale * lerp(std::sqrt(clamp(15.5 / std::max(t.ratio, 8.), .7, 1.4)), 1, fast * fast * fast);   // 转向比：快齿条的车手感更快；高速时各车都按稳定所需的速率
			steer = std::abs(goal - steer) <= r * left ? goal : steer + dir * r * left;
		}
		// 踏板：按下渐入，松开立即归零
		auto go = [&](double& y, double k, double up, double down) { y = k > y ? std::min(y + dt / up, k) : std::max(y - dt / down, k); };
		auto trig = [](double y) { return sat((y - .04) / .94); };
		// 侧滑中重新踩油：离合短暂分开，发动机空载冲上去再接合，靠飞轮惯性让后轮立刻空转。只由踩油这一下触发；滑移角越小冲得越少，回到抓地就没有
		const bool on = std::max(keyThrottle, trig(padThrottle)) > .1; const double sl = sliding(t); keepGear = t.rearDriven && recent > 0;   // 侧滑中与刚侧滑过（含左右换向、角度短暂归零）不因空转或松油升挡，转速还够也不降挡
		if (on && !gas) { kick = 0; kickTo = sl * kickSlip * std::min(std::abs(t.vx) * std::tan(std::min(std::abs(t.rearDir), .7)), t.room); } gas = on;
		if (!on || kickTo < .3 || t.over >= kickTo) kick = 9; clutch = kick < kickTime ? 1 : 0; kick += dt; if (clutch > 0) throttleK = std::max(throttleK, std::min(keyThrottle, throttleK + dt / .03));
		go(throttleK, keyThrottle, throttleUp, throttleDown); go(brakeK, keyBrake, brakeUp, brakeDown);
		throttle = std::max(std::pow(throttleK, pedalCurve), std::pow(trig(padThrottle), 1.25)); brake = std::max(std::pow(brakeK, pedalCurve), std::pow(trig(padBrake), 1.15));
		return steer;
	}
private:
	double prev = 0, from = 0;
};

/** 测试驾驶员：想要的前轮转角 → 模拟量输入，和推摇杆一样 */
inline double steerStick(double want, const DriverInput& d, const Telemetry& t) { return clamp(want / std::max(d.range(t, want < 0 ? -1 : 1), 1e-4), -.999, .999); }
/** 测试驾驶员：只用 0/1 按键点按去凑平均转角（松手会归零，偏小了就再点、点久些），每次按下或松开至少 50 ms，和键盘玩家一样 */
struct TapSteer
{
	double lack = 0, at = 0, key = 0;
	double update(double dt, double want, const DriverInput& d, const Telemetry& t)
	{
		const double u = d.range(t, want < 0 ? -1 : 1); lack = clamp(lack + (want - d.steer) * dt, -.03 * u, .03 * u); at += dt; if (at < .05) return key;
		const double e = lack / .05 + (want - d.steer) * .6; const double k = std::abs(e) < u * .04 ? 0 : key != 0 && e * key > 0 ? key : std::abs(e) > u * .12 ? (e > 0 ? 1 : -1) : 0; if (k != key) { key = k; at = 0; } return key;
	}
};
}
