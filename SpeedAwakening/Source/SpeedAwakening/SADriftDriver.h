#pragma once
// 点按漂移测试驾驶员：引擎内 -SATest=drift 与 stage3/physics_test 共用一份。纯 C++，不依赖引擎，只在测试里用，玩家开车时不参与。
// 油门只有 0/1，转向为模拟量，每 0.1 s 决定一次，看到的是约 0.15 s 前的状态；不按车型调参数，全部车依次试同样的两种手法。
#include <deque>
#include "SADriverInput.h"

namespace sa
{
struct DriftDriver
{
	/** K：0 侧偏误差刻度，1 侧偏变化率权重，2 反打修正幅度，3 前轮行进方向预判，4 转向死区，5/6 入漂转角，7/8 松手刹/认定起漂的侧偏，9 目标车速系数，10/11/12 踏板对速度/加速度/侧偏的反应，13 起始车速系数，14 手刹时保持的转速占红线比例，15 踏板基准（相对于刚好用满驱动轴抓地的深度） */
	double K[16] = { 30.145, 0.033181, 0.15862, 0.024509, 0.0027557, 0.02395, 0.039529, 59.2, 1.7448, 0.59621, 0.061915, 0.44147, 0.077421, 1.4968, 0.18824, 1.2478 };
	/** 两种全车通用手法，测试时依次试：0 起步快、松手刹早；1 起步慢、侧偏大时收油更多。两套都要求油门真的在点按（占空 <0.9） */
	void style(int n) { if (n != 1) return; static const double B[16] = { 28.805, 0.038771, 0.14254, 0.014514, 0.0030403, 0.023035, 0.1149, 29.266, 2.1039, 0.50931, 0.029863, 0.43172, 0.04356, 1.2348, 1.1561, 1.1651 }; std::copy(B, B + 16, K); }
	double R = 24, betaT = 24, muC = 1; bool started = false, hand = false; int entries = 0; double keyS = 0, keyT = 0;
	double startSpeed(const Vehicle& c) const { return std::sqrt((c.s.mu[0] + c.s.mu[1]) / 2 * G * R) * K[13]; }
	/** 每帧调用；结果在 keyS（-1~1，右转漂移）、keyT（0/1）、hand */
	void update(double dt, const Vehicle& c, const DriverInput& d)
	{
		t += dt; clock += dt; sum += d.throttle * dt; span += dt; H.push_back({ t, c.vx, c.vy, c.beta, c.frontDir }); while (H.size() > 2 && H[1].t <= t - .142) H.pop_front(); if (clock < .0999) return; clock = 0; const double k15 = std::min(K[15], 1.3); if (mean < 0) mean = k15;   // 上限防止参数搜索把油门焊死
		const S& o = H.front(); size_t m = 0; while (m + 1 < H.size() && H[m].t < o.t + .0917) ++m; const S& q = H[m]; const double h = q.t - o.t; const bool ok = h > .05; const double mu = (c.s.mu[0] + c.s.mu[1]) / 2, be = -o.be * 57.3, sp = std::hypot(o.vx, o.vy), ac = ok ? (std::hypot(q.vx, q.vy) - sp) / h : 0, bd = ok ? -(q.be - o.be) / h * 57.3 : 0, vt = std::sqrt(K[9] * mu * G * R);
		Telemetry e = telemetry(c); e.vx = o.vx; e.vy = o.vy; e.beta = o.be;
		if (started && be < 7 && t - tl > 1.2) { started = false; t1 = t; ++entries; } if (be > 7) tl = t;
		if (t - t1 < .35) { keyS = .9; keyT = 0; hand = false; }
		else if (!started) { keyS = steerStick(K[5] - K[6] * std::max(be, 0.), d, telemetry(c)); hand = be < K[7]; keyT = hand ? c.rpm() < c.s.red * K[14] : be > 5;   // 拉手刹时离合断开，点油门保持转速（涡轮车靠这个保住增压）
			 if (be > K[8]) { started = true; tl = t; } if (t - t1 > 1.8) { t1 = t; hand = false; } }
		else
		{
			hand = false; const double er = betaT + clamp(6 * (sp - vt), -8, 8) - be - .16 * bd, fd = ok ? clamp((q.fd - o.fd) / h, -4, 4) : 0; keyS = steerStick(o.fd + fd * K[3] + clamp(er / K[0] - K[1] * bd, -1, 1) * K[2], d, telemetry(c));
			// 人会按车的劲头踩深浅：这一挡全油的牵引力比后轮抓地大得多，就踩得浅
			double pk = 1; for (const auto& x : c.s.torque) pk = std::max(pk, x.second); const double g0 = clamp(c.s.mu[1] * c.s.mass * G * c.s.a / c.s.wb() / (pk * std::max(std::abs(c.ratio()), 1.) * c.s.eff / c.s.ax[1].r), .15, 1.2);
			const double du = clamp(g0 * (mean + K[10] * (vt - sp) - K[11] * ac + K[12] * (betaT - be)), 0, 1); mean = clamp(mean + .004 * (vt - sp), .4 * k15, 1.25 * k15); acc = clamp(acc + du - (span > 0 ? sum / span : 0), -.6, .6); keyT = acc > 0;   // 想要的是平均踏板深度：踩浅了就按，深了就松
		}
		sum = span = 0;
	}
private:
	struct S { double t, vx, vy, be, fd; }; std::deque<S> H; double t = 0, clock = 1, t1 = 0, tl = 0, mean = -1, acc = 0, sum = 0, span = 0;
};
}
