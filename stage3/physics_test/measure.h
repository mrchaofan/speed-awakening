#pragma once
// 固定工况测量：加速、制动、圆场侧向 g、转弯直径、不足转向度、收油/给油横摆变化、起步滑移、换挡后转速、变线响应、热衰退。由 main.cpp 包含，供实车对照与手感差异验收。
struct Metric
{
	double a100 = 0, a80120 = 0, q400 = 0, top = 0, bAbs = 0, bLock = 0, bBest = 0, bPedal = 0, bWarm = 0, bTemp = 0, lat = 0, turn = 0, kus = 0;
	double liftYaw = 0, liftBeta = 0, powYaw = 0, powBeta = 0, slipLaunch[2] = {}, launchT = 0, upRpm0 = 0, upRpm1 = 0, resp = 0, over = 0, lane = 0, rollMax = 0, pull = 0, boostT = 0, holdT = 0, liftSpin = 0, brkSpin = 0;
};
/** 直线从 v0 刹停，返回距离 */
inline double stopFrom(Sim& S, double pedal, bool abs) { S.c.abs = abs; const V3 p0 = S.b.p; double t0 = S.t; while (S.b.v.x > .25 && S.t - t0 < 14) { Input i; i.brake = pedal * std::min(1., (S.t - t0) / .12); S.step(i); } return (S.b.p - p0).len(); }
/** 曲率跟随：把前轮转角调到使行驶曲率等于 k */
struct Circle { double st = 0; double steer(const Sim& q, double k) { const double v = std::max(q.b.v.len(), 1.), e = k - q.c.yaw / v; const double ff = std::atan(q.c.s.wb() * k); st = clamp(st + e * q.c.s.wb() * 7 * Sim::dt, -.3, .35); return clamp(ff + st + e * q.c.s.wb() * .9, -q.c.s.maxLock, q.c.s.maxLock); } };
inline double hold(const Sim& q, double v, double& I) { const double e = v - q.b.v.len(); I = clamp(I + e * .25 * Sim::dt, 0, .9); return clamp(e * .6 + I, 0, 1); }

inline Metric measure(const Spec& s)
{
	Metric M; const double R0 = 45.7;
	{	// 控油起步，试几种打滑程度与起步转速取最快（拉着手刹先提转速，玩家也能做）：和媒体测试的熟练车手一样，把驱动轮打滑控制在 1~1.5 m/s 左右；用来对照实车 0-100。这是测试驾驶员在动踏板，模型里没有牵引力控制
		M.a100 = M.q400 = 1e9; for (double sg : { .5, 1.1, 2., 3.5, 99. }) for (int rv = 0; rv < 2; ++rv)
		{
			Sim S(s); if (rv) S.run(1.6, [&](Sim& q) { Input i; i.handbrake = true; i.throttle = q.c.rpm() < s.red * .62 ? 1 : 0; return i; }); const double t0 = S.t, x0 = S.b.p.x; double p = .7, t100 = 0;
			while (S.t - t0 < 25) { const double v = S.b.v.x; double sl = 0; for (int k = 0; k < 4; ++k) sl = std::max(sl, S.c.w[k].omega * s.ax[k / 2].r - v); p = clamp(p + (sg + .05 * v - sl) * 2.2 * Sim::dt, .30, 1); Input i; i.throttle = p * std::min(1., (S.t - t0) / .1); i.steer = S.c.frontDir * .5; S.step(i); const double T = S.t - t0; if (!t100 && S.b.v.x >= 27.78) { t100 = T; M.a100 = std::min(M.a100, T); } if (S.b.p.x - x0 >= 402.3) { M.q400 = std::min(M.q400, T); break; } }
		}
	}
	{	// 全油起步：0-100、400 m、起步滑移、升挡转速、极速
		Sim S(s); double t0 = S.t, x0 = S.b.p.x; int g0 = 1; bool up = false; while (S.t - t0 < 110)
		{
			Input i; i.throttle = std::min(1., (S.t - t0) / .15); i.steer = S.c.frontDir * .5; const double r0 = S.c.rpm(); S.step(i); const double T = S.t - t0, v = S.b.v.x; if (!M.launchT && v >= 27.78) M.launchT = T; (void)x0;
			if (v < 14) { M.slipLaunch[0] = std::max(M.slipLaunch[0], S.c.w[0].omega * s.ax[0].r - v); M.slipLaunch[1] = std::max(M.slipLaunch[1], S.c.w[2].omega * s.ax[1].r - v); }
			if (S.c.gear > g0 && g0 == 1 && !up) { up = true; M.upRpm0 = r0; } if (up && !M.upRpm1 && S.c.shiftT <= 0 && S.c.clutch >= 1) M.upRpm1 = S.c.rpm(); if (S.c.gear > g0) g0 = S.c.gear; if (T < 4) M.pull = std::max(M.pull, std::abs(S.b.p.y)); if (T > 40 && std::abs(S.c.axG) < .0005) break;
		}
		M.top = S.kmh();
	}
	{ Sim S(s); S.speed(22.22); double t0 = S.t; while (S.kmh() < 120 && S.t - t0 < 40) { Input i; i.throttle = std::min(1., (S.t - t0) / .15); S.step(i); } M.a80120 = S.t - t0; }
	{ Sim S(s); S.speed(27.78); M.bAbs = stopFrom(S, 1, true); } { Sim S(s); S.speed(27.78); M.bLock = stopFrom(S, 1, false); }
	M.bBest = 1e9; for (double p = .40; p <= 1.001; p += .03) { Sim S(s); S.speed(27.78); const double d = stopFrom(S, p, false); if (d < M.bBest) { M.bBest = d; M.bPedal = p; } }
	{ Sim S(s); for (int k = 0; k < 10; ++k) { S.speed(27.78); const double d = stopFrom(S, 1, true); if (k == 9) M.bWarm = d; } for (double t : S.c.brakeTemp) M.bTemp = std::max(M.bTemp, t); }   // 连续 10 次 100-0，不留冷却
	{	// 300 ft 圆场：慢慢加速直到跟不住半径
		Sim S(s); S.speed(12, 2); Circle C; double I = .1, acc = 0, lost = 0, v = 12; std::deque<double> q; double sum = 0; double k1 = 0, k2 = 0, a1 = 0, a2 = 0; int n1 = 0, n2 = 0;
		for (int n = 0; n < 80 * 120 && lost < 1.2; ++n)
		{
			if (n > 360) v += .20 * Sim::dt; Input i; i.steer = C.steer(S, 1 / R0); i.throttle = hold(S, v, I); S.step(i); const double w = S.b.v.len(), ay = w * S.c.yaw / G, cv = S.c.yaw / w * R0; q.push_back(ay); sum += ay; if (q.size() > 180) { sum -= q.front(); q.pop_front(); } if (n > 400 && cv > .955 && std::abs(S.c.beta) < .16) acc = std::max(acc, sum / q.size());
			if (getenv("DL") && n % 60 == 0) printf("v%.1f ay%.2f cv%.2f β%.1f δ%.1f α %.2f %.2f %.2f %.2f slip %.2f %.2f %.2f %.2f fz %.0f %.0f %.0f %.0f thr%.2f g%d\n", w * 3.6, ay, cv, S.c.beta * 57.3, i.steer * 57.3, S.c.w[0].alpha, S.c.w[1].alpha, S.c.w[2].alpha, S.c.w[3].alpha, S.c.w[0].slip, S.c.w[1].slip, S.c.w[2].slip, S.c.w[3].slip, S.c.w[0].fz, S.c.w[1].fz, S.c.w[2].fz, S.c.w[3].fz, i.throttle, S.c.gear);
			lost = cv < .94 || std::abs(S.c.beta) > .25 ? lost + Sim::dt : 0; const double L = i.steer * 57.3 - std::atan(s.wb() / R0) * 57.3; if (ay > .35 && ay < .45) { k1 += L; a1 += ay; ++n1; } if (ay > .55 && ay < .65) { k2 += L; a2 += ay; ++n2; } M.rollMax = std::max(M.rollMax, std::abs(std::asin(clamp(S.b.r.z, -1, 1))) * 57.3);
		}
		M.lat = acc; if (n1 && n2) M.kus = (k2 / n2 - k1 / n1) / (a2 / n2 - a1 / n1);
	}
	{	// 路缘转弯直径：满舵 1.6 m/s，外前轮外缘轨迹
		Sim S(s); S.speed(1.6, 1); double I = .05, xm = 1e9, xM = -1e9, ym = 1e9, yM = -1e9; const double T = 2 * Pi * 5.2 / 1.6 * 1.9; for (double t = 0; t < T; t += Sim::dt) { Input i; i.steer = s.maxLock * std::min(1., t / 1.2); i.throttle = hold(S, 1.6, I) * .4; S.step(i); if (t > 3) { const V3 p = S.b.p + S.b.f * s.a - S.b.r * (s.ax[0].y) - (S.b.f * std::sin(-S.c.w[0].steer) + S.b.r * std::cos(S.c.w[0].steer)) * (s.ax[0].w / 2); xm = std::min(xm, p.x); xM = std::max(xM, p.x); ym = std::min(ym, p.y); yM = std::max(yM, p.y); } } M.turn = ((xM - xm) + (yM - ym)) / 2;
	}
	for (int m = 0; m < 2; ++m)
	{	// 45.7 m 圆、九成二侧向：固定方向盘，1 s 后看收油与全油时横摆率、侧偏的变化
		Sim S(s); const double v = std::sqrt(M.lat * .92 * G * R0); S.speed(v, 0); S.c.gear = 2; S.c.engine = v / s.ax[1].r * S.c.ratio(); Circle C; double I = .2, st = 0; S.run(7, [&](Sim& q) { Input i; st = i.steer = C.steer(q, 1 / R0); i.throttle = hold(q, v, I); return i; }); const double k0 = S.c.yaw / S.b.v.len(), b0 = S.c.beta; double bm = 0; S.run(1.0, [&](Sim& q) { Input i; i.steer = st; i.throttle = m ? 1 : 0; const double d = (q.c.beta - b0) * -57.3; if (std::abs(d) > std::abs(bm)) bm = d; return i; }); const double k = S.c.yaw / S.b.v.len() / k0; if (m) { M.powYaw = k; M.powBeta = bm; } else { M.liftYaw = k; M.liftBeta = bm; }
	}
	{	// 变线响应：80 km/h 前轮阶跃到 0.45 g 所需转角，横摆率到稳态 90% 的时间与超调
		Sim S(s); S.speed(22.22); double I = .1, st = std::atan(s.wb() * .45 * G / 22.22 / 22.22) * 1.35; double yp = 0; std::vector<double> y; S.run(2.2, [&](Sim& q) { Input i; i.steer = st * std::min(1., int(y.size()) * Sim::dt / .06); i.throttle = hold(q, 22.22, I); y.push_back(q.c.yaw); return i; }); double ss = 0; for (size_t k = y.size() - 60; k < y.size(); ++k) ss += y[k] / 60; for (size_t k = 0; k < y.size(); ++k) { yp = std::max(yp, y[k]); if (!M.resp && y[k] > .9 * ss) M.resp = k * Sim::dt; } M.over = yp / ss - 1;
	}
	if (s.turbo) { Sim S(s); S.speed(14, 3); const double w0 = s.spoolRpm > 0 ? s.spoolRpm * .85 : 3000; S.speed(w0 * Pi / 30 / (s.gears[2] * s.final) * s.ax[1].r, 3); S.run(1.5, [](Sim&) { Input i; i.throttle = .06; return i; }); double t0 = S.t; while (S.c.boost < .8 && S.t - t0 < 6) { Input i; i.throttle = 1; S.step(i); } M.boostT = S.t - t0; }   // 三挡巡航突然全油到 80% 增压
	{	// 键盘点按：每 0.2 s 按 0.1 s，一挡 6 m/s，看驱动轮最大打滑
		Sim S(s); S.speed(6, 1); double sl = 0; S.run(1.5, [&](Sim& q) { Input i; const bool on = std::fmod(q.t, .2) < .1; q.d.update(Sim::dt, 0, on, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; for (int k = 0; k < 4; ++k) sl = std::max(sl, q.c.w[k].omega * s.ax[k / 2].r - q.b.v.x); return i; }); M.lane = sl; }
		for (int m = 0; m < 2; ++m)
	{	// 入弯过快、方向已多打 3°、前轮推头时收油（m=1 时带三成刹车），方向盘不动，2 s 内车尾甩出多少：起始速度为 45.7 m 圆极限的 102%
		Sim S(s); const double v = std::sqrt(M.lat * 1.02 * G * R0); S.speed(v, 0); S.c.gear = 2; S.c.engine = v / s.ax[1].r * S.c.ratio(); double I = .3; const double st = std::atan(s.wb() / R0) + s.slipA[0] * .8 + .052; S.run(1.4, [&](Sim& q) { Input i; i.steer = st * std::min(1., (q.t - .6) / .5); i.throttle = hold(q, v, I); return i; }); const double b0 = S.c.beta; double bm = 0; S.run(2, [&](Sim& q) { Input i; i.steer = st; i.brake = m * .3; if (q.b.v.len() > 6) bm = std::max(bm, (q.c.beta - b0) * -57.3); return i; }); (m ? M.brkSpin : M.liftSpin) = bm;
	}
	{ Sim S(s); S.speed(6, 1); double sl = 0; S.run(1.5, [&](Sim& q) { Input i; q.d.update(Sim::dt, 0, 1, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; for (int k = 0; k < 4; ++k) sl = std::max(sl, q.c.w[k].omega * s.ax[k / 2].r - q.b.v.x); return i; }); M.holdT = sl; }
	return M;
}
/** 逐车一行，制表符分隔；第一行为表头 */
inline void table(const std::map<std::string, Spec>& A, const std::string& only)
{
	if (only.empty() || only == "none") printf("车\t控油0-100\t全油0-100\t实车\t80-120\t400m\t极速\t实车\tABS刹停\t抱死刹停\t最佳踏板刹停\t踏板\t实车\t实车ABS\t10次后\t盘温\t侧向g\t实车\t转弯直径\t实车\t不足转向度\t收油横摆×\t收油β\t全油横摆×\t全油β\t起步前滑\t起步后滑\t升挡前转速\t升挡后\t响应s\t超调\t点按滑\t全踩滑\t侧倾\t跑偏\t起压s\t极限收油β\t带刹β\n");
	for (auto& kv : A) { if (only.size() && kv.first != only) continue; const Spec& s = kv.second; const Metric m = measure(s); printf("%s\t%.2f\t%.2f\t%.1f\t%.2f\t%.2f\t%.0f\t%.0f\t%.1f\t%.1f\t%.1f\t%.2f\t%.1f\t%d\t%.1f\t%.0f\t%.3f\t%.2f\t%.2f\t%.2f\t%.2f\t%.3f\t%.1f\t%.3f\t%.1f\t%.1f\t%.1f\t%.0f\t%.0f\t%.3f\t%.2f\t%.1f\t%.1f\t%.1f\t%.2f\t%.2f\t%.1f\t%.1f\n", kv.first.c_str(), m.a100, m.launchT, s.ref0100, m.a80120, m.q400, m.top, s.refTop * 3.6, m.bAbs, m.bLock, m.bBest, m.bPedal, s.refBrake, s.refAbs, m.bWarm, m.bTemp, m.lat, s.refLat, m.turn, s.refTurn, m.kus, m.liftYaw, m.liftBeta, m.powYaw, m.powBeta, m.slipLaunch[0], m.slipLaunch[1], m.upRpm0, m.upRpm1, m.resp, m.over, m.lane, m.holdT, m.rollMax, m.pull, m.boostT, m.liftSpin, m.brkSpin); }
}
