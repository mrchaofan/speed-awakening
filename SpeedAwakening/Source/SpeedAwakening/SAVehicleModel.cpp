#include "SAVehicleModel.h"
#include <sstream>

namespace sa
{
double Spec::engineTorque(double rpm) const
{
	if (torque.empty()) return 0; if (rpm <= torque.front().first) return torque.front().second * sat(rpm / torque.front().first + .25);
	for (size_t i = 1; i < torque.size(); ++i) if (rpm <= torque[i].first) return lerp(torque[i - 1].second, torque[i].second, (rpm - torque[i - 1].first) / (torque[i].first - torque[i - 1].first));
	return 0;
}

std::map<std::string, Spec> Spec::load(const std::string& text)
{
	std::map<std::string, Spec> M; std::istringstream S(text); std::string L;
	while (std::getline(S, L))
	{
		if (L.empty() || L[0] == '#') continue; std::istringstream Q(L); std::string id, k; Q >> id >> k; std::vector<double> v; double x; while (Q >> x) v.push_back(x); Spec& s = M[id]; s.id = id;
		if (k == "mass") s.mass = v[0]; else if (k == "cg") { s.a = v[0]; s.b = v[1]; s.h = v[2]; } else if (k == "inertia") s.I = { v[0], v[1], v[2] }; else if (k == "dims") { s.L = v[0]; s.W = v[1]; s.H = v[2]; }
		else if (k == "mu") { s.mu[0] = v[0]; s.mu[1] = v[1]; } else if (k == "freq") { s.freq[0] = v[0]; s.freq[1] = v[1]; } else if (k == "aero") { s.CdA = v[0]; s.ClA[0] = v[1]; s.ClA[1] = v[2]; }
		else if (k == "gears") s.gears = v; else if (k == "final") s.final = v[0]; else if (k == "reverse") s.reverse = v[0]; else if (k == "red") s.red = v[0]; else if (k == "idle") s.idle = v[0]; else if (k == "turbo") s.turbo = v[0] > 0;
		else if (k == "torque") { for (size_t i = 0; i + 1 < v.size(); i += 2) s.torque.push_back({ v[i], v[i + 1] }); } else if (k == "drive") { s.drive = Drive(int(v[0])); s.centerCap = v[1]; } else if (k == "diff") { s.diff = int(v[0]); s.preload = v[1]; s.lock = v[2]; }
		else if (k == "vmax") s.vmax = v[0]; else if (k == "wheelF" || k == "wheelR") { Axle& a = s.ax[k == "wheelR"]; a.x = v[0]; a.y = v[1]; a.r = v[2]; a.w = v[3]; a.bump = v[4]; } else if (k == "ref") { s.ref0100 = v[0]; s.refTop = v[1]; }
		else if (k == "mux") s.mux = v[0]; else if (k == "tyre" && v.size() > 5) { for (int i = 0; i < 2; ++i) { s.slipA[i] = v[i]; s.relax[i] = v[2 + i]; s.loadSens[i] = v[4 + i]; } } else if (k == "spring") { s.spring[0] = v[0]; s.spring[1] = v[1]; } else if (k == "roll") { s.rollGrad = v[0]; s.rollFront = v[1]; }
		else if (k == "shift") s.shift = v[0]; else if (k == "engineI") s.engineI = v[0]; else if (k == "eff") { s.eff = v[0]; if (v.size() > 1) s.converter = v[1]; } else if (k == "spool" && v.size() > 2) { s.naShare = v[0]; s.spoolTau = v[1]; s.spoolRpm = v[2]; } else if (k == "steer" && v.size() > 4) { s.maxLock = v[0] * Pi / 180; s.steerRatio = v[1]; s.steerTurns = v[2]; s.steerAssist = v[3]; s.torqueSteer = v[4]; } else if (k == "rear" && v.size() > 1) { s.rearLat = v[0]; s.rearLon = v[1]; }
		else if (k == "brake" && v.size() > 4) { for (int i = 0; i < 2; ++i) { s.brakeMax[i] = v[i]; s.brakeHeat[i] = v[2 + i]; } s.brakeFade = v[4]; } else if (k == "refx" && v.size() > 2) { s.refBrake = v[0]; s.refLat = v[1]; s.refTurn = v[2]; if (v.size() > 3) s.refAbs = v[3] > 0; }
	}
	return M;
}

void Vehicle::init(const Spec& x)
{
	s = x; const double Wt = s.mass * G; Fs[0] = Wt * s.b / s.wb() / 2; Fs[1] = Wt * s.a / s.wb() / 2;
	double roll = 0;
	for (int i = 0; i < 2; ++i)
	{
		const double m = Fs[i] / G, wn = 2 * Pi * s.freq[i]; kSpring[i] = s.spring[i] > 0 ? s.spring[i] : m * wn * wn; const double c = 2 * std::sqrt(m * kSpring[i]); cBump[i] = c * .38; cReb[i] = c * .62; roll += 2 * kSpring[i] * s.ax[i].y * s.ax[i].y;
		Iw[i] = .5 * (14 + 55 * s.ax[i].w) * s.ax[i].r * s.ax[i].r * 1.35;
	}
	// 防倾杆补到侧倾梯度约 3.2–5 °/g；前驱后杆偏硬、后驱前杆偏硬，决定极限平衡
	const double grad = s.h > .52 ? 5.0 : s.h > .48 ? 4.0 : 3.2, need = s.mass * G * (s.h - .06) / (grad * Pi / 180) - roll; const bool ff = s.drive == Drive::FF || s.drive == Drive::AwdFront; const double fs = ff ? .42 : s.drive == Drive::RWD ? .60 : .52;
	arb[0] = std::max(need, 0.) * fs / (4 * s.ax[0].y * s.ax[0].y) * 2; arb[1] = std::max(need, 0.) * (1 - fs) / (4 * s.ax[1].y * s.ax[1].y) * 2;
	if (s.rollGrad > 0)   // 逐车侧倾梯度与前后侧倾刚度占比：弹簧不够的部分由防倾杆补，两轴都不为负
	{
		const double tot = s.mass * G * (s.h - .06) / (s.rollGrad * Pi / 180), kf = 2 * kSpring[0] * s.ax[0].y * s.ax[0].y, kr = 2 * kSpring[1] * s.ax[1].y * s.ax[1].y; double Af = tot * s.rollFront - kf, Ar = tot * (1 - s.rollFront) - kr; if (Af < 0) { Ar += Af; Af = 0; } if (Ar < 0) { Af = std::max(Af + Ar, 0.); Ar = 0; }
		arb[0] = std::max(Af, 0.) / (2 * s.ax[0].y * s.ax[0].y); arb[1] = std::max(Ar, 0.) / (2 * s.ax[1].y * s.ax[1].y);
	}
	// 制动力按满载转移后的理想分配略偏前，容量为抓地的 1.35 倍
	const double mu = (s.mu[0] + s.mu[1]) / 2 + .05, zf = (s.b + mu * s.h) / s.wb(), bf = clamp(zf + .03, .5, .82), tot = 1.35 * mu * Wt; brakeT[0] = tot * bf / 2 * s.ax[0].r; brakeT[1] = tot * (1 - bf) / 2 * s.ax[1].r; handT = 1.9 * mu * Fs[1] * s.ax[1].r; for (int i = 0; i < 2; ++i) if (s.brakeMax[i] > 0) brakeT[i] = s.brakeMax[i];
	reset();
}

void Vehicle::reset()
{
	for (auto& x : w) { x = Wheel(); x.fz = 0; } engine = s.idle * Pi / 30; boost = clutch = shiftT = limitT = upCool = turbo = load = steerTorque = 0; cutRev = false; rearToe[0] = rearToe[1] = 0; for (int i = 0; i < 4; ++i) { brakeTemp[i] = 40; brakeK[i] = 1; } gear = 1; tcCut = 1; prevBeta = dBeta = beta = frontDir = rearDir = slide = 0; tcActive = absActive = escActive = false;
}

/** 自动挡：换挡点按车速换算的转速决定，漂移时驱动轮空转不会误升挡。漂移中车身横过来，纵向车速变低，但发动机实际转速还够就不降挡，免得刚踩油就断动力。 */
void Vehicle::gearbox(double dt, const Input& in, double speed)
{
	upCool = std::max(0., upCool - dt); if (shiftT > 0) { shiftT -= dt; return; }
	const int n = int(s.gears.size()); auto go = [&](int g, double t) { gear = g; shiftT = t; upCool = std::max(.45, t + .32); };
	if (in.shift && gear != 0) { const int g = std::min(std::max(gear + in.shift, 1), n); if (g != gear && std::abs(speed) / s.ax[1].r * s.gears[g - 1] * s.final * 30 / Pi < s.red * 1.06) go(g, s.shift); return; }
	if (gear < 0) { if (in.throttle > .05 && speed > -1.) go(1, .1); return; }
	if (speed < .6 && in.brake > .1 && in.throttle < .05) { go(-1, .15); return; }
	if (!autoGear || upCool > 0) return;
	const int di = s.drive == Drive::FF || s.drive == Drive::AwdFront ? 0 : 1; const double k = std::max(speed, 0.) / s.ax[di].r * s.final * 30 / Pi, road = k * s.gears[gear - 1];   // slide：后轮侧偏越过峰值越多，越倾向留在低挡；换挡转速随它连续移动
	if (gear < n && ((road > s.red * .965) || (!in.keepGear && limitT > .5 && road > s.red * lerp(.6, .965, slide)))) { go(gear + 1, s.shift); return; }
	if (gear < n && !in.keepGear && in.throttle < .3 && road > s.red * lerp(.72, .965, slide)) { go(gear + 1, s.shift + .03); return; }
	const double k1 = k * s.gears[0]; if (gear > 1 && !(in.keepGear && rpm() > s.red * .42) && (gear > 2 || speed < 6.5 || k1 < s.red * .82 * slide * in.throttle)) { const double low = k * s.gears[gear - 2]; if (low < s.red * (in.throttle > .7 ? .82 : std::max(in.brake > .3 ? .66 : .42, lerp(.42, .70, slide)))) go(gear - 1, s.shift); }
}

/** 牵引力控制与车身稳定：运动模式只管住失控趋势，允许持续侧滑。 */
void Vehicle::assists(double dt, const Input& in)
{
	for (auto& x : w) { x.tcs = 0; x.esc = 0; } tcActive = escActive = false; double want = 1; const double ab = std::abs(beta); const bool off = mode == Mode::Off;
	const double v = std::max(std::abs(vx), 3.); int d0 = 0, d1 = 3; if (s.drive == Drive::FF) d1 = 1; else if (s.drive == Drive::RWD) d0 = 2;
	if (tcs && in.throttle > .05 && gear > 0)
	{
		const double free = .13 + .50 * sat((ab - .06) / .30), slow = mode == Mode::Stable ? 0 : sat((11 - v) / 4); double worst = 0;   // 约 40 km/h 以下放宽，原地画圈不受影响
		for (int i = d0; i <= d1; ++i) if (w[i].contact)
		{
			const double an = sat(std::abs(w[i].alpha) / s.slipA[i / 2]), tgt = lerp(mode == Mode::Stable ? .09 : .025 + .085 * std::sqrt(1 - an * an), free, slow);   // 弯中轮胎要留给侧向力，允许的打滑随侧偏减小
			const double k = (w[i].omega * s.ax[i / 2].r - v) / std::max(v, 4.), e = k - tgt; worst = std::max(worst, e); if (e > .03) w[i].tcs = mode == Mode::Stable ? clamp(e * 2.2, 0, .5) * brakeT[i / 2] * .35 : clamp(e * 3, 0, .8) * brakeT[i / 2] * .35 * (1 - slow);   // 收油有滞后，先用制动压住打滑的驱动轮
		}
		if (worst > 0) { want = clamp(1 - worst * lerp(11, 3.4, slow), .08, 1); tcActive = worst > .02; }
	}
	if (!off && !in.handbrake && vx > 5)
	{
		const double mu = (s.mu[0] + s.mu[1]) / 2 * grip, dl = w[0].steer, kus = .0022; double ref = vx * dl / (s.wb() + kus * vx * vx); const double lim = .92 * mu * G / vx; ref = clamp(ref, -lim, lim);
		const double e = yaw - ref, lead = beta + .12 * dBeta;
		if (mode == Mode::Stable)
		{
			const double over = std::max(std::abs(e) - .10, 0.); if (over > 0 && yaw * e > 0) { w[yaw > 0 ? 0 : 1].esc = clamp(over * 2.6, 0, 1) * brakeT[0] * .55; escActive = true; want = std::min(want, clamp(1 - over * 2.5, .1, 1)); }
			else if (over > .06 && std::abs(vx) > 9) { w[yaw + ref > 0 ? 3 : 2].esc = clamp(over * 1.8, 0, 1) * brakeT[1] * .5; escActive = true; want = std::min(want, .6); }
			if (std::abs(lead) > .10) want = std::min(want, clamp(1 - (std::abs(lead) - .10) * 7, .05, 1));
		}
		else if (std::abs(lead) > .66 && lead * dBeta > 0) { const double k = sat((std::abs(lead) - .66) / .25); w[yaw > 0 ? 0 : 1].esc = k * brakeT[0] * .5; want = std::min(want, 1 - .8 * k); escActive = true; }
	}
	tcCut += clamp(want - tcCut, -dt / .035, dt / .12);
}

static double magic(double rho, double c) { return std::sin(c * std::atan(std::tan(Pi / 2 / c) * rho)); }

void Vehicle::step(double dt, const Body& b, const Input& in, const RayFn& ray, V3& F, V3& T)
{
	vx = b.v.dot(b.f); vy = b.v.dot(b.r); yaw = b.w.dot(b.u); const double sp = std::sqrt(vx * vx + vy * vy); beta = std::atan2(vy, std::abs(vx)) * smooth((sp - 1) / 2); dBeta += (clamp((beta - prevBeta) / dt, -6, 6) - dBeta) * sat(dt / .03); prevBeta = beta;
	{ const double go = smooth((std::abs(vx) - .5) / 1.5); frontDir = std::atan2(vy + s.a * yaw, std::abs(vx)) * go; rearDir = std::atan2(vy - s.b * yaw, std::abs(vx)) * go; }   // 低速平滑收到 0，不跳变
	const bool rev = gear < 0; const double thr = rev ? in.brake : in.throttle, brk = rev ? in.throttle * (vx < -.3) : in.brake; Input g = in; gearbox(dt, g, vx); assists(dt, in);
	// 阿克曼：内轮转角更大
	{ const double d = clamp(in.steer, -s.maxLock, s.maxLock), t = std::tan(d), L = s.wb(), y = s.ax[0].y; w[0].steer = std::atan(L * t / (L + y * t * .6)); w[1].steer = std::atan(L * t / (L - y * t * .6)); w[2].steer = w[3].steer = 0; }
	// 前轮回正力矩：机械拖距 + 随侧滑消失的气胎拖距。它让转向机构微量变形（抓地越大前轮实际转角越小），也决定方向盘手上轻重；驱动力经不等长半轴、左右不等的牵引力产生扭矩转向
	{
		double Mz = 0; for (int i = 0; i < 2; ++i) { const double pt = .030 * sat(1 - .75 * std::abs(w[i].alpha) / s.slipA[0]); Mz -= w[i].fy * (.018 + pt); } Mz += s.torqueSteer * (w[0].fx + w[1].fx) + .010 * (w[0].fx - w[1].fx);
		steerTorque += (Mz / s.steerRatio * (1 - s.steerAssist) - steerTorque) * sat(dt / .03); const double flex = clamp(Mz * 2.6e-5, -.02, .02); w[0].steer += flex; w[1].steer += flex;
		for (int i = 2; i < 4; ++i) { const double sd = i == 3 ? 1 : -1; rearToe[i - 2] += ((-s.rearLat * w[i].fy + sd * s.rearLon * std::max(-w[i].fx, 0.)) * 1e-3 - rearToe[i - 2]) * sat(dt / .04); w[i].steer = clamp(rearToe[i - 2], -.02, .02); }
	}

	// 地面：每轮沿轮缘取五条射线，路缘能被轮胎前缘先碰到
	// 一步之内抬高超过 kClimb 的面是墙或护栏顶，不是路面：轮胎侧面不会爬墙，交给零件凸包去撞
	static const double kClimb = .17; V3 hub[4]; double base[4];
	for (int i = 0; i < 4; ++i)
	{
		const int a = i / 2; const Axle& A = s.ax[a]; Wheel& W = w[i]; const double sd = i % 2 ? 1 : -1, x = a ? -s.b : s.a; const V3 r = b.f * x + b.r * (sd * A.y) + b.u * (A.r - s.h); hub[i] = r; const V3 fw = b.f * std::cos(W.steer) + b.r * std::sin(W.steer), dn = b.u * -1;
		static const double Off[5] = { 0, .42, -.42, .80, -.80 }; double best = -1e9; V3 bn, bp, bv; double bm = 1; const double up = A.r * .55, drop = .12;
		for (double o : Off) { const double dx = o * A.r, R = std::sqrt(A.r * A.r - dx * dx); const V3 from = b.p + r + fw * dx + b.u * up; const Ray h = ray(from, dn, up + R + drop); if (!h.hit) continue; const double c = R - (h.t - up); if (c > W.comp + kClimb) continue; if (c > best) { best = c; bn = h.n; bp = from + dn * h.t; bv = h.vel; bm = h.mu; } }
		W.contact = best > -drop && bn.dot(b.u) > .35; if (!W.contact) { W.fz = W.fx = W.fy = 0; W.comp = -drop; W.kappa = W.alpha = W.slipX = W.slipY = 0; } base[i] = best; if (W.contact) { W.point = bp; W.normal = bn; W.mu = bm; W.gvel = bv; W.comp = best; }
	}

	const int N = 8; const double h = dt / N; V3 v = b.v, om = b.w; F = T = {}; const double q = .5 * 1.2 * sp * sp; const V3 I = s.I; absActive = false;
	const int di0 = s.drive == Drive::FF ? 0 : s.drive == Drive::RWD ? 2 : 0; (void)di0; const double eI = s.engineI > 0 ? s.engineI : .10 + .00016 * (s.torque.empty() ? 300 : s.engineTorque(s.red * .7));
	double qb[4] = {};   // 本步各轮制动发热 J
	const double av2 = sp * sp / 3844; double slipSum = 0;   // 滚动阻力随车速平方上升，62 m/s 时翻倍
	for (int k = 0; k < N; ++k)
	{
		V3 f = v * (-.5 * 1.2 * s.CdA * v.len()), t{}; const double lf = -q * s.ClA[0], lr = -q * s.ClA[1]; f += b.u * -(lf + lr); t += (b.f * s.a).cross(b.u * -lf) + (b.f * -s.b).cross(b.u * -lr); f += V3{ 0, 0, 0 };
		// 悬挂
		for (int a = 0; a < 2; ++a)
		{
			Wheel &A = w[a * 2], &B = w[a * 2 + 1]; const double roll = clamp((A.contact ? A.comp : -.08) - (B.contact ? B.comp : -.08), -.16, .16) * arb[a] * .5;
			for (int j = 0; j < 2; ++j)
			{
				const int i = a * 2 + j; Wheel& W = w[i]; if (!W.contact) continue; const V3 pv = v + om.cross(hub[i] - b.u * s.ax[a].r) - W.gvel; W.compV = -pv.dot(W.normal) / std::max(W.normal.dot(b.u), .4); W.comp = clamp(W.comp + W.compV * h, -.12, .25);
				const double bs = std::max(W.comp - s.ax[a].bump * .75, 0.), bump = bs * kSpring[a] * 5 + bs * bs * kSpring[a] * 160; W.fz = clamp(Fs[a] + kSpring[a] * W.comp + bump + (W.compV > 0 ? cBump[a] : cReb[a]) * W.compV + (j ? -roll : roll), 0, Fs[a] * 7);
			}
		}
		// 传动：先得各轮驱动扭矩
		double Td[4] = {}; const double R = ratio(); const bool cut = shiftT > 0 || gear == 0;
		{
			const double rp = rpm(); limitT = rp > s.red ? limitT + h : std::max(0., limitT - h * .5); const bool over = rp > s.red || (s.vmax > 0 && vx > s.vmax); const double lung = s.turbo ? s.naShare + (1 - s.naShare) * boost : 1.; double u = thr * tcCut * (over ? 0 : 1); if (cut) u = 0; if (rev && vx < -11) u = 0;
			load = u; cutRev = over;
			if (s.turbo && s.spoolRpm > 0)   // 涡轮转子：排气能量（节气门×转速）决定能到的转速，转速低时加速慢；收油后转子靠惯性慢慢降，进气管压力立刻泄掉
			{
				const double fl = sat((rp - 1300) / 1100) * sat(u * 1.15), tg = .22 + .78 * std::sqrt(fl), q2 = clamp(s.spoolRpm / std::max(rp, 900.), .45, 3); turbo += (tg - turbo) * h / (tg > turbo ? s.spoolTau * q2 : 1.3);
				boost += (sat((turbo * turbo - .05) / .92) * sat(u * 1.3) - boost) * h / (u > .02 ? .06 : .10);
			}
			else if (!s.turbo) boost = 0;
			else boost += ((thr > .15 && rp > 2300 ? sat(thr * 1.1) * sat((rp - 1800) / 1400) : 0) - boost) * h / (boost < thr ? .35 : .5);
			if (rp < s.idle * 1.05) u = std::max(u, .25 * sat((s.idle * 1.05 - rp) / 250)); const double Te = u * lung * s.engineTorque(rp) - (1 - sat(u)) * (12 + s.engineTorque(s.red * .6) * .16 * rp / s.red);
			// 从动侧：各驱动形式的等效转速与惯量
			const double wF = (w[0].omega + w[1].omega) / 2, wR = (w[2].omega + w[3].omega) / 2; double wd = 0, Jd = 0; const double J0 = 2 * Iw[0], J1 = 2 * Iw[1];
			switch (s.drive) { case Drive::FF: case Drive::AwdFront: wd = wF; Jd = J0; break; case Drive::AwdCenter: wd = (wF + wR) / 2; Jd = J0 + J1; break; default: wd = wR; Jd = J1; }
			double To = 0; const double open = in.handbrake || cut ? 0 : 1 - in.clutch; clutch += clamp(open - clutch, -h / .02, h / .10);
			if (gear != 0 && clutch > .001)
			{
				const double wg = wd * R, Tl = Jd / (R * R), full = s.engineTorque(4500) * 2.0 + 60, hold = lerp(s.idle, s.red * (s.turbo ? .52 : .46), thr), bite = std::abs(wg) > hold * .92 * Pi / 30 ? 1. : std::max(sat((rp - hold) / 900 + .25 * (rp > s.idle * 1.3)), sat(std::abs(wg) * 30 / Pi / hold * 1.1 - .1) * (std::abs(gear) == 1 && thr > .02 && rp < hold ? std::min(std::max(Te, 0.) / (full * .9), 1.) : 1.)), cap = full * clutch * bite * (thr > .02 ? 1. : sat((std::abs(wg) * 30 / Pi - s.idle * 1.08) / (s.idle * .25)));   // 没踩油门时怠速不推车；1 挡给油而发动机还没到起步转速时半联动，只传一部分扭矩，让发动机先升起来（长齿比涡轮车否则会憋在起压转速以下）
				double Tc = (engine - wg) / (h * (1 / eI + 1 / Tl)) + Te * Tl / (Tl + eI); Tc = clamp(Tc, -cap, thr > .02 ? cap : 0.); To = Tc * R * s.eff * (1 + (s.converter - 1) * sat(1 - std::abs(wg) / std::max(engine * .85, 1.))); engine += (Te - Tc) / eI * h;
			}
			else engine += Te / eI * h;
			engine = clamp(engine, s.idle * .55 * Pi / 30, (s.red + 700) * Pi / 30);
			// 中央与轴间差速：锁止扭矩 = 使两侧同速所需值，按容量截断
			auto lockT = [&](double wa, double wb, double Ja, double Jb, double cap) { return clamp((wa - wb) / (h * (1 / Ja + 1 / Jb)) * .5, -cap, cap); };
			double TF = 0, TR = 0; const double sF = wF, sR = wR; const double hb = in.handbrake ? 0 : 1;
			if (s.drive == Drive::FF) TF = To; else if (s.drive == Drive::RWD) TR = To;
			// 按需四驱（ATTESA 类）：后轮打滑越多分给前轮越多，横向加速度越大分得越少
			else if (s.drive == Drive::AwdRear) { const double need = sat(((sR - sF) * s.ax[1].r / std::max(sp, 4.) - .05) / .35) * hb * (1 - .8 * sat(std::abs(ayG) / .8)) * (mode == Mode::Sport ? .75 : 1); const double c = lockT(sR, sF, J1, J0, std::min(s.centerCap * need, std::abs(To) * .5 + 40)); TR = To - c; TF = c; }
			else if (s.drive == Drive::AwdCenter) { const double c = lockT(sF, sR, J0, J1, s.centerCap * (.25 + .75 * sat(std::abs(sF - sR) / 4)) * hb); TF = To * .5 - c; TR = To * .5 + c; }
			else { const double need = (.25 * thr + sat(((sF - sR) * s.ax[0].r / std::max(sp, 4.) - .01) / .08)) * hb; const double c = lockT(sF, sR, J0, J1, std::min(s.centerCap * sat(need), std::abs(To) * .55 + 40)); TF = To - c; TR = c; }
			const bool ff = s.drive == Drive::FF; for (int a = 0; a < 2; ++a)
			{
				const double Ta = a ? TR : TF; const int l = a * 2; const bool main = ff ? a == 0 : a == 1; double cap = 0; if (main && s.diff == 1) cap = s.preload + s.lock * std::abs(Ta); else if (main && s.diff == 2) cap = s.preload + (s.lock - 1) / (s.lock + 1) * std::abs(Ta); if (a == 0 && s.drive == Drive::AwdCenter) cap = 30 + .25 * std::abs(Ta);
				const double c = lockT(w[l].omega, w[l + 1].omega, Iw[a], Iw[a], cap); Td[l] = Ta / 2 - c; Td[l + 1] = Ta / 2 + c;
			}
		}
		// 轮胎
		for (int i = 0; i < 4; ++i)
		{
			const int a = i / 2; Wheel& W = w[i]; const double r = s.ax[a].r; double Fx = 0, Fy = 0, vfx = 0; V3 fw, lt;
			if (W.contact && W.fz > 1)
			{
				fw = b.f * std::cos(W.steer) + b.r * std::sin(W.steer); fw = (fw - W.normal * fw.dot(W.normal)).unit(); lt = W.normal.cross(fw); const V3 pv = v + om.cross(hub[i] - b.u * r) - W.gvel; vfx = pv.dot(fw); const double vs = pv.dot(lt), av = std::abs(vfx), vc = std::hypot(vfx, vs), sx = W.omega * r - vfx;   // vc 接地点对地总速度：打横时向前的分量接近 0，车却仍在高速滑，“快停下”只能按 vc 判断
				const double kp = s.slipK, ap = s.slipA[a], Lx = .12, Ly = std::max(.10, (s.relax[a] + .12 * clamp(W.fz / Fs[a], 0, 2)) * (1 - .7 * std::min(W.slip, 1.2)));   // 侧向松弛长度随滑移缩短（刷子模型 1-Kα/3μFz，峰值处剩三成），下限约为接地印迹半长
				W.kappa = (W.kappa + h * sx / Lx) / (1 + h * av / Lx); W.alpha = (W.alpha - h * vs / Ly) / (1 + h * av / Ly);
				const double lim = 1.6 + 38.4 * smooth((vc - 2) / 2); double kn = W.kappa / kp, an = W.alpha / ap, rho = std::sqrt(kn * kn + an * an); if (rho > lim) { const double q2 = lim / rho; W.kappa *= q2; W.alpha *= q2; kn *= q2; an *= q2; rho = lim; }
				W.temp += (TyreShare * std::max(W.fx * sx - W.fy * vs, 0.) + TyreRoll * W.fz * av - TyreCool * (W.temp - TyreCold)) / TyreHeatCap * h;
				const double ld = W.fz / Fs[a], gm = W.mu * grip * tyreGrip(W.temp, sat((rho - 1) / 2.5)), m = s.mu[a] * gm * clamp(1.0 - s.loadSens[a] * (ld - 1), .6, 1.12); W.slip = rho;
				if (rho > 1e-6)
				{
					// 小滑移按归一化方向，完全滑动后按接地面真实滑动方向
					const double sl = sat((rho - 1) / 2.5), kx = kn / rho, ky = an / rho, ln = std::hypot(W.kappa, W.alpha) + 1e-9; double dx = lerp(kx, W.kappa / ln, sl), dy = lerp(ky, W.alpha / ln, sl); const double dn = std::hypot(dx, dy); dx /= dn; dy /= dn;
					const double f0 = m * W.fz * magic(rho, lerp(1.38, 1.50, dx * dx)); Fx = f0 * dx * s.mux * (1 - .5 * s.loadSens[a] * (ld - 1)) / (m / (s.mu[a] * gm)); Fy = f0 * dy;
					if (sx * vfx > 0 && Fx * sx > 0) Fx *= lerp(1, 1 / std::max(s.mux, 1.), smooth((rho - 1.5) / 2.5));   // 纵向比横向多出的抓地只属于峰值附近；驱动轮完全滑动后各方向摩擦相同
				}
				const double lo = sat(1 - vc / 3); if (lo > 0) { const double c = W.fz * .10 * lo; Fx += clamp(c * sx * 2, -m * W.fz * .3, m * W.fz * .3); Fy -= clamp(c * vs * 2, -m * W.fz * .3, m * W.fz * .3); }   // 静止附近的胎体阻尼
				W.slipX = sx; W.slipY = vs; W.heat += std::max(Fx * sx - Fy * vs, 0.) * h; const V3 ft = fw * Fx + lt * Fy + W.normal * W.fz; f += ft; t += (hub[i] - b.u * (r * .92 - clamp(W.comp, -.12, .18))).cross(ft);   // 作用点就是接地点：悬挂压缩多少，它离重心就近多少。漏掉这一项，侧倾时外侧力臂会虚增 8–10 cm，车打横就能被抓地力掀翻
			}
			W.fx = Fx; W.fy = Fy; slipSum += W.slip;
			// 制动：ABS 按滑移率调压
			double Tb = brk * brakeT[a] * brakeK[i]; const double sr = std::abs(vfx) > 1.5 ? (W.omega * r - vfx) / std::abs(vfx) * sgn(vfx) : 0;
			if (abs && brk > .05 && std::abs(vfx) > 2.5 && W.contact) { const double ks = 1 - .6 * sat(std::abs(W.alpha) / s.slipA[a]); if (sr < -.125 * ks) { W.abs = std::max(.12, W.abs - h * 14); absActive = true; } else if (sr > -.095 * ks) W.abs = std::min(1., W.abs + h * 7); } else W.abs = std::min(1., W.abs + h * 10);
			Tb = Tb * W.abs + W.tcs + W.esc; qb[i] += Tb * std::abs(W.omega) * h; if (in.handbrake && a == 1) Tb += handT; Tb += W.fz * r * .0115 * (1 + av2);
			W.omega += (Td[i] - Fx * r) / Iw[a] * h; const double dv = Tb / Iw[a] * h; W.omega = std::abs(W.omega) <= dv ? 0 : W.omega - sgn(W.omega) * dv; W.angle = std::fmod(W.angle + W.omega * h, 2 * Pi);
		}
		F += f * (1. / N); T += t * (1. / N); v += (f * (1 / s.mass) - V3{ 0, 0, G }) * h; const V3 tl{ t.dot(b.f), t.dot(b.r), t.dot(b.u) }; om += (b.f * (tl.x / I.x) + b.r * (tl.y / I.y) + b.u * (tl.z / I.z)) * h;
	}
	for (int i = 0; i < 4; ++i) if (const double C = s.brakeHeat[i / 2]; C > 0)   // 制动盘温升、随车速散热；超过衰退温度后摩擦系数下降，最多剩 55%
	{
		brakeTemp[i] += (qb[i] - (3 + 1.3 * sp) * (brakeTemp[i] - 25) * dt) / C; brakeK[i] = 1 - .45 * sat((brakeTemp[i] - s.brakeFade) / 350);
	}
	{ const double N2 = w[2].fz + w[3].fz; slide = N2 > 1 ? smooth((std::abs(w[2].alpha * w[2].fz + w[3].alpha * w[3].fz) / N2 / s.slipA[1] - 1)) * smooth((sp - 1) / 2) : 0; }
	axG = F.dot(b.f) / s.mass / G; ayG = F.dot(b.r) / s.mass / G;
}
}
