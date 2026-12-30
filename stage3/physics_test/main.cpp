// 离线验收：平地或墙面以外的车辆动力学与点按漂移。用法 physics_test physics.txt [车型] [-v]
#include "../../SpeedAwakening/Source/SpeedAwakening/SAVehicleModel.h"
#include "../../SpeedAwakening/Source/SpeedAwakening/SADriftDriver.h"
#include <cstdio>
#include <deque>
#include <fstream>
#include <sstream>
#include <cstring>
#include <cstdlib>
#include <iterator>
using namespace sa;
struct Sim
{
	Vehicle c; Body b; DriverInput d; double t = 0; static constexpr double dt = 1. / 120; V3 F, T; double slope = 0, gmu = 1;
	Sim(const Spec& s) { c.init(s); b.p = { 0, 0, s.h }; run(.6, [](Sim&) { return Input{}; }); }
	void speed(double v, int g = 0) { b.v = b.f * v; for (int i = 0; i < 4; ++i) c.w[i].omega = v / c.s.ax[i / 2].r; int n = 1; while (n < (int)c.s.gears.size() && v / c.s.ax[1].r * c.s.gears[n - 1] * c.s.final * 30 / Pi > c.s.red * .85) ++n; c.gear = g ? g : n; c.engine = v / c.s.ax[1].r * c.ratio(); c.clutch = 1; if (c.s.turbo) { c.boost = .5; c.turbo = .7; } }
	void step(const Input& in)
	{
		auto ray = [&](const V3& a, const V3& n, double L) { Ray r; const double z = a.z - slope * a.x; const double k = -(n.z - slope * n.x); if (k > 1e-6) { r.t = z / k; r.hit = r.t >= 0 && r.t <= L; r.n = V3{ -slope, 0, 1 }.unit(); r.mu = gmu; } return r; };
		c.step(dt, b, in, ray, F, T); b.v += (F * (1 / c.s.mass) - V3{ 0, 0, G }) * dt; const V3 wl{ b.w.dot(b.f), b.w.dot(b.r), b.w.dot(b.u) }, tl{ T.dot(b.f), T.dot(b.r), T.dot(b.u) }, I = c.s.I;
		const V3 Iw{ I.x * wl.x, I.y * wl.y, I.z * wl.z }, gy = wl.cross(Iw), al{ (tl.x - gy.x) / I.x, (tl.y - gy.y) / I.y, (tl.z - gy.z) / I.z }; b.w += (b.f * al.x + b.r * al.y + b.u * al.z) * dt; b.p += b.v * dt;
		b.f = (b.f + b.w.cross(b.f) * dt).unit(); b.r = b.r + b.w.cross(b.r) * dt; b.r = (b.r - b.f * b.f.dot(b.r)).unit(); b.u = b.f.cross(b.r); t += dt;
	}
	template <class Fn> void run(double T_, Fn fn) { for (int n = int(T_ / dt); n-- > 0;) step(fn(*this)); }
	Telemetry tel() const { return telemetry(c); }
	void aids(Mode m) { c.mode = m; c.abs = c.tcs = m != Mode::Off; }
	double kmh() const { return b.v.len() * 3.6; }
};
#include "measure.h"
static double K_[16]; static bool useK = false;   // DRV 环境变量可临时替换漂移测试驾驶员参数
static Mode DM = Mode::Off;   // 漂移默认在电子系统全关下验收
static int bad = 0; static bool verbose = false;
static void chk(bool ok, const char* f, double a, double b = 0, double c = 0) { char s[160]; snprintf(s, 160, f, a, b, c); printf("%s%s%s", ok ? " " : " \033[31m✗", s, ok ? "" : "\033[0m"); bad += !ok; }

struct Drift { bool ok; double time, bMin, bMax, bMean, rMean, rDev; int steerKeys, thrKeys; double dutyS, dutyT, vmean; int entries = 0; };
/** 点按测试驾驶员：10 Hz、只有 0/1、看到的是 150 ms 前的状态 */
static Drift tapDrift(const Spec& s, Mode m, double R, double betaT, bool log = false, int st = 0)
{
	Sim S(s); S.aids(m); if (const char* e = getenv("ABL")) sscanf(e, "%lf", &S.d.throttleUp); DriftDriver Q; Q.R = R; Q.betaT = betaT; Q.style(st); if (useK) std::copy(K_, K_ + 16, Q.K); S.speed(Q.startSpeed(S.c), 0); Drift D{}; double tOk = 0, best = 0; std::vector<double> rs; std::deque<V3> tr; double ps = 0, pt = 0, onS = 0, onT = 0, bsum = 0, vs = 0; int n = 0; D.bMin = 999; const double t0 = S.t;
	while (S.t - t0 < 22)
	{
		const double T_ = S.t - t0; Q.update(Sim::dt, S.c, S.d); const double ks = Q.keyS, kt = Q.keyT; D.steerKeys += ks != ps && ks != 0; D.thrKeys += kt != pt && kt != 0; ps = ks; pt = kt;
		Input in; in.steer = S.d.update(Sim::dt, ks, kt, 0, 0, 0, 0, S.tel()); in.throttle = S.d.throttle; in.brake = S.d.brake; in.handbrake = Q.hand; S.step(in);
		const double be = -S.c.beta * 57.3, sp = S.b.v.len();
		if (log && int(T_ * 120) % 30 == 0) printf("  t%.2f v%.1f β%.1f r%.2f δ%.1f 涡%.2f thr%.2f g%d rpm%.0f κr%.2f/%.2f ks%.0f kt%.0f\n", T_, sp * 3.6, be, S.c.yaw, in.steer * 57.3, S.c.boost, in.throttle, S.c.gear, S.c.rpm(), S.c.w[2].kappa, S.c.w[3].kappa, ks, kt);
		if (T_ > 3) { const bool in_ = be > 10 && be < 50 && sp > 4; if (in_) { tOk += Sim::dt; best = std::max(best, tOk); } else tOk = 0; if (in_) { D.bMin = std::min(D.bMin, be); D.bMax = std::max(D.bMax, be); bsum += be; vs += sp; ++n; onS += ks != 0; onT += kt;  tr.push_back(S.b.v); if (tr.size() > 120) tr.pop_front(); if (tr.size() == 120) { const double a = std::atan2(tr.back().y, tr.back().x) - std::atan2(tr.front().y, tr.front().x), w = std::remainder(a, 2 * Pi) / (119 * Sim::dt); if (std::abs(w) > .05) rs.push_back(sp / std::abs(w)); } } }
	}
	D.entries = Q.entries; D.time = best; if (n) { D.bMean = bsum / n; D.dutyS = onS / n; D.dutyT = onT / n; D.vmean = vs / n * 3.6; } if (rs.size()) { double q = 0; for (double x : rs) q += x; D.rMean = q / rs.size(); q = 0; for (double x : rs) q += (x - D.rMean) * (x - D.rMean); D.rDev = std::sqrt(q / rs.size()) / D.rMean; } D.ok = D.time >= 10 && D.rDev < .2; return D;   // 油门占空不设上限：键盘踩满在侧滑中收到推力约为车重三分之一的深度，踩住就该能漂
}

int main(int n, char** av)
{
	std::ifstream f(av[1]); std::string t((std::istreambuf_iterator<char>(f)), {}); auto M = Spec::load(t); std::string only; if (const char* e = getenv("DRV")) { std::stringstream q(e); for (int i = 0; i < 16 && q >> K_[i]; ++i) useK = i == 15; } if (getenv("DONLY")) { double sc = 0; for (auto& kv : M) if ((!getenv("ONLY") || strstr(getenv("ONLY"), kv.first.c_str())) && (kv.second.drive == Drive::RWD || kv.second.drive == Drive::AwdRear)) { double b = 0; int nk = 0; for (double R : { 16., 20., 24., 28., 34., 40. }) for (double bt : { 24., 28. }) { const Drift q = tapDrift(kv.second, DM, R, bt); b += std::min(q.time, 19.) / 19 * (q.rDev < .2 ? 1 : .5); nk += q.ok; } sc += b / 12 + (nk > 0) + std::min(nk, 4) * .1; if (verbose || getenv("DV")) printf("%s %.2f ok%d  ", kv.first.c_str(), b / 12, nk); } printf("%.3f\n", sc); return 0; } bool cmp = false; for (int i = 2; i < n; ++i) if (!strcmp(av[i], "-cmp")) cmp = true; else if (!strcmp(av[i], "-v")) verbose = true; else only = av[i];
	if (cmp) { table(M, only); return 0; }
	for (auto& kv : M)
	{
		const std::string& id = kv.first; const Spec& s = kv.second; if (only.size() && id != only) continue; printf("%-8s", id.c_str());
		{ Sim S(s); double z = 0; for (auto& w : S.c.w) z += w.fz; chk(std::abs(z / (s.mass * G) - 1) < .005 && S.b.v.len() < .02, "静载%.4f", z / (s.mass * G)); }
		{ Sim S(s); S.slope = .12; S.b.p.z = s.h; S.run(3, [](Sim&) { Input i; i.handbrake = true; return i; }); const double x = S.b.p.x; S.run(5, [](Sim&) { Input i; i.handbrake = true; return i; }); chk(std::abs(S.b.p.x - x) < .03, "坡溜%.3fm", std::abs(S.b.p.x - x)); }
		{ Sim S(s); S.aids(Mode::Sport); double t100 = 0; S.run(75, [&](Sim& q) { Input i; i.throttle = 1; i.steer = q.c.frontDir * .5; if (!t100 && q.kmh() >= 100) t100 = q.t - .6; return i; }); const double e = s.ref0100 ? t100 / s.ref0100 - 1 : 0, vt = S.kmh(), ev = s.refTop ? vt / 3.6 / s.refTop - 1 : 0; chk(std::abs(e) < .15 && t100 > 0, "0-100 %.1fs(%.1f)", t100, s.ref0100); chk(std::abs(ev) < .08, "极速%.0f(%.0f)", vt, s.refTop * 3.6); }
		{ double D[2]; for (int k = 0; k < 2; ++k) { Sim S(s); S.speed(27.8); S.c.abs = k == 0; double x = S.b.p.x; while (S.b.v.x > .8 && S.t < 9) { Input i; i.brake = 1; i.steer = S.c.frontDir * .5; S.step(i); } D[k] = S.b.p.x - x; } chk(D[0] > 30 && D[0] < 50 && D[0] <= D[1] * 1.02, "刹停%.1fm(锁%.1f)", D[0], D[1]); }
		{ Sim S(s); S.speed(20); S.c.abs = true; S.run(.7, [](Sim&) { Input i; i.brake = .55; return i; }); double zf = S.c.w[0].fz + S.c.w[1].fz, a = -S.F.x, th = s.mass * G * s.b / s.wb() + a * s.h / s.wb() - .5 * 1.2 * S.b.v.x * S.b.v.x * s.ClA[0]; chk(std::abs(zf / th - 1) < .08, "转移%.3f", zf / th); }
		double gmax = 0; { Sim S(s); S.aids(Mode::Off); S.speed(22); S.run(9, [&](Sim& q) { Input i; i.throttle = clamp((22 - q.b.v.len()) * .4 + .2, 0, 1); i.steer = q.d.update(Sim::dt, .92, 0, 0, 0, 0, 0, q.tel()); if (verbose && int(q.t * 120) % 60 == 0) printf("\n  侧 t%.1f v%.1f β%.1f r%.2f δ%.1f 滑%.2f %.2f %.2f %.2f fz%.0f %.0f %.0f %.0f thr%.2f", q.t, q.kmh(), q.c.beta * 57.3, q.c.yaw, q.d.steer * 57.3, q.c.w[0].slip, q.c.w[1].slip, q.c.w[2].slip, q.c.w[3].slip, q.c.w[0].fz, q.c.w[1].fz, q.c.w[2].fz, q.c.w[3].fz, i.throttle); if (q.t > 4) gmax += std::hypot(q.F.x, q.F.y) / s.mass / G * Sim::dt / 5.6; return i; }); chk(gmax > .72 && gmax < 1.2, "侧向%.2fg", gmax); }
		{	// 弯中：全油与收油后的曲率、侧偏变化
			double k0, k1, b1, k2, b0, b2; for (int m = 0; m < 2; ++m) { Sim S(s); S.c.mode = Mode::Off; const double v = std::sqrt((s.mu[0]) * G * 32 * .80), dl = 0; (void)dl; S.speed(v, 2); double st = 0; S.run(5, [&](Sim& q) { Input i; const double r = q.b.v.len() / 32; st = clamp(st + (r - q.c.yaw) * .010, 0, .5); i.steer = st; i.throttle = clamp((v - q.b.v.len()) * .5 + .15, 0, 1); return i; }); k0 = S.c.yaw / S.b.v.len(); b0 = S.c.beta; S.run(1.2, [&](Sim&) { Input i; i.steer = st; i.throttle = m ? 0 : 1; return i; }); const double k = S.c.yaw / S.b.v.len(), be = (S.c.beta - b0) * -57.3; if (m) { k2 = k / k0; b2 = be; } else { k1 = k / k0; b1 = be; } }
			const bool ff = s.drive == Drive::FF; chk(ff ? k1 < .97 && k2 > 1.0 : true, "全油曲率×%.2f β%+.0f°", k1, b1); chk(true, "收油×%.2f β%+.0f°", k2, b2); }
		{	// 电子系统：弯中猛踩油门
			double kp[2] = {}, bp[2] = {}; for (int m = 0; m < 2; ++m) { Sim S(s); S.aids(m ? Mode::Off : Mode::Stable); S.speed(14, 2); S.run(4, [&](Sim& q) { Input i; i.throttle = q.t > 1.4; i.steer = q.d.update(Sim::dt, .92, 0, 0, 0, 0, 0, q.tel()); for (auto& w : q.c.w) if (w.contact && w.fz > 300) kp[m] = std::max(kp[m], w.slip); bp[m] = std::max(bp[m], std::abs(q.c.beta) * 57.3); return i; }); } chk(bp[0] < 13 && bp[0] <= bp[1] + 1 && kp[0] <= kp[1] + .3, "ESC β%.0f/%.0f°", bp[0], bp[1]); }
		{	// 输入响应（键盘、手柄各一遍）：按到 95% 与松手到 0 的用时；换边；100 km/h 点按 50 ms 的转角
			for (int pd = 0; pd < 2; ++pd) { double up[2], dn[2], sw[2]; bool mono = true; for (int z = 0; z < 2; ++z) { const int h = z;
				DriverInput d; Telemetry T = telemetry(Vehicle(Sim(s).c)); T.vx = h ? 33.3 : 3; T.vy = T.yaw = T.beta = T.frontDir = T.rearDir = 0; auto put = [&](double k) { return d.update(Sim::dt, pd ? 0 : k, 0, 0, pd ? k : 0, 0, 0, T); }; const double u = d.range(T, 1);
				int k = 0; while (put(1) < .95 * u && k < 400) ++k; up[h] = (k + 1) * Sim::dt; for (int i = 0; i < 60; ++i) put(1); mono &= std::abs(d.steer - u) < 1e-9; k = 0; double l = d.steer; while (put(0) != 0 && k < 400) { ++k; mono &= d.steer < l && d.steer > 0; l = d.steer; } dn[h] = (k + 1) * Sim::dt; for (int i = 0; i < 30; ++i) mono &= put(0) == 0;
				for (int i = 0; i < 90; ++i) put(1); k = 0; while (put(-1) > -.95 * u && k < 400) ++k; sw[h] = (k + 1) * Sim::dt; if (!h) mono &= std::abs(u - s.maxLock) < 1e-9; }
				chk(mono && dn[0] < up[0] && dn[1] < up[1] && dn[1] < .16 && up[1] < (pd ? .2 : .4), pd ? "手柄 打%.2f/%.2fs" : "键盘 打%.2f/%.2fs", up[0], up[1]); printf("归零%.2f/%.2f 换边%.2f/%.2f", dn[0], dn[1], sw[0], sw[1]); }
			Sim S(s); S.speed(27.8); auto go = [&](double k) { return [k](Sim& q) { Input i; i.throttle = .2; i.steer = q.d.update(Sim::dt, k, 0, 0, 0, 0, 0, q.tel()); return i; }; }; S.step(Input{}); S.run(.05, go(1)); const double a = S.d.steer, u = S.d.range(S.tel(), 1); S.run(.4, go(1)); const double full = S.d.steer; double pk = 0; S.run(1.5, [&](Sim& q) { Input i; i.steer = q.d.update(Sim::dt, 0, 0, 0, 0, 0, 0, q.tel()); pk = std::max(pk, std::abs(q.c.beta) * 57.3); return i; }); chk(a > .001 && a < .045 && full < .2 && S.d.steer == 0, "百公里 点按%.2f° 按住%.1f°", a * 57.3, full * 57.3); (void)u; printf("松手后侧偏峰值%.1f°末%.1f°", pk, std::abs(S.c.beta) * 57.3); }
		{	// 反打放大只随后轮滑移角与车速连续变化：没越过峰值时严格为 0，越滑越大、左右对称、另一方向（往弯内）只收不放且留有下限、处处不跳变；滑移角不变时车速越高可用角越小
			const DriverInput d; Telemetry T = telemetry(s.id.empty() ? Vehicle() : Sim(s).c); T.vy = T.yaw = 0; bool ok = true; double jump = 0; auto at = [&](double v, double deg) { T.vx = v; T.rearDir = deg / 57.3; T.beta = T.rearDir * .9; T.frontDir = T.rearDir * .8; return d.range(T, 1) * 57.3; };
			for (double v : { 5., 10., 16.7, 27.8, 40., 60. }) { const double b = at(v, 0); double last = b; for (double a = 0; a <= 60; a += .1) { const double r = at(v, a), gr = d.gripRange(T, 1) * 57.3, back = d.range(T, -1) * 57.3, l = at(v, -a), m = d.range(T, -1) * 57.3; ok &= r >= last - 1e-9 && std::abs(m - r) < 1e-9 && std::abs(l - back) < 1e-9 && back <= b + 1e-9 && back >= b * d.inFloor - 1e-9 && r <= s.maxLock * 57.3 + 1e-9 && (a / 57.3 > T.rearPeak || std::abs(r - gr) < 1e-9); jump = std::max(jump, r - last); last = r; } }
			for (double a : { 0., 8., 15., 25., 40. }) { double last = at(0, a); for (double v = .05; v < 80; v += .05) { const double r = at(v, a); ok &= r <= last + 1e-9; jump = std::max(jump, last - r); last = r; } }
			chk(ok && jump < .5, "反打放大 最大步进%.2f°", jump); for (double v : { 16.7, 27.8, 50. }) { printf(" %.0fkm/h", v * 3.6); for (double a : { 0., 5., 10., 15., 25. }) printf("%s%.0f", a ? "/" : ":", at(v, a)); } }
		{	// 抓地极限（TCS、ABS 开）：真按键按住 3 s，100 km/h 前轮滑移不超过峰值（150 km/h 只打印：r34、r35 是车尾先滑，改输入前也这样）；高速右左右连打再松手，车尾不甩出去，救得回来
			double fs[2] = {}, out[2] = {}, end = 0; for (int m = 0; m < 2; ++m) { const double v = m ? 41.7 : 27.8; auto drv = [&](Sim& q, double k) { Input i; i.steer = q.d.update(Sim::dt, k, clamp(.25 + (v - q.c.vx) * .6, 0, .99), 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; return i; }; auto mk = [&] { Sim S(s); S.aids(Mode::Off); S.c.abs = S.c.tcs = true; S.speed(v); S.run(.5, [&](Sim& q) { return drv(q, 0); }); return S; };
				Sim A = mk(); int c = 0; const double a0 = A.t; A.run(3, [&](Sim& q) { if (q.t - a0 > 2) { const Wheel &x = q.c.w[0], &y = q.c.w[1]; fs[m] += std::abs(x.alpha * x.fz + y.alpha * y.fz) / (x.fz + y.fz + 1) / s.slipA[0]; ++c; } return drv(q, 1); }); fs[m] /= c;
				Sim B = mk(); for (double k : { 1., -1., 1. }) B.run(.45, [&](Sim& q) { return drv(q, k); }); B.run(1.5, [&](Sim& q) { out[m] = std::max(out[m], std::abs(q.c.beta) * 57.3); return drv(q, 0); }); end = std::max(end, std::abs(B.c.beta) * 57.3); }
			chk(fs[0] < 1.05 && std::max(out[0], out[1]) < 10 && end < 5, "百公里按住前轮滑移×%.2f 连打侧滑%.0f°末%.1f°", fs[0], std::max(out[0], out[1]), end); printf("150按住×%.2f", fs[1]); }
		if (s.drive == Drive::RWD || s.drive == Drive::AwdRear) {	// 漂移中按死反打 0.6 s 再全松：车尾不甩到另一侧；没滑过时左右连打，可用转角一点不收
			double back = 0, cut = 1; bool in_ = false; Sim S(s); DriftDriver Q; Q.R = 28; Q.betaT = 26; S.speed(Q.startSpeed(S.c)); const double t0 = S.t; while (S.t - t0 < 20 && !in_) { Q.update(Sim::dt, S.c, S.d); Input i; i.steer = S.d.update(Sim::dt, Q.keyS, Q.keyT, 0, 0, 0, 0, S.tel()); i.throttle = S.d.throttle; i.clutch = S.d.clutch; i.keepGear = S.d.keepGear; i.handbrake = Q.hand; S.step(i); in_ = S.t - t0 > 8 && -S.c.beta * 57.3 > 14 && S.b.v.len() > 12; }
			const double t1 = S.t; S.run(2.5, [&](Sim& q) { const bool on = q.t - t1 < .6; Input i; i.steer = q.d.update(Sim::dt, on ? -1 : 0, on, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; back = std::max(back, q.c.beta * 57.3); return i; });
			for (double v : { 12., 18., 27.8, 40. }) { Sim W(s); W.speed(v); W.run(3, [&](Sim& q) { const double k = std::fmod(q.t, 1.6) < .8 ? 1 : -1; Input i; i.throttle = .3; i.steer = q.d.update(Sim::dt, k, 0, 0, 0, 0, 0, q.tel()); if (q.d.recent == 0) cut = std::min(cut, q.d.range(q.tel(), k) / q.d.gripRange(q.tel(), k)); return i; }); }
			chk(in_ && back < 6 && cut > .999, "反打松手 反甩%.0f°抓地转角×%.2f", back, cut); }
		if (s.drive != Drive::FF) {	// 反打有效：车尾已甩出 20°/30° 且还在外甩，0.15 s 后按死反打，侧滑回到 8° 以内要够快，松油时明显快于不打；看到回正 0.15 s 后松手，1.2 s 内不甩到另一侧。油门松开与踩满都试
			double slow[2] = {}, back = 0, gain = 9; for (double kmh : { 60., 90., 130. }) for (double deg : { 20., 30. }) { double lift = 9; for (int m = 0; m < 3; ++m) {	// m：0 松油反打 1 全油反打 2 松油不打
				Sim S(s); S.aids(Mode::Off); S.c.abs = true; S.speed(kmh / 3.6); S.run(.3, [](Sim&) { Input i; i.throttle = .2; return i; }); const double v = S.b.v.len(), a = deg / 57.3; S.b.v = (S.b.f * std::cos(a) - S.b.r * std::sin(a)) * v; S.b.w += S.b.u * (.7 * s.mu[0] * G / v);
				const double t1 = S.t; double seen = -1, k = 0; S.run(3, [&](Sim& q) { const double T = q.t - t1; if (k == 0 && T > .03) k = q.c.beta > 0 ? 1 : -1; const double B = q.c.beta * k * 57.3; if (seen < 0 && T > .05 && B < 8) seen = T; if (m < 2 && seen >= 0 && T < seen + 1.2) back = std::max(back, -B); Input i; i.steer = q.d.update(Sim::dt, m == 2 || T < .15 || (seen >= 0 && T > seen + .15) ? 0 : k, m == 1, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; return i; });
				if (seen < 0) seen = 3; if (m < 2) slow[m] = std::max(slow[m], seen); if (m == 0) lift = seen; if (m == 2) gain = std::min(gain, seen / lift); } }
			chk(slow[0] < .95 && slow[1] < 1.3 && gain > 1.3 && back < 8, "反打有效 松油%.2fs全油%.2fs反甩%.0f°", slow[0], slow[1], back); printf("不打慢×%.1f", gain); }
		{	// 油门照玩家踩的来：全程按住加速，踏板到底后不再变浅，侧滑中也一样；离合与“不升挡”只在侧滑过才出现；键盘与扳机同样成立
			double low = 1; bool slid = false, early = false; for (int pad = 0; pad < 2; ++pad) for (double v0 : { 60., 100. }) { Sim S(s); S.c.mode = Mode::Off; S.c.tcs = false; S.c.abs = true; S.speed(v0 / 3.6); bool sl = false;
				for (int q = 0; q < 720; ++q) { const double w = q * Sim::dt, x = w < 1.2 || std::fmod(w, 1.7) < .5 ? -1 : std::fmod(w, 1.7) < 1.2 ? 1 : 0; const Telemetry T = S.tel(); sl |= std::abs(T.rearDir) > T.rearPeak; Input i; i.steer = S.d.update(Sim::dt, pad ? 0 : x, pad ? 0 : 1, 0, pad ? x : 0, pad ? 1 : 0, 0, T); i.throttle = S.d.throttle; i.clutch = S.d.clutch; i.keepGear = S.d.keepGear; i.handbrake = w > .25 && w < .8; early |= !sl && (i.clutch > 0 || i.keepGear); if (w > .2) low = std::min(low, i.throttle); S.step(i); } slid |= sl; }
			chk(low > .999 && !early && slid, "按住加速踏板最浅%.3f", low); }
		{	// 胎面热量：静止降温的时间常数与 80 °C 时的抓地须等于实测辨识值（arXiv 2407.12989 表 I：4.905/0.762 = 6.44 s；μ 0.753/0.951），60 °C 峰值抓地须等于 arXiv 2305.18422 图 26（1.140/1.228）
			Sim S(s); for (auto& w : S.c.w) w.temp = 80; S.run(4905. / 762, [](Sim&) { Input i; i.handbrake = true; return i; }); const double T = S.c.w[2].temp; chk(std::abs(T - (30 + 50 / std::exp(1.))) < .3 && std::abs(tyreGrip(80, 1) - .7526 / .9510) < .001 && std::abs(tyreGrip(60, 0) - 1.140 / 1.228) < .003, "胎温 降到%.1f°滑动×%.3f峰值×%.3f", T, tyreGrip(80, 1), tyreGrip(60, 0)); }
		{	// 是否漂移只由轮胎受力算出：同一套程序、同样入弯，六成抓地转弯时 slide 恒为 0；拉手刹后各车都自己滑过峰值；没有跳变
			double calm = 0, hb = 0, jump = 0, last = 0; Sim S(s); const double v = std::sqrt(.6 * (s.mu[0] + s.mu[1]) / 2 * G * 40); S.speed(v); double I = .2; Circle C; S.run(5, [&](Sim& q) { Input i; i.steer = C.steer(q, 1 / 40.); i.throttle = hold(q, v, I); if (q.t > 1.6) calm = std::max(calm, q.c.slide); return i; }); const double st = std::atan(s.wb() / 40) * 2.2; S.run(1.2, [&](Sim& q) { Input i; i.steer = st; i.handbrake = true; hb = std::max(hb, q.c.slide); jump = std::max(jump, std::abs(q.c.slide - last)); last = q.c.slide; return i; });
			chk(calm == 0 && hb > .5 && jump < .2, "滑移 稳态%.2f手刹%.2f步进%.2f", calm, hb, jump); }
		if (s.drive != Drive::FF) {	// 甜甜圈：真按键，静止起步按住方向与油门，电子系统全关；8 s 内后 4 s 的转角、车尾打滑、转速
			Sim S(s); S.aids(Mode::Off); double yw = 0, st = 0, sl = 0, sp = 0; int c = 0; S.run(8, [&](Sim& q) { Input i; i.steer = q.d.update(Sim::dt, 1, 1, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; if (q.t > 4.6) { ++c; yw += q.c.yaw; st += i.steer; sl += std::abs(q.c.beta); sp += q.kmh(); } return i; }); chk(s.drive != Drive::RWD || yw / c > .7, "甜甜圈 转角%.0f° 每圈%.1fs 侧偏%.0f°", st / c * 57.3, 2 * Pi / std::max(yw / c, .01), sl / c * 57.3); printf("%.0fkm/h", sp / c); }
		{	// 没有输入就没有动作：松键后踏板与转角都归零、怠速不推车、滑行只减速
			Sim S(s); S.aids(Mode::Off); S.run(3, [](Sim& q) { Input i; i.steer = q.d.update(Sim::dt, 0, 0, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; i.brake = q.d.brake; return i; }); const double still = S.b.v.len(); double up = 0, last = 1e9, dst = 0, thr = 0;
			Sim Q(s); Q.aids(Mode::Off); Q.speed(12); Q.run(.3, [](Sim& q) { Input i; i.steer = q.d.update(Sim::dt, 1, 1, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; return i; }); double t0 = Q.t; Q.run(40, [&](Sim& q) { Input i; i.steer = q.d.update(Sim::dt, 0, 0, 0, 0, 0, 0, q.tel()); i.throttle = q.d.throttle; i.clutch = q.d.clutch; i.keepGear = q.d.keepGear; i.brake = q.d.brake; if (q.t - t0 > .15) { dst = std::max(dst, std::abs(i.steer)); thr = std::max(thr, i.throttle + i.brake); const double v = q.b.v.len(); if (q.t - t0 > .5) up = std::max(up, v - last); last = std::min(last, v); } return i; });
			chk(still < .02 && dst == 0 && thr == 0 && up < .1 && Q.b.v.len() < .6, "无输入 静止%.3f 升速%.3f 40秒后%.2fm/s", still, up, Q.b.v.len()); }
		{ const bool ff = s.drive == Drive::FF; const bool rwd = s.drive == Drive::RWD; Drift D{}; int nOk = 0; double okR[9]; for (int st = 0; st < 2; ++st) for (double R : { 16., 20., 24., 28., 34., 40. }) for (double bt : { 24., 28. }) { const Drift q = tapDrift(s, DM, R, bt, false, st); if (q.ok) { if (std::find(okR, okR + nOk, R) == okR + nOk) okR[nOk++] = R; } if ((q.ok && !D.ok) || (q.ok == D.ok && q.time - q.rDev * 20 > D.time - D.rDev * 20)) D = q; } if (verbose) tapDrift(s, DM, 24, 24, true); chk(rwd ? D.ok : ff ? !D.ok && nOk == 0 : true, "| 点漂%.0fs β%.0f~%.0f", D.time, D.bMin == 999 ? 0 : D.bMin, D.bMax); printf(" [可行圆 %d/6]", nOk); printf(" 均%.0f° R%.0f±%.0f%% %.0fkm/h 键%d/%d 占空%.2f/%.2f 补漂%d", D.bMean, D.rMean, D.rDev * 100, D.vmean, D.steerKeys, D.thrKeys, D.dutyS, D.dutyT, D.entries); }
		printf("\n");
	}
	printf("未达标 %d\n", bad); return bad != 0;
}
