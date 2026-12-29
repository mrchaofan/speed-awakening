// 离线渲染与验收：用真实动力学跑“怠速→全油拉升→换挡→收油回火→怠速”，输出 float32 原始音频与状态表。
// sound_test physics.txt sound.txt 车型 输出前缀 [run|steady 转速 油门 秒|cost|states 状态csv]
#include "../../SpeedAwakening/Source/SpeedAwakening/SAAudioMix.h"
#include "../../SpeedAwakening/Source/SpeedAwakening/SAEngineMap.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
using namespace sa;
static std::string slurp(const char* f) { std::ifstream i(f); std::stringstream s; s << i.rdbuf(); return s.str(); }
struct Out { std::vector<float> d; sas::EngineSynth* E; std::vector<float> a, b, c; void go(int n) { a.resize(n); b.resize(n); c.resize(n); E->render(a.data(), b.data(), c.data(), n); for (int i = 0; i < n; ++i) { d.push_back(a[i]); d.push_back(b[i]); d.push_back(c[i]); } } void save(const std::string& f) { FILE* o = fopen(f.c_str(), "wb"); fwrite(d.data(), 4, d.size(), o); fclose(o); } };
int main(int n, char** v)
{
	if (n < 6) return 1; auto P = Spec::load(slurp(v[1])); auto Q = sas::EngineSpec::load(slurp(v[2])); const std::string id = v[3], pre = v[4], mode = v[5]; if (!P.count(id) || !Q.count(id)) { printf("缺少 %s\n", id.c_str()); return 1; }
	Spec s = P[id]; sas::EngineSpec q = Q[id]; sas::useSpec(q, s); sas::EngineSynth E; E.init(q, 48000, 7); std::vector<float> pops; std::vector<sas::EngineIn> ins; E.popLog = &pops; Out o; o.E = &E; std::string csv = "t,rpm,thr,load,cut,shift,boost,gear,kmh,phase,egt,fuel\n"; char L[200];
	auto log = [&](double t, const sas::EngineIn& e, int g) { snprintf(L, 200, "%.4f,%.2f,%.3f,%.3f,%.0f,%.0f,%.3f,%d,%.1f,%.6f,%.0f,%.3f\n", t, e.rpm, e.throttle, e.load, e.cut, e.shift, e.boost, g, e.speed * 3.6, E.fired, E.egt, E.fuel); csv += L; };
	if (mode == "steady") { sas::EngineIn e; e.rpm = float(atof(v[6])); e.throttle = e.load = float(atof(v[7])); e.boost = s.turbo && e.load > .3f && e.rpm > 2500 ? e.load : 0; if (e.load < .06f) { e.throttle = 0; e.load = e.rpm < s.idle * 1.2 ? .05f : 0; } e.speed = 20; for (int i = 0; i < int(atof(v[8]) * 60); ++i) { E.set(e); o.go(800); log(i / 60., e, 3); } }
	else if (mode == "cost") { sas::EngineIn e; e.rpm = float(s.red * .9); e.throttle = e.load = 1; e.boost = 1; std::vector<float> a(1024), b(1024), c(1024), m2(2048); double mx = 0; auto t0 = std::chrono::steady_clock::now(); sas::Mixer X; X.init(48000); { auto e2 = std::make_unique<sas::EngineSynth>(); e2->init(q, 48000, 7); X.setEngine(e2); } sas::MixIn I; I.eng = e; I.speed = 40; I.scrape = .5f; I.train = 1; I.river = 1; for (int k = 0; k < 4; ++k) I.w[k] = { 8, 30, 40, 1, 0 }; for (int k = 0; k < sas::MaxNpc; ++k) { I.npc[k].id = k; I.npc[k].dist = 10; I.npc[k].speed = 20; } const int N = 2000; for (int i = 0; i < N; ++i) { auto t1 = std::chrono::steady_clock::now(); if (n > 6) { if (i % 20 == 0) X.hit({ 5000, 0, 5, 0 }); X.set(I); X.render(m2.data(), 1024); } else { E.set(e); E.render(a.data(), b.data(), c.data(), 1024); } mx = std::max(mx, std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count()); } const double T = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); printf("%s 实时占比 %.2f%% 每16.7ms帧 %.3f ms 单块最大 %.3f ms\n", id.c_str(), T / (N * 1024 / 48000.) * 100, T / (N * 1024 / 48000.) * 16.667, mx * 1e3); return 0; }
	else if (mode == "check")   // 回火因果、可复现性、断油节奏、内存
	{
		auto Case = [&](float rpm, float load, double heat, float r2, float lift, bool shift, uint32_t seed) { sas::EngineSynth e; e.init(q, 48000, seed); std::vector<float> a(800), b(800), c2(800); auto Go = [&](float r, float l, double T, bool s2) { for (int i = 0; i < int(T * 60); ++i) { sas::EngineIn x; x.rpm = r; x.throttle = s2 ? 1 : l; x.load = l; x.shift = s2; x.boost = s.turbo ? l : 0; e.set(x); e.render(a.data(), b.data(), c2.data(), 800); } }; Go(rpm, load, heat, false); const int p0 = e.pops; if (shift) Go(r2, 0, .13, true); else Go(r2, lift, 2.5, false); return std::pair<int, int>(p0, e.pops - p0); };
		const float R = float(s.red); int hot = 0, sh = 0, mn = 99, mx = 0; for (uint32_t k = 1; k <= 20; ++k) { auto p = Case(R * .85f, 1, 6, R * .7f, 0, false, k); hot += p.second; mn = std::min(mn, p.second); mx = std::max(mx, p.second); sh += Case(R * .92f, 1, 6, R * .8f, 0, true, k).second; }
		int cold = 0, slow = 0, hold = 0, load = 0; for (uint32_t k = 1; k <= 20; ++k) { cold += Case(R * .85f, 1, .4, R * .7f, 0, false, k).second; slow += Case(R * .30f, .3f, 6, R * .28f, 0, false, k).second; auto p = Case(R * .85f, 1, 6, R * .85f, 1, false, k); load += p.first; hold += p.second; }
		const auto A = Case(R * .85f, 1, 6, R * .7f, 0, false, 3), B = Case(R * .85f, 1, 6, R * .7f, 0, false, 3); printf("%-8s 热机收油 %4.1f 次(%d~%d) 换挡 %.2f 次 | 冷管收油 %.2f 低速收油 %.2f 不收油 %d | 同种子重复 %s\n", id.c_str(), hot / 20., mn, mx, sh / 20., cold / 20., slow / 20., load + hold, A == B ? "一致" : "不一致"); return 0;
	}
	else if (mode == "scene")   // 混音场景：逐项单独渲染 4 s 立体声，供 analyze_mix.py 量指标
	{
		auto Go = [&](const char* name, auto fn) { sas::Mixer M; M.init(48000); auto e2 = std::make_unique<sas::EngineSynth>(); e2->init(q, 48000, 7); M.setEngine(e2); std::vector<float> w(1600), all; for (int i = 0; i < 300; ++i) { sas::MixIn I; I.city = 0; I.wall = 40; I.eng.rpm = 4000; I.eng.throttle = I.eng.load = .8f; I.vEngine = 0; fn(I, M, i); M.set(I); M.render(w.data(), 800); if (i >= 60) all.insert(all.end(), w.begin(), w.end()); } FILE* f = fopen((pre + "_" + name + ".mix").c_str(), "wb"); fwrite(all.data(), 4, all.size(), f); fclose(f); };
		using MI = sas::MixIn; using MX = sas::Mixer; auto Eng = [](MI& I) { I.vEngine = 1; };
		Go("engine", [&](MI& I, MX&, int) { Eng(I); }); Go("inside", [&](MI& I, MX&, int) { Eng(I); I.inside = .85f; I.dist = 3.2f; }); Go("mute", [&](MI& I, MX&, int i) { Eng(I); if (i > 120) I.car = 0; }); Go("zero", [&](MI& I, MX&, int) { Eng(I); I.vMaster = 0; });
		Go("squeal", [&](MI& I, MX&, int) { for (auto& x : I.w) x = { 7, 25, 25, 1, 0 }; }); Go("grass", [&](MI& I, MX&, int) { for (auto& x : I.w) x = { 7, 25, 25, 1, 1 }; }); Go("roll100", [&](MI& I, MX&, int) { I.speed = 27.8f; }); Go("roll200", [&](MI& I, MX&, int) { I.speed = 55.6f; }); Go("scrape", [&](MI& I, MX&, int) { I.scrape = .8f; I.speed = 15; });
		for (int k = 0; k < 4; ++k) Go(("hit" + std::to_string(k)).c_str(), [&](MI&, MX& M, int i) { if (i == 90) M.hit({ k == 2 ? 400.f : 20000.f, 0, 5, k }); }); Go("hitsoft", [&](MI&, MX& M, int i) { if (i == 90) M.hit({ 200, 0, 5, 0 }); }); Go("shift", [&](MI&, MX& M, int i) { if (i == 90) M.hit({ 0, 0, 6, 4 }); });
		auto Click = [&](MI& I, MX& M, int i) { (void)I; if (i == 90) M.hit({ 20000, 0, 5, 1 }); }; Go("open", [&](MI& I, MX& M, int i) { Click(I, M, i); }); Go("tunnel", [&](MI& I, MX& M, int i) { Click(I, M, i); I.enclosed = 1; I.wall = 6; });
		Go("npc", [&](MI& I, MX&, int i) { const float t = i / 60.f - 3, x = t * 22; sas::NpcIn n; n.id = 5; n.rpm = 2400; n.load = .6f; n.speed = 22; n.dist = std::sqrt(x * x + 16); n.pan = x / n.dist; n.dop = 343 / (343 + 22 * x / n.dist); I.npc[0] = n; }); Go("train", [&](MI& I, MX&, int) { I.train = 1; I.trainV = 15; }); Go("city", [&](MI& I, MX&, int) { I.city = 1; I.river = 1; }); Go("rain", [&](MI& I, MX&, int) { I.rain = 1; }); Go("rainin", [&](MI& I, MX&, int) { I.rain = 1; I.rainRoof = 1; I.inside = .85f; }); Go("siren", [&](MI& I, MX&, int) { I.siren = 1; }); Go("busy", [&](MI& I, MX&, int) { Eng(I); I.rain = 1; I.siren = 1; I.speed = 40; }); return 0;
	}
	else if (mode == "states") { std::ifstream f(v[6]); std::string l; std::getline(f, l); int done = 0; while (std::getline(f, l)) { sas::EngineIn e; int ns = 0; if (sscanf(l.c_str(), "%d,%f,%f,%f,%f,%f,%f,%f,%f", &ns, &e.rpm, &e.throttle, &e.load, &e.cut, &e.shift, &e.boost, &e.speed, &e.ramp) == 9) { if (ns > done) { o.go(ns - done); done = ns; } E.set(e); } } }
	else
	{
		Vehicle c; c.init(s); c.tcs = true; Body b;   /* 只为试听时扫过整个转速段，避免原地烧胎一直顶断油 */ b.p = { 0, 0, s.h }; const double dt = 1. / 120; double t = 0; bool lift = false; double tl = 0; int step = 0; const double T = 15.5;
		while (t < T)
		{
			Input in; in.handbrake = t < 2.2; if (t > 2.4 && !lift) { in.throttle = clamp((t - 2.4) / .12, 0, 1); if ((t > 8.6 && c.rpm() > s.red * .86 && c.shiftT <= 0) || t > 10.4) { lift = true; tl = t; } } if (lift) in.brake = t - tl > 1.9 ? .8 : t - tl > .9 ? .28 : 0; if (lift && c.vx < 1.2) in.brake = 0;
			auto ray = [&](const V3& a, const V3& d, double M) { Ray r; const double k = -d.z; if (k > 1e-6) { r.t = a.z / k; r.hit = r.t >= 0 && r.t <= M; } return r; }; V3 F, Tq; c.step(dt, b, in, ray, F, Tq); b.v += (F * (1 / s.mass) - V3{ 0, 0, G }) * dt;
			const V3 wl{ b.w.dot(b.f), b.w.dot(b.r), b.w.dot(b.u) }, tq{ Tq.dot(b.f), Tq.dot(b.r), Tq.dot(b.u) }; b.w += (b.f * (tq.x / s.I.x) + b.r * (tq.y / s.I.y) + b.u * (tq.z / s.I.z)) * dt; (void)wl; b.p += b.v * dt; b.f = (b.f + b.w.cross(b.f) * dt).unit(); b.r = b.r + b.w.cross(b.r) * dt; b.r = (b.r - b.f * b.f.dot(b.r)).unit(); b.u = b.f.cross(b.r); t += dt;
			if (++step % 2 == 0) { const sas::EngineIn e = sas::mapEngine(c, in.throttle, in.brake, 1 / 60.f); E.set(e); ins.push_back(e); o.go(800); log(t, e, c.gear); }
		}
	}
	// 同一段输入再走一遍完整混音（车后 6 m、无风噪胎噪），这就是试听文件
	if (mode == "run") { sas::Mixer M; M.init(48000); auto e2 = std::make_unique<sas::EngineSynth>(); e2->init(q, 48000, 7); M.setEngine(e2); std::vector<float> w(1600), all; for (auto& e : ins) { sas::MixIn I; I.eng = e; I.city = 0; I.wall = 30; M.set(I); M.render(w.data(), 800); all.insert(all.end(), w.begin(), w.end()); } FILE* f = fopen((pre + ".mix").c_str(), "wb"); fwrite(all.data(), 4, all.size(), f); fclose(f); printf("%s 限幅前峰值 %.2f 最大压低 %.1f dB\n", id.c_str(), M.peak, M.reduce); }
	o.save(pre + ".f32"); std::ofstream(pre + ".csv") << csv; std::ofstream pf(pre + ".pops.csv"); pf << "t,e,egt,rpm\n"; for (size_t i = 0; i + 3 < pops.size(); i += 4) pf << pops[i] << ',' << pops[i + 1] << ',' << pops[i + 2] << ',' << pops[i + 3] << '\n'; return 0;
}
