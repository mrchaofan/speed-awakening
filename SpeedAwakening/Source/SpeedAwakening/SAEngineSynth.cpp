#include "SAEngineSynth.h"
#include <sstream>

namespace sas
{
std::map<std::string, EngineSpec> EngineSpec::load(const std::string& text)
{
	std::map<std::string, EngineSpec> M; std::istringstream T(text); std::string L;
	while (std::getline(T, L))
	{
		if (const size_t h = L.find('#'); h != std::string::npos) L.resize(h); std::istringstream Q(L); std::string id, k; if (!(Q >> id >> k)) continue; std::vector<float> v; float x; while (Q >> x) v.push_back(x); if (v.empty()) continue;
		EngineSpec& s = M[id]; s.id = id; auto V = [&](size_t i, float d) { return i < v.size() ? v[i] : d; };
		if (k == "engine") { s.cyl = std::min(std::max(int(v[0]), 1), 12); s.rotary = V(1, 0) > 0; } else if (k == "order") { s.order.clear(); for (float f : v) s.order.push_back(int(f)); } else if (k == "bank") { s.bank.clear(); for (float f : v) s.bank.push_back(int(f)); }
		else if (k == "runner") { s.runLen = v[0]; s.runDiff = V(1, 0); s.runDia = V(2, .038f); } else if (k == "pipe") { s.pipeLen = v[0]; s.pipeDiff = V(1, 0); s.pipeDia = V(2, .055f); s.join = V(3, 1); }
		else if (k == "after") { s.cat = v[0]; s.turbine = V(1, 0); s.mid = V(2, 1.6f); s.tail = V(3, .5f); s.tailDia = V(4, .055f); } else if (k == "chamber") { if (s.nCh < 3) { for (int i = 0; i < 3; ++i) s.ch[s.nCh][i] = V(size_t(i), 1); ++s.nCh; } }
		else if (k == "tone") { s.rasp = v[0]; s.flow = V(1, .3f); s.rad = V(2, 500); s.blow = V(3, 75); } else if (k == "vary") { s.cylVar = v[0]; s.cycVar = V(1, .035f); s.idleVar = V(2, .13f); }
		else if (k == "intake") { s.inGain = v[0]; for (int i = 0; i < 3; ++i) s.inF[i] = V(size_t(1 + i), s.inF[i]); s.inQ = V(4, 3); s.inDirect = V(5, .15f); } else if (k == "cam") { s.camRpm = v[0]; s.camGain = V(1, 0); }
		else if (k == "mech") { s.mech = v[0]; s.whine = V(1, 0); s.fan = V(2, 0); } else if (k == "turbo") { s.turbos = int(v[0]); s.whistle = V(1, 0); s.wLo = V(2, 2500); s.wHi = V(3, 7500); s.bov = V(4, 0); s.wg = V(5, 0); }
		else if (k == "bass") { s.low = v[0]; s.enh = V(1, .3f); } else if (k == "eq") { if (s.nEq < 4) { for (int i = 0; i < 3; ++i) s.eq[s.nEq][i] = V(size_t(i), 1); ++s.nEq; } }
		else if (k == "pop") { s.rich = v[0]; s.popGain = V(1, .3f); s.dfco = V(2, .4f); s.burble = V(3, .2f); s.direct = V(4, .1f); } else if (k == "tip") s.tipY = v[0]; else if (k == "level") s.level = v[0];
	}
	for (auto& p : M) { EngineSpec& s = p.second; if (int(s.order.size()) != s.cyl) { s.order.clear(); for (int i = 0; i < s.cyl; ++i) s.order.push_back(i + 1); } s.bank.resize(size_t(s.cyl), 0); }
	return M;
}

void EngineSynth::init(const EngineSpec& s, float rate, uint32_t seed)
{
	S = s; sr = rate; R.s = seed * 2654435761u | 1u; for (int i = 0; i < 8; ++i) R.n(); revs = S.rotary ? 3.f : 2.f; I = EngineIn(); I.rpm = vRpm = rpmNow = S.idle; dRpm = 0; phase = R.u(); lvl = std::pow(10.f, S.level / 20);
	// 活塞机：每缸 720° 点火一次；转子机：每个转子每圈点火一次，三个工作面共 1080° 一循环
	E.clear(); const int nEv = S.rotary ? S.cyl * 3 : S.cyl; for (int i = 0; i < nEv; ++i) { Ev e; const int c = (S.rotary ? i % S.cyl : S.order[size_t(i)] - 1); e.run = std::min(std::max(c, 0), S.cyl - 1); e.phase = float(i) / float(nEv); e.gain = 1 + S.cylVar * R.b() * 1.6f; e.phase += S.cylVar * .012f * R.b(); if (e.phase < 0) e.phase += 1; E.push_back(e); }
	nBank = 1; for (int b : S.bank) nBank = std::max(nBank, std::min(b, 1) + 1); nChain = nBank == 2 && S.join < .99f ? 2 : 1; auto Ar = [](float d) { return d * d; };
	Rn.clear(); Rn.resize(size_t(S.cyl)); Aj[0] = Aj[1] = 0; for (int i = 0; i < S.cyl; ++i) { Run& r = Rn[size_t(i)]; r.bank = std::min(S.bank[size_t(i)], 1); int at = 0, inB = 0; for (int j = 0; j < S.cyl; ++j) if (std::min(S.bank[size_t(j)], 1) == r.bank) { at += j < i; ++inB; } r.A = Ar(S.runDia); Aj[r.bank] += r.A; const float L = S.runLen * (1 + S.runDiff * (inB > 1 ? 2.f * float((at * 2 + 1) % inB) / float(inB - 1) - 1 : 0)); r.f.init(int(L / 420 * sr) + 80); r.b.init(int(L / 420 * sr) + 80); r.l.set(9000, sr); r.d = L; }
	// 管段：0 集合处→汇合，1 汇合→消音器，之后膨胀腔与连接管交替，最后尾管
	nSeg = 2 + (S.nCh ? S.nCh * 2 : 1); for (int c = 0; c < 2; ++c)
	{
		Sg[c].clear(); Sg[c].resize(size_t(nSeg)); auto Mk = [&](int i, float L, float A, float loss, float fc) { Seg& g = Sg[c][size_t(i)]; g.d = L; g.A = A; g.loss = loss; g.f.init(int(L / 330 * sr) + 120); g.b.init(int(L / 330 * sr) + 120); g.lf.set(fc, sr); g.lb.set(fc, sr); };
		const float Ap = Ar(S.pipeDia), At = Ar(S.tailDia); Mk(0, S.pipeLen * (1 + (c ? S.pipeDiff : 0)), Ap, .985f, 7000); Mk(1, S.mid * (1 + (c ? S.pipeDiff * .4f : 0)), Ap, .97f, 6500);
		for (int i = 0; i < S.nCh; ++i) { const float* h = S.ch[i]; Mk(2 + i * 2, h[1], Ap * h[0], 1 - .30f * h[2], mixf(7000, 900, h[2])); Mk(3 + i * 2, i == S.nCh - 1 ? S.tail : .35f, i == S.nCh - 1 ? At : Ap, .985f, 8000); } if (!S.nCh) Mk(2, S.tail, At, .985f, 8000);
		turb[c].set(mixf(12000, 1500, S.turbine), sr); catL[c].set(mixf(12000, 1700, S.cat), sr); tailR[c].set(.35f * 480 / (S.tailDia * .5f * 2 * Pi) * 2, sr); radH[c].set(S.rad, sr); nzF[c].set(1900, .45f, sr); dcF[c].set(24, .7f, sr); popLp[c].set(3500, sr); pj[c] = 0;
		for (int i = 0; i < S.nEq; ++i) { eqF[i][c] = Svf(); eqF[i][c].set(S.eq[i][0], S.eq[i][2], sr); eqG[i] = std::pow(10.f, S.eq[i][1] / 20) - 1; }
	}
	for (int i = 0; i < 3; ++i) inR[i].set(S.inF[i], S.inQ, sr); low2.set(135, .65f, sr); enhB.set(190, .6f, sr); inLp.set(5200, sr); mechB[0].set(2300, 1.2f, sr); mechB[1].set(4700, 1.6f, sr); bovB.set(2600, .8f, sr); bovL.set(6000, sr); whB.set(4000, 14, sr); fanB.set(900, .8f, sr); wgB.set(420, .7f, sr); wgH.set(120, .7f, sr); wgL.set(3000, sr); dcI.set(45, .7f, sr);
	for (Pop& p : P) p.on = false; egt = 320; fuel = film = over = refr = time = 0; pops = 0; popE = 0; blk = 0; fired = 0;
}

void EngineSynth::set(const EngineIn& in) { I = in; if (!(I.rpm > 0)) I.rpm = 0; I.rpm = std::min(I.rpm, 14000.f); rampN = std::max(int(clampf(in.ramp, .004f, .08f) * sr), 1); dRpm = (I.rpm - vRpm) / float(rampN); }

/** 到达排气门开启时刻：抽取这一循环的燃烧强度 */
void EngineSynth::fire(Ev& e)
{
	const float rn = satf(rpmNow / S.red), idle = satf(1 - vLoad * 3) * satf(1.6f - rpmNow / S.idle * .55f), var = mixf(S.cycVar * 1.7f, S.idleVar, idle); float a = mixf(.24f * idle, 1, std::pow(vLoad, .8f)) * (S.turbos ? 1 + .25f * vBoost * vLoad : 1) * (.80f + .30f * rn); a *= 1 + var * R.g();
	if (idle > .5f && R.u() < .02f) a *= .5f;                                                       // 怠速偶尔燃烧不充分
	const bool skip = vCut > .05f && R.u() < vCut * (telOn ? 1.f : .45f); if (skip) { a *= .05f; }     // 断油：逐缸随机跳过，不成固定节拍
	const float ov = satf(1 - vLoad * 8) * satf((rpmNow - S.idle * 1.35f) / 900); if (ov > 0) { float q = -.34f + .13f * R.g(); if (S.burble > 0 && R.u() < .30f * S.burble * satf(over * 6) * satf(1.8f - over * .55f)) q += S.burble * (.25f + .55f * R.u()); a = mixf(a, q, ov); }   // 拖转时缸内低于大气压，残余油气偶发部分燃烧 → 低沉咕噜
	e.on = true; e.amp = a * e.gain; e.disp = (.20f + .16f * vLoad) * (.35f + .65f * rn) * (1 + .5f * var * R.g()); e.width = (S.blow * .42f + rpmNow * 6 * .0011f) * (1 + (.05f + .05f * idle) * R.g()); e.rise = clampf(.34f - .17f * vLoad - .04f * rn, .12f, .4f); fired += 1;
}

void EngineSynth::pop(float e)
{
	Pop* q = &P[0]; for (Pop& x : P) { if (!x.on) { q = &x; break; } if (x.t > q->t) q = &x; }
	q->on = true; q->t = 0; const float u = R.u(); q->where = u < .45f ? 0 : u < .8f ? 1 : 2; q->bank = nChain == 2 && R.u() < .5f; q->amp = e * .62f; q->rise = mixf(.00022f, .0007f, R.u()) * (S.rotary ? 1.25f : 1); q->dec = mixf(.0011f, .0038f, R.u()) * (S.rotary ? 1.5f : 1) * (1 + .5f * e); q->nDec = mixf(.006f, .028f, R.u()) * (1 + .4f * e); q->nAmp = mixf(.12f, .4f, R.u());
	++pops; popE = e; if (popLog) { popLog->push_back(float(time)); popLog->push_back(e); popLog->push_back(egt); popLog->push_back(rpmNow); }
}

/** 32 个采样更新一次的慢变量：排温、未燃油气、延迟长度、滤波系数 */
void EngineSynth::control(float dt)
{
	const float rn = satf(rpmNow / S.red); time += double(dt);
	// 排温：随负荷与转速升降，升 2 s、降 7 s 量级（排气管热惯性）
	const float Tt = 320 + 620 * std::pow(vLoad, .8f) * std::pow(rn, .55f) + 130 * rn; egt += (Tt - egt) * dt / (Tt > egt ? 1.9f : 7.f);
	// 进气道油膜随负荷积累；收油后被高真空吸出，加上断油生效前的喷油，成为未燃油气
	const bool closed = I.throttle < .06f, dry = closed || I.shift > .5f; over = closed ? over + dt : 0; const float wet = vLoad * (.35f + .65f * rn); if (!dry) film += (wet - film) * dt / .45f;
	float add = 0; if (dry) { const float rel = film * dt / .32f; film -= rel; add += rel * 1.6f; if (over < S.dfco) add += .55f * rn * dt * satf((rn - .3f) * 4); } add += vCut * .7f * dt * satf(I.throttle * 2);
	fuel += add * S.rich * (1 - .72f * S.cat); fuel -= fuel * dt * (.6f + 2.4f * rn); fuel = clampf(fuel, 0, 1.2f);
	refr -= dt; tel -= dt; if (tel < 0) { telOn = !telOn; tel = telOn ? mixf(.02f, .075f, R.u()) : mixf(.012f, .06f, R.u()); }
	// 起燃：排温够、油气够、流速够；每次引燃的间隔、烧掉的份额、强弱都是随机量
	if (dry && refr <= 0 && egt > 560 && rn > .36f && fuel > .035f)
	{
		const float hz = 34 * satf((egt - 560) / 130) * std::pow(satf(fuel / .30f), 1.35f) * satf((rn - .36f) * 5); if (R.u() < hz * dt) { const float use = mixf(.18f, .85f, R.u() * R.u()), e = std::sqrt(satf(fuel * use * 2.2f)) * mixf(.45f, 1.25f, R.u()) * S.popGain; fuel *= 1 - use; pop(e); const float g = R.u(); refr = g < .55f ? mixf(.018f, .05f, R.u()) : mixf(.05f, .26f, R.u() * R.u()); }
	}
	// 声速随排温变化 → 管长对应的延迟缓慢漂移
	const float cr = 20.05f * std::sqrt(egt + 273 + 120), cp = 20.05f * std::sqrt(egt * .72f + 273), ct = 20.05f * std::sqrt(egt * .45f + 273); dRun = sr / cr; dPipe = sr / cp; dTail = sr / ct;
	hunt += huntV * dt; huntV += (-hunt * 30 - huntV * 5 + R.g() * 9) * dt;                                   // 怠速游车：窄带随机，非周期
	const float cw = S.camRpm > 0 ? satf((rpmNow - S.camRpm) / 350 + .5f) : 0; cam += (cw * vLoad - cam) * satf(dt / .05f);
	// 涡轮：转子惯量滞后；收油且有增压时开泄压阀
	if (S.turbos) { const float t = satf(.10f * rn + .9f * vBoost * (.45f + .55f * rn)); spin += (t - spin) * dt / (t > spin ? .28f : .9f); if (lastThr > .4f && (I.throttle < .15f || I.shift > .5f) && vBoost > .35f && bovT > .25f) { bovT = 0; bovA = vBoost; } if (I.throttle > .15f) lastThr = I.throttle; if (I.throttle < .06f || I.shift > .5f) lastThr = 0; bovT += dt; wgOn += (satf((vBoost - .72f) * 5) * vLoad * rn - wgOn) * satf(dt / .09f); }
	wj += (R.b() * .05f - wj) * satf(dt * 25); const float wf = mixf(S.wLo, S.wHi, spin) * (1 + wj); whB.set(clampf(wf, 300, 16000), 16, sr); bovB.set(mixf(3400, 1300, satf(bovT * 3.5f)), .9f, sr);
	if (!(egt > 0 && egt < 2000)) egt = 320;
}

void EngineSynth::render(float* exL, float* exR, float* front, int n)
{
	const float dtS = 1 / sr, kT = 1 - std::exp(-dtS / .018f), kL = 1 - std::exp(-dtS / .014f), kR = 1 - std::exp(-dtS / .009f); const float sj = S.join * .5f, sk = .8f * std::sqrt(satf(1 - (1 - S.join) * (1 - S.join))); const float degS = revs * 360;
	for (int i = 0; i < n; ++i)
	{
		if (--blk < 0) { blk = 31; control(32 * dtS); }
		if (rampN > 0) { vRpm += dRpm; --rampN; } rpmNow += (vRpm - rpmNow) * kR; vThr += (I.throttle - vThr) * kT; vLoad += (satf(I.load) - vLoad) * kL; vBoost += (I.boost - vBoost) * kT; vCut += (I.cut - vCut) * kT; vSpeed += (I.speed - vSpeed) * kT * .3f;
		const float rn = satf(rpmNow / S.red), idl = satf(1 - vThr * 4) * satf(2 - rpmNow / S.idle), rp = rpmNow * (1 + hunt * (.028f * idl + .0022f)); const float dph = rp / (60 * revs) * dtS, p0 = phase; phase += dph; const bool wrap = phase >= 1; if (wrap) phase -= 1; crank = phase;
		// ---- 点火事件与排气脉冲
		for (int k = 0; k < S.cyl; ++k) { src[k] = 0; valve[k] = 0; } float in = 0, dDeg = dph * degS;
		for (Ev& e : E)
		{
			const bool hit = wrap ? (e.phase > p0 || e.phase <= phase) : (e.phase > p0 && e.phase <= phase); if (hit) { fire(e); float o = phase - e.phase; if (o < 0) o += 1; e.deg = o * degS - dDeg; mEnv += .5f + .5f * R.u(); }
			if (e.on)
			{
				e.deg += dDeg; if (e.deg >= 235) { e.on = false; e.iOn = true; e.iDeg = e.deg - 235; e.iAmp = 1 + S.cycVar * R.g(); mEnv += .35f + .4f * R.u(); }
				else { const float x = e.deg / e.width; float q = 0; if (x < 1) { const float y = x < e.rise ? std::sin(Pi * .5f * x / e.rise) : std::cos(Pi * .5f * (x - e.rise) / (1 - e.rise)); q = e.amp * y * y; } const float h = std::sin(Pi * e.deg / 235); q += e.disp * h * h; src[e.run] += q; valve[e.run] = std::max(valve[e.run], h); }
			}
			if (e.iOn) { e.iDeg += dDeg; if (e.iDeg >= 225) e.iOn = false; else { const float h = std::sin(Pi * e.iDeg / 225); in -= e.iAmp * h * h * (1 + .25f * (h - .5f)); } }
		}
		// ---- 歧管与集合处
		float jf[2] = {}; for (int k = 0; k < S.cyl; ++k) { Run& r = Rn[size_t(k)]; const float d = r.d * dRun; const float bk = r.b.get(d), rv = .78f - .36f * valve[k]; r.f.put(r.l(bk * rv + src[k])); fr[k] = r.f.get(d); jf[r.bank] += r.A * fr[k]; }
		float g0[2] = {}, f0[2] = {}; for (int b = 0; b < nBank; ++b) { Seg& s = Sg[b][0]; const float d = s.d * dPipe; g0[b] = s.lb(s.b.get(d)) * s.loss; const float pn = 2 * (jf[b] + s.A * g0[b]) / (Aj[b] + s.A); pj[b] = pn; float o = pn - g0[b]; if (S.turbine > 0) o = turb[b](o) * (1 - .38f * S.turbine); s.f.put(o); f0[b] = s.lf(s.f.get(std::max(d * (1 - S.rasp * .080f * clampf(s.of, -1.2f, 1.6f)), 1.f))) * s.loss; s.of = f0[b]; }   // 压力高处声速快 → 波前变陡，负荷大时自然出现撕裂感
		for (int k = 0; k < S.cyl; ++k) { Run& r = Rn[size_t(k)]; r.b.put((pj[r.bank] - fr[k]) * .93f); }
		// ---- 回火脉冲
		float pi[2] = {}, pd[2] = {}; for (Pop& p : P) if (p.on) { p.t += dtS; const float a = p.amp * ((1 - std::exp(-p.t / p.rise)) * std::exp(-p.t / p.dec) - .28f * std::exp(-p.t / (p.dec * 3.2f)) * satf(p.t / p.dec)) + p.amp * p.nAmp * R.b() * std::exp(-p.t / p.nDec) * satf(p.t / p.rise * .5f); if (p.where < 2) pi[p.bank] += a * (p.where ? 3.4f : 2.8f); pd[p.bank] += a * (p.where == 2 ? 1.f : .45f); if (p.t > p.nDec * 7) p.on = false; }
		// ---- 汇合、催化、消音器、尾管
		float G[2] = {}, F1[2]; for (int c = 0; c < nChain; ++c) { Seg& s = Sg[c][1]; G[c] = s.lb(s.b.get(s.d * dPipe)) * s.loss; }
		if (nBank == 2) { const float D = f0[0] - f0[1]; if (nChain == 1) { F1[0] = (f0[0] + f0[1]) * .5f; Sg[0][0].b.put(G[0] - D * .36f); Sg[1][0].b.put(G[0] + D * .36f); } else { const float Dg = G[0] - G[1]; F1[0] = f0[0] - sj * D + sk * .5f * Dg; F1[1] = f0[1] + sj * D - sk * .5f * Dg; Sg[0][0].b.put(G[0] - sj * Dg - sk * .5f * D); Sg[1][0].b.put(G[1] + sj * Dg + sk * .5f * D); } } else { F1[0] = f0[0]; Sg[0][0].b.put(G[0]); }
		float y[2] = {}, lo = 0; for (int c = 0; c < nChain; ++c)
		{
			std::vector<Seg>& q = Sg[c]; float x = F1[c]; if (S.cat > 0) x = catL[c](x) * (1 - .32f * S.cat); q[1].f.put(x + pi[c]);
			for (int j = 1; j < nSeg - 1; ++j)
			{
				Seg &a = q[size_t(j)], &b = q[size_t(j + 1)]; const float da = a.d * (j == 1 ? dPipe : dTail), db = b.d * dTail, f = a.lf(a.f.get(da)) * a.loss, g = b.lb(b.b.get(db)) * b.loss, r = (a.A - b.A) / (a.A + b.A); nf[j + 1] = f * (1 + r) - g * r; a.b.put(f * r + g * (1 - r)); if (j == 1) lo += f;
			}
			for (int j = 2; j < nSeg; ++j) q[size_t(j)].f.put(nf[j]); Seg& t = q[size_t(nSeg - 1)]; const float f = t.lf(t.f.get(std::max(t.d * dTail - 1, 1.f))) * t.loss, rf = -.93f * tailR[c](f); t.b.put(rf); const float U = f - rf;
			const float nz = nzF[c].bp(R.b()) * std::min(std::pow(std::abs(U) + 1e-9f, 1.3f), 3.f) * S.flow * 3.0f; float o = U - radH[c](U); o = o * 1.6f + nz * (.5f + .7f * rn) + S.direct * popLp[c](pd[c]) * 1.8f; for (int k = 0; k < S.nEq; ++k) o += eqG[k] * eqF[k][c].bp(o); y[c] = o;
		}
		// ---- 低频层：取消音器前的压力，补足胸腔感；再由非线性生成其倍频，小音箱靠倍频听出低音
		const float L0 = low2.lp(lo + R.b() * std::min(std::abs(lo), 2.f) * (.4f + .7f * rn)) * S.low * (1.3f + 1.5f * rn * vLoad), H0 = enhB.bp((L0 * std::abs(L0) + .6f * L0 * L0) / (lowE + .02f)) * S.enh * 1.5f; lowE += (std::abs(L0) - lowE) * dtS * 25; if (nChain == 1) y[1] = y[0]; const float base = (L0 + H0) * (nChain == 2 ? .7f : 1); float wgS = 0;
		if (S.wg > 0 && wgOn > .002f) { const float w = wgH.hp(pj[0] + pj[1]) * .35f + R.b() * std::abs(pj[0] + pj[1]) * .25f; wgS = wgL(w) * wgOn * S.wg; }
		float a = y[0] + base + wgS, b = y[1] + base + wgS; if (nChain == 2) { const float m = (a + b) * .5f; a = mixf(a, m, .45f); b = mixf(b, m, .45f); } const float dr = lvl * (1 + .35f * S.camGain * cam); a = dcF[0].hp(a * dr); b = dcF[1].hp(b * dr); auto Soft = [](float v) { return v / std::sqrt(1 + v * v * .30f); }; exL[i] = Soft(a); exR[i] = Soft(b);
		// ---- 进气：节气门开度决定声能，腔体决定音色
		const float ig = S.inGain * std::pow(vThr * .92f + .05f, 1.2f) * (.25f + .75f * rn) * (1 + S.camGain * cam); float iw = dcI.hp(in); const float air = R.b() * std::abs(in) * .22f * (.3f + .7f * rn); iw += air; float fi = iw * S.inDirect; for (int k = 0; k < 3; ++k) fi += inR[k].bp(iw) * (k == 0 ? .9f : k == 1 ? .8f : .55f); fi = inLp(fi) * ig * 1.3f;
		// ---- 机械：气门落座与链条噪声，幅度随事件起伏
		mEnv *= 1 - dtS / .0035f; const float mn = R.b(); fi += (mechB[0].bp(mn) * .8f + mechB[1].bp(mn) * .5f) * (mEnv + .12f) * S.mech * (.10f + .40f * rn);
		if (S.whine > 0) { gPh += vSpeed * 11.5f * (1 + wj * 1.5f) * dtS; if (gPh >= 1) gPh -= 1; fi += std::sin(2 * Pi * gPh + .5f * std::sin(4 * Pi * gPh)) * S.whine * .022f * satf(vSpeed / 25) * (.3f + .7f * std::abs(vLoad - .15f)); }
		if (S.fan > 0) fi += fanB.bp(R.b()) * S.fan * rn * rn * .5f;
		if (S.turbos) { wPh += mixf(S.wLo, S.wHi, spin) * (1 + wj) * dtS; if (wPh >= 1) wPh -= 1; const float wn = whB.bp(R.b()); fi += (wn * .9f + std::sin(2 * Pi * wPh) * .06f) * S.whistle * .16f * spin * spin * (.25f + .75f * vLoad); if (bovT < .8f && S.bov > 0) { const float e2 = satf(bovT / .012f) * std::exp(-bovT / .13f); fi += bovL(bovB.bp(R.b())) * e2 * bovA * S.bov * .55f; } }
		front[i] = fi * lvl;
	}
}
}
