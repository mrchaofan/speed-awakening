#include "SAAudioMix.h"

namespace sas
{
static inline void panLaw(float p, float& l, float& r) { const float a = (clampf(p, -1, 1) + 1) * Pi * .25f; l = std::cos(a) * 1.4142f; r = std::sin(a) * 1.4142f; }
static inline void ease(float& v, float t, float k) { v += (t - v) * k; }

void Mixer::init(float rate)
{
	sr = rate; limA = 1 - std::exp(-5.f / Lat); R.s = 90210; const float ms = sr * .001f; const float d[4] = { 37.3f, 47.9f, 61.7f, 79.1f }; for (int i = 0; i < 4; ++i) { fdn[i].init(int(d[i] * ms * 1.3f) + 16); revLp[i].set(3200, sr); } for (Line& a : ap) a.init(int(14 * ms)); er.init(int(220 * ms));
	for (int i = 0; i < 4; ++i) { T[i].f = 640 + 55.f * float(i); T[i].n.set(1400, .7f, sr); }
	for (int c = 0; c < 2; ++c) { rollB[c].set(720, .55f, sr); windB[c].set(420, .5f, sr); windL[c].set(2600, sr); cabB[c].set(82, 1.4f, sr); inL[c].set(900, sr); riv[c].set(260, .45f, sr); cit[c].set(170, .6f, sr); rainB[c].set(4200, .45f, sr); trB[c].set(190, .5f, sr); ambL[c].set(1400, sr); rollL[c].set(140, sr); citM[c].set(.12f, sr / 64); }
	roofB.set(950, .7f, sr); sirB.set(1300, .8f, sr); whis.set(2300, 3, sr); scr.set(1900, 1.6f, sr); scr2.set(620, 2.2f, sr); trW.set(700, 6, sr); frontL.set(2200, sr); for (Npc& n : N) { n.body.set(95, 1.2f, sr); n.res.set(310, 1.0f, sr); n.tyre.set(850, .6f, sr); n.lp.set(2000, sr); n.sq.set(820, 6, sr); }
}

void Mixer::set(const MixIn& in)
{
	I = in; if (eng) eng->set(in.eng); auto Id = [&](int id) { for (Npc& n : N) if (n.id == id) return &n; return static_cast<Npc*>(nullptr); };
	for (Npc& n : N) n.gT = 0;
	for (const NpcIn& q : I.npc) if (q.id >= 0)
	{
		Npc* n = Id(q.id); if (!n) { for (Npc& x : N) if (x.g < .002f && x.gT <= 0) { n = &x; break; } if (!n) continue; const uint32_t h = uint32_t(q.id) * 2654435761u; n->id = q.id; n->g = 0; n->sp = q.speed; n->rpm = q.rpm; n->pan = q.pan; n->amp = 1; n->dop = q.dop; n->body.set(78 + float(h % 40), 1.1f, sr); n->res.set(240 + float((h >> 8) % 190), 1.1f, sr); }
		n->gT = 1 / (1 + q.dist * q.dist / 90); n->rpm = q.rpm; n->load = q.load; n->big = q.big; n->slip = q.slip; n->tp = q.pan; n->sp = q.speed; n->dop = q.dop; n->lp.set(clampf(9000 / (1 + q.dist / 18), 500, 9000), sr);
	}
}

void Mixer::crash(const HitIn& h)
{
	Crash* q = &K[0]; for (Crash& x : K) { if (!x.on) { q = &x; break; } if (x.t / x.end > q->t / q->end) q = &x; } *q = Crash(); Crash& c = *q;
	c.on = true; c.e = satf(std::log10(1 + h.energy / 60) / 3.2f); const float far = 1 / (1 + h.dist / 14), kJ = h.energy * .001f; c.a = std::pow(c.e, 1.6f) * far * (h.kind == 3 ? .6f : .85f); c.pan = h.pan; c.rail = h.kind == 3 ? 1.f : 0.f; c.glass = satf((kJ - 12) / 40) * (h.kind == 3 ? .3f : 1.f);
	c.crush = .02f + .10f * c.e; c.dens = 60 + 1500 * c.e * c.e * c.e; c.end = .45f + .75f * c.e;   // 溃缩持续：50 km/h 级碰撞约 0.1 s；咔嗒的密度随能量增加
	c.low.set(mixf(74, 50, c.e) * mixf(.9f, 1.1f, R.u()), .8f, sr); c.mid.set(mixf(1900, 1300, c.e), .6f, sr); c.hi.set(5600, .7f, sr); c.body.set(mixf(260, 420, c.e), sr); c.top.set(clampf(mixf(5200, 13000, c.e) / (1 + h.dist / 60), 1500, 16000), sr);
	for (int i = 0; i < Crash::Nm; ++i)   // 薄板的固有频率按赫兹均匀分布、互不成比例；频率越高衰减越快。已经揉皱、贴着内衬的板几乎不响，护栏钢管响得久
	{
		const float u = (float(i) + R.u()) / Crash::Nm, f = 150 + 4600 * u * std::sqrt(u), dec = (c.rail > 0 && i < 6 ? .09f : .020f) * mixf(.6f, 1.5f, R.u()) / (1 + f / 1500), w = 2 * Pi * f / sr, r = std::exp(-1 / (sr * dec)); c.c1[i] = 2 * r * std::cos(w); c.c2[i] = -r * r; c.g[i] = std::sin(w) / std::sqrt(1 + f / 700);
	}
}
float Mixer::crash(Crash& c)
{
	const float dt = 1 / sr, t = c.t; c.t += dt; if (c.t > c.end) { c.on = false; return 0; }
	const float x = t / c.crush, sq = x < 1 ? std::sin(Pi * std::sqrt(x)) : 0, tail = x < 1 ? 1 : std::exp(-(t - c.crush) / (.02f + .07f * c.e));   // 撞击力：很快升到峰值再落下
	// 屈曲：每处突然折一下就是一声咔嗒，前一声会引出后几声
	c.burst *= 1 - dt / .006f; const float rate = c.dens * (sq + .22f * tail) * (.35f + c.burst) + 14 * c.e * std::exp(-t / .15f); float ex = 0;
	if (R.u() < rate * dt)
	{
		const float am = std::min(std::pow(std::max(R.u(), 1e-5f), -1 / .6f * .5f), x < 1 ? 28.f : 4.f) * .055f * (.07f + .93f * std::max(sq, x < 1 ? .5f : tail * .5f)); ex = am; c.burst = std::min(c.burst + .5f * am + .35f, 2.5f);   // 能量幂律指数取 1.6，振幅是能量的平方根
		const int at = int(R.u() * Crash::Nm); for (int j = 0; j < 5; ++j) { const int i = (at + j * j) % Crash::Nm; c.s1[i] += am * c.g[i] * (R.u() < .5f ? -1.f : 1.f) * mixf(.4f, 1.f, R.u()); }
	}
	c.env = std::max(c.env * (1 - dt / .004f), ex); float pl = 0; for (int i = 0; i < Crash::Nm; ++i) { const float s = c.c1[i] * c.s1[i] + c.c2[i] * c.s2[i]; c.s2[i] = c.s1[i]; c.s1[i] = s; pl += s; }
	const float n = R.b(); const float push = sq * (.8f + .5f * c.body(n) * 4) + (t < .004f ? 1.2f : 0); const float thud = c.low.bp(push - c.push) * 7 + c.body(push * n) * .9f; c.push += (push - c.push) * .02f;
	float y = thud * 1.1f + pl * 1.5f + c.mid.bp(n) * (c.env * 1.6f + .22f * sq * c.e);
	if (c.glass > 0)   // 玻璃：先整块碎裂，再是碎粒落地
	{
		const float g = t - .025f; if (g > 0) { y += c.hi.bp(R.b()) * std::exp(-g / .045f) * (R.u() < .35f ? 1.1f : .25f) * c.glass; if (R.u() < 150 * std::exp(-g / .22f) * dt) { const int i = c.hn++ % Crash::Ns; const float f = mixf(3200, 9000, R.u()), r = std::exp(-1 / (sr * mixf(.004f, .014f, R.u()))), w = 2 * Pi * f / sr; c.k1[i] = 2 * r * std::cos(w); c.k2[i] = -r * r; c.h1[i] = std::sin(w) * mixf(.03f, .16f, R.u() * R.u()) * c.glass; c.h2[i] = 0; } }
		for (int i = 0; i < Crash::Ns; ++i) { const float s = c.k1[i] * c.h1[i] + c.k2[i] * c.h2[i]; c.h2[i] = c.h1[i]; c.h1[i] = s; y += s; }
	}
	const float fade = satf((c.end - t) / .08f); return c.top(std::tanh(y * .8f)) * 1.25f * c.a * fade;
}

/** 换挡、手刹、锥桶等小声响：敲击 + 模态 + 短噪声。撞车与撞护栏走 crash */
void Mixer::hit(const HitIn& h)
{
	if (h.kind == 0 || h.kind == 1 || h.kind == 3) { crash(h); return; }
	Hit* q = &H[0]; for (Hit& x : H) { if (!x.on) { q = &x; break; } if (x.t > q->t) q = &x; }
	const float e = satf(std::log10(1 + h.energy / 60) / 3.2f); q->on = true; q->t = 0; q->pan = h.pan; q->lp.z = 0; const float far = 1 / (1 + h.dist / 14); float f0 = 170, sp = 1.62f, dec = .05f; q->a = e * e * far * .85f; q->thud = 1; q->nz = .6f; q->nd = .035f + .10f * e; q->n = 7; q->lp.set(mixf(2500, 9000, e), sr); q->b.set(1500, .6f, sr);
	switch (h.kind) { case 2: f0 = 330; sp = 1.35f; dec = .018f; q->thud = .35f; q->nz = .35f; break; case 4: f0 = 190; sp = 1.7f; dec = .012f; q->a = .034f * far * mixf(.8f, 1.2f, R.u()); q->thud = .8f; q->nz = .25f; q->nd = .010f; break; case 5: f0 = 900; sp = 1.33f; dec = .006f; q->a = .05f * far; q->thud = .1f; q->nz = .5f; q->nd = .006f; break; case 6: f0 = 420; sp = 1.5f; dec = .010f; q->a = .05f * far; q->thud = .5f; q->nz = .4f; q->nd = .008f; break; default: break; }
	float f = f0 * mixf(.85f, 1.15f, R.u()); for (int i = 0; i < 7; ++i) { const float w = 2 * Pi * std::min(f, sr * .4f) / sr, r = std::exp(-1 / (sr * dec * mixf(.6f, 1.4f, R.u()) * (1.f / (1 + float(i) * .35f)))); q->c1[i] = 2 * r * std::cos(w); q->c2[i] = -r * r; q->s1[i] = 0; q->s2[i] = 0; q->g[i] = std::sin(w) * mixf(.4f, 1, R.u()) / (1 + float(i) * .4f); f *= sp * mixf(.88f, 1.14f, R.u()); }
}

void Mixer::render(float* out, int frames) { while (frames > 0) { const int n = std::min(frames, 64); block(out, n); out += n * 2; frames -= n; } }

void Mixer::block(float* out, int n)
{
	const float dt = float(n) / sr, k1 = 1 - std::exp(-dt / .03f), k2 = 1 - std::exp(-dt / .12f);
	// 换车：20 ms 淡出旧声后换入
	if (next) { swap = std::max(swap - dt / .02f, 0.f); if (swap <= 0 && !old) { old = std::move(eng); eng = std::move(next); if (eng) eng->set(I.eng); } } else swap = std::min(swap + dt / .06f, 1.f);
	const float g0 = gM, e0 = gE, s0 = gS, c0 = gCar, a0 = gAmb, p0 = sPan, d0 = sDist; ease(gM, I.vMaster, k1); ease(gE, I.vEngine * swap, 1 - std::exp(-dt / .006f)); ease(gS, I.vSfx, k1); ease(gCar, I.car, 1 - std::exp(-dt / .08f)); ease(gAmb, I.amb, k2);
	ease(sPan, I.pan, k1); ease(sDist, I.dist, k1); ease(sBeh, I.behind, k1); ease(sIn, I.inside, k1); ease(sEnc, I.enclosed, 1 - std::exp(-dt / .25f)); ease(sWall, I.wall, 1 - std::exp(-dt / .25f)); ease(sSpeed, I.speed, k2); ease(sScr, I.scrape, 1 - std::exp(-dt / .04f)); ease(sTr, I.train, k2); ease(sTrP, I.trainPan, k2); ease(sRiv, I.river, 1 - std::exp(-dt / .8f)); ease(sCit, I.city, 1 - std::exp(-dt / .8f));
	ease(sRain, I.rain, 1 - std::exp(-dt / .5f)); ease(sRoof, I.rainRoof, k2); ease(sSir, I.siren, k2); ease(sSirP, I.sirenPan, k2); sirT += dt; if (sirT > 8.4f) sirT -= 8.4f;
	const float sirF = I.sirenDop * (sirT < 4.2f ? mixf(620, 1380, .5f - .5f * std::cos(2 * Pi * sirT / 4.2f)) : mixf(700, 1450, .5f - .5f * std::cos(2 * Pi * sirT / .35f)));   // 一轮长鸣接一轮急促
	gustV += (-gust * 1.4f - gustV * 1.1f) * dt + R.g() * std::sqrt(dt) * .9f; gust += gustV * dt; for (int c = 0; c < 2; ++c) swell[c] = clampf(.5f + citM[c](R.b()) * 6, .15f, 1);
	if (eng) eng->render(eL.data(), eR.data(), eF.data(), n); else { eL.fill(0); eR.fill(0); eF.fill(0); }
	if (tap && eng) for (int i = 0; i < n && tapN + 3 <= tapMax; ++i) { tap[tapN++] = eL[size_t(i)]; tap[tapN++] = eR[size_t(i)]; tap[tapN++] = eF[size_t(i)]; }   // 录音对照用的发动机分轨
	frontL.set(mixf(1700, 7000, satf(.5f - sBeh * .5f)), sr); for (int c = 0; c < 2; ++c) inL[c].set(mixf(16000, 1300, sIn), sr);
	// 每块一次的轮胎参数
	const float v = sSpeed; float roll = satf(v / 45), rough = 0; for (int i = 0; i < 4; ++i)
	{
		Tyre& t = T[i]; const WheelIn& w = I.w[i]; rough = std::max(rough, w.rough); const float sl = w.slip, on = satf((sl - 1.1f) / 3.5f) * satf(w.load * 1.3f) * (1 - w.rough), pw = std::pow(satf(w.power / 28), .55f); t.amp += (on * (.22f + .78f * pw) - t.amp) * k1; t.rub += (satf(sl / 6) * satf(w.load) * (.35f + .65f * w.rough) - t.rub) * k1;
		// 尖叫音高：胎面块粘滑频率，随滑速略降、随载荷略升，并持续游走
		t.j += (R.g() * .055f - t.j) * satf(dt / .035f); const float f = (760 + 46 * float(i % 2) + (i / 2 ? -70.f : 30.f)) * (1.10f - .26f * satf(sl / 16)) * (.92f + .12f * clampf(w.load, 0, 2)) * (1 + t.j); t.f += (f - t.f) * satf(dt / .02f); t.r1.set(t.f * 1.02f, 5, sr); t.r2.set(t.f * 2.03f, 6, sr);
	}
	const float rollG = std::pow(roll, 1.4f), windG = satf(v / 62) * satf(v / 62) * (1 + .30f * clampf(gust, -1.5f, 1.5f)), farG = 1.f / n; for (int c = 0; c < 2; ++c) { rollB[c].set(mixf(430, 980, roll), .55f, sr); windB[c].set(mixf(240, 620, satf(v / 62)), .5f, sr); }
	const float rtLen = mixf(.35f, 1.9f, sEnc), wet = .05f + .50f * sEnc, fb[4] = { std::pow(.001f, .0373f / rtLen), std::pow(.001f, .0479f / rtLen), std::pow(.001f, .0617f / rtLen), std::pow(.001f, .0791f / rtLen) }, ms = sr * .001f; const float erD = clampf(2 * sWall / 343 * sr, 60, 200 * ms), erG = .22f * satf(1.4f - sWall / 26);
	trF += (I.trainV * I.trainDop * 26 - trF) * k2; trW.set(clampf(trF * 2, 80, 4000), 8, sr); float tl, tr; panLaw(sTrP * .8f, tl, tr);
	for (int i = 0; i < n; ++i)
	{
		const float u = float(i) * farG, m = g0 + (gM - g0) * u, ge = (e0 + (gE - e0) * u), gs = (s0 + (gS - s0) * u), gc = c0 + (gCar - c0) * u, ga = a0 + (gAmb - a0) * u; const float dist = d0 + (sDist - d0) * u, near = 1.9f / (1 + dist / 6.67f);   // 6 m 处为 1
		// ---- 玩家发动机
		float pl, pr; { const float a = (clampf((p0 + (sPan - p0) * u) * .8f, -1, 1) + 1) * .5f; pl = 1.15f - .55f * a; pr = .60f + .55f * a; } const float exG = near * (.86f + .14f * sBeh) * (1 - .28f * sIn), frG = near * (.55f + .45f * satf(.5f - sBeh * .5f)) * (1 + .75f * sIn); const size_t z = size_t(i); const float fr = frontL(eF[z]) * frG; float L = eL[z] * exG * pl + fr * pl, Rr = eR[z] * exG * pr + fr * pr;
		if (sIn > .01f) { const float lo = (L + Rr) * .5f; L = mixf(L, inL[0](L) * .95f + cabB[0].bp(lo) * .55f, sIn); Rr = mixf(Rr, inL[1](Rr) * .95f + cabB[1].bp(lo) * .55f, sIn); } else { inL[0](L); inL[1](Rr); }
		L *= ge * gc; Rr *= ge * gc;
		// ---- 轮胎、风、刮擦、碰撞
		float sL = 0, sR = 0; for (int j = 0; j < 4; ++j)
		{
			Tyre& t = T[j]; if (t.amp < 1e-4f && t.rub < 1e-4f) continue; t.ph += t.f / sr * (1 + .02f * R.b()); if (t.ph >= 1) { t.ph -= 1; t.a = mixf(.55f, 1.2f, R.u()); } const float nz = R.b(); const float saw = (1 - 2 * t.ph) * t.a; const float ex = saw * .55f + nz * .9f; const float s = (t.r1.bp(ex) * .85f + t.r2.bp(ex) * .30f) * t.amp * .27f + t.n.bp(nz) * (t.amp * .08f + t.rub * .15f); if (j % 2) { sL += s * .65f; sR += s; } else { sL += s; sR += s * .65f; }
		}
		const float n1 = R.b(), n2 = R.b(); float rL = rollB[0].bp(n1), rR = rollB[1].bp(n2); const float lowR = rollG * (.6f + 1.6f * rough); sL = (sL + rL * rollG * (.20f + .30f * rough) + rollL[0](n1) * lowR) * near; sR = (sR + rR * rollG * (.20f + .30f * rough) + rollL[1](n2) * lowR) * near;
		const float w1 = windL[0](windB[0].lp(n2 * .8f + n1 * .2f)), w2 = windL[1](windB[1].lp(n1 * .8f + n2 * .2f)), wg = windG * (.70f + .45f * sIn); sL += w1 * wg; sR += w2 * wg;
		if (sScr > .002f) { crk += (float(R.u() < .02f) * R.u() - crk) * .02f; const float q = (scr.bp(n1) * .7f + scr2.bp(n2) * .9f) * sScr * (.45f + 5 * crk) * near; sL += q; sR += q * .9f; }
		for (Crash& c : K) if (c.on) { const float y = crash(c), a = c.pan * .4f; sL += y * (1 - a); sR += y * (1 + a); }
		for (Hit& h : H) if (h.on)
		{
			const float ex = h.t < .0012f ? 1 - h.t / .0012f : 0; float y = 0; for (int j = 0; j < h.n; ++j) { const float s = h.c1[j] * h.s1[j] + h.c2[j] * h.s2[j] + ex * h.g[j] * .8f; h.s2[j] = h.s1[j]; h.s1[j] = s; y += s; }
			y = y * .30f + std::sin(2 * Pi * (62 * h.t + 5 * (1 - std::exp(-h.t / .03f)) * .35f)) * std::exp(-h.t / .07f) * h.thud * satf(h.t / .0015f) * .9f + h.b.bp(R.b()) * h.nz * std::exp(-h.t / h.nd) * satf(h.t / .0008f) * 1.6f; y = h.lp(y) * h.a; h.t += 1 / sr; if (h.t > 1.2f) h.on = false; const float a = h.pan * .4f; sL += y * (1 - a); sR += y * (1 + a);
		}
		if (sIn > .01f) { sL *= 1 - .45f * sIn; sR *= 1 - .45f * sIn; } sL *= gs * gc; sR *= gs * gc;
		// ---- 车流：每车一条点火脉冲列（逐次随机强弱）+ 胎噪
		float aL = 0, aR = 0; for (Npc& q : N) if (q.id >= 0 && (q.g > 1e-4f || q.gT > 1e-4f))
		{
			q.g += (q.gT - q.g) / (sr * .12f); q.pan += (q.tp - q.pan) / (sr * .05f); q.ph += q.rpm / 60 * (q.big > .5f ? 3.f : 2.f) * q.dop / sr; if (q.ph >= 1) { q.ph -= 1; q.amp = 1 + .22f * R.g(); q.env = 0; } const float x = q.ph, pu = x < .10f ? x * 10 : x < .45f ? std::cos((x - .10f) * 4.488f) : 0, ex = (pu - .28f) * q.amp; const float wb = R.b(), vv = satf(q.sp / 28);
			float y = (q.body.bp(ex) * 1.1f + q.res.bp(ex) * .5f + ex * .10f) * (.30f + .70f * q.load) * (.75f + .45f * q.big) + q.tyre.bp(wb) * vv * vv * .55f; if (q.slip > .02f) y += q.sq.bp(wb) * q.slip * .8f; y = q.lp(y) * q.g * 1.05f; const float a = clampf(q.pan, -1, 1) * .45f; aL += y * (.55f - a); aR += y * (.55f + a);
		}
		// ---- 环境：江风、远处车流、轻轨（跨座式单轨：胶轮滚动 + 逆变器与齿轮声）
		const float nL = R.b(), nR = R.b(); aL += riv[0].lp(ambL[0](nL)) * sRiv * (.24f + .08f * clampf(gust, -1, 1)) + cit[0].bp(nR) * sCit * swell[0] * .27f; aR += riv[1].lp(ambL[1](nR)) * sRiv * (.24f + .08f * clampf(gust, -1, 1)) + cit[1].bp(nL) * sCit * swell[1] * .27f;
		if (sTr > 1e-4f) { trPh += trF / sr; if (trPh >= 1) trPh -= 1; const float hum = std::sin(2 * Pi * trPh) * .05f + trW.bp(nL + std::sin(4 * Pi * trPh)) * .10f, b1 = trB[0].bp(nL) * .5f + hum, b2 = trB[1].bp(nR) * .5f + hum; aL += b1 * sTr * tl * .65f; aR += b2 * sTr * tr * .65f; }
		if (sRain > .002f) { const float d1 = rainB[0].bp(nL), d2 = rainB[1].bp(nR); if (R.u() < .0011f * sRain) dropA = .4f + R.u(); dropA *= .985f; const float rf = roofB.bp(nR * (.25f + dropA)) * sRoof * .55f; aL += (d1 * .115f * (1 - .7f * sRoof) + rf) * sRain; aR += (d2 * .115f * (1 - .7f * sRoof) + rf) * sRain; }
		if (sSir > 1e-4f) { sirPh += sirF / sr; if (sirPh >= 1) sirPh -= 1; const float sq = std::tanh(2.2f * std::sin(2 * Pi * sirPh)) * .7f + .25f * std::sin(4 * Pi * sirPh), y = sirB.bp(sq) * sSir * .30f; float pl2, pr2; panLaw(sSirP * .8f, pl2, pr2); aL += y * pl2; aR += y * pr2; }
		aL *= gs * ga; aR *= gs * ga;
		// ---- 早期反射与混响：隧道、桥下变大
		const float dry = (L + Rr) * .5f + (sL + sR) * .5f; er.put(dry); const float e1 = er.get(erD) * erG, e2 = er.get(erD * 1.37f) * erG * .8f; float x = dry + (aL + aR) * .25f; for (Line& a : ap) { const float d = a.get((&a == &ap[0] ? 7.1f : 11.3f) * ms), y = d - .6f * x; a.put(x + .6f * y); x = y; }
		float q[4], sum = 0; for (int j = 0; j < 4; ++j) { static const float D[4] = { 37.3f, 47.9f, 61.7f, 79.1f }; q[j] = revLp[j](fdn[j].get(D[j] * ms)) * fb[j]; sum += q[j]; } for (int j = 0; j < 4; ++j) fdn[j].put(x + q[j] - sum * .5f); const float r1 = (q[0] + q[2]) * wet, r2 = (q[1] + q[3]) * wet;
		float a = (L + sL + aL + e1 + r1) * m, b = (Rr + sR + aR + e2 + r2) * m; if (!(std::abs(a) < 50 && std::abs(b) < 50)) a = b = 0;
		// ---- 2 ms 前视限幅，上限 −1.4 dBFS
		const float pk = std::max(std::abs(a), std::abs(b)); peak = std::max(peak, pk); const float want = pk > .85f ? .85f / pk : 1; if (want < hold) { hold = want; holdN = Lat; } else if (holdN > 0) --holdN; else hold += (1 - hold) * (1 / (sr * .09f)); lim += (hold - lim) * (hold < lim ? limA : .02f); 
		const size_t w = size_t(dw) * 2; const float oa = dl[w], ob = dl[w + 1]; dl[w] = a; dl[w + 1] = b; dw = (dw + 1) % Lat; out[i * 2] = clampf(oa * lim, -.89f, .89f); out[i * 2 + 1] = clampf(ob * lim, -.89f, .89f);
	}
	reduce = std::min(reduce, 20 * std::log10(std::max(lim, .01f)));
}
}
