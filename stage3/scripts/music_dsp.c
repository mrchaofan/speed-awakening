// 片头配乐的逐采样 DSP：带反馈、无法用 numpy 向量化的部分。由 make_music.py 编译并经 ctypes 调用。
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define PI 3.14159265358979323846
typedef struct { uint32_t s; } Rng;
static inline double rnd(Rng* r) { r->s ^= r->s << 13; r->s ^= r->s >> 17; r->s ^= r->s << 5; return r->s / 2147483648.0 - 1; }   // −1..1
static inline double blep(double t, double dt) { if (t < dt) { t /= dt; return t + t - t * t - 1; } if (t > 1 - dt) { t = (t - 1) / dt; return t * t + t + t + 1; } return 0; }
// 四极梯形低通（零延迟反馈，输入端 tanh）。返回低通输出；res 0..1，接近 1 自激
typedef struct { double z[4]; } Lad;
static inline double lad(Lad* f, double x, double g, double k)
{
	const double G = g / (1 + g), G2 = G * G; const double S = (f->z[0] * G2 * G + f->z[1] * G2 + f->z[2] * G + f->z[3]) / (1 + g);
	double u = (x * (1 + .5 * k) - k * S) / (1 + k * G2 * G2); u = tanh(u);
	for (int i = 0; i < 4; ++i) { const double v = (u - f->z[i]) * G, y = v + f->z[i]; f->z[i] = y + v; u = y; } return u;
}
/* 一个音符/一条单音线。控制信号 f(Hz)、cut(Hz)、amp、pw 为 48 kHz 数组，内部以 os 倍率运行，输出为 os×n（由调用方线性相位降采样）。
   w: 0 锯齿 1 脉冲 2 次八度方波 3 噪声；uni 个失谐振荡器在左右展开，各自慢漂移 */
void voice(int n, int os, double fs, const double* f, const double* cut, const double* amp, const double* pw, const double* w, int uni, double cents, double spread, double res, double drive, uint32_t seed, float* L, float* R)
{
	Rng r = { seed * 2654435761u + 12345u }; if (!r.s) r.s = 1; for (int i = 0; i < 8; ++i) rnd(&r); const double FS = fs * os; double ph[16], det[16], gl[16], gr[16], dr[16], dt_[16]; if (uni > 16) uni = 16;
	for (int i = 0; i < uni; ++i) { ph[i] = .5 + .5 * rnd(&r); const double p = uni > 1 ? 2. * i / (uni - 1) - 1 : 0; det[i] = p * cents + rnd(&r) * cents * .12; const double pan = (i & 1 ? -1 : 1) * fabs(p) * spread; gl[i] = cos((pan + 1) * PI / 4); gr[i] = sin((pan + 1) * PI / 4); dr[i] = 0; dt_[i] = rnd(&r) * 1.5; }
	double sp = .5 + .5 * rnd(&r); Lad A = { { 0 } }, B = { { 0 } }; const double nrm = drive * 1.2 / sqrt(uni), k = res * 3.9; int m = 0; double mul[16];
	for (int i = 0; i < n; ++i)
	{
		const int j = i + 1 < n ? i + 1 : i; if (!(i & 63)) for (int q = 0; q < uni; ++q) { dr[q] += .004 * (dt_[q] - dr[q]); if (rnd(&r) > .985) dt_[q] = rnd(&r) * 1.8; mul[q] = pow(2, (det[q] + dr[q]) / 1200); }   // 走音 ±2 音分内缓慢游走
		const double c0 = cut[i] < 20 ? 20 : cut[i] > 20000 ? 20000 : cut[i], g = tan(PI * c0 / FS);
		for (int o = 0; o < os; ++o, ++m)
		{
			const double u = (double)o / os, F = f[i] + (f[j] - f[i]) * u, a = amp[i] + (amp[j] - amp[i]) * u; double l = 0, rr = 0;
			for (int q = 0; q < uni; ++q)
			{
				const double d = F * mul[q] / FS; ph[q] += d; if (ph[q] >= 1) ph[q] -= 1; double y = 0, t = ph[q]; if (w[0]) y += w[0] * (2 * t - 1 - blep(t, d));
				if (w[1]) { double t2 = t + 1 - pw[i]; if (t2 >= 1) t2 -= 1; y += w[1] * ((t < pw[i] ? 1. : -1.) + blep(t, d) - blep(t2, d) - (2 * pw[i] - 1)); } l += y * gl[q]; rr += y * gr[q];
			}
			if (w[2]) { const double d = F * .5 / FS; sp += d; if (sp >= 1) sp -= 1; double t2 = sp + .5; if (t2 >= 1) t2 -= 1; const double y = w[2] * ((sp < .5 ? 1. : -1.) + blep(sp, d) - blep(t2, d)) * .7071 * sqrt(uni); l += y; rr += y; }
			if (w[3]) { l += w[3] * rnd(&r); rr += w[3] * rnd(&r); }
			L[m] = (float)(lad(&A, l * nrm, g, k) * a); R[m] = (float)(lad(&B, rr * nrm, g, k) * a);
		}
	}
}
// 单音线包络：note i 在 [on,off) 之间，力度 v；连奏时从当前电平起音，不跳变
void env(int n, int cnt, const int* on, const int* off, const double* v, double fs, double a, double d, double s, double r, double* out)
{
	const double ka = 1 - exp(-1 / (a * fs * .35)), kd = 1 - exp(-1 / (d * fs * .35)), kr = 1 - exp(-1 / (r * fs * .35)); double y = 0; int i = -1, at = 0;
	for (int t = 0; t < n; ++t) { while (i + 1 < cnt && t >= on[i + 1]) { ++i; at = 1; } if (i < 0 || t >= off[i]) y += kr * (0 - y); else if (at) { y += ka * (1.25 * v[i] - y); if (y >= v[i]) at = 0; } else y += kd * (v[i] * s - y); out[t] = y; }
}
/* 拨弦（Karplus-Strong 扩展）：两个略失谐的极化方向，拨点梳状，频率可逐采样变化（按弦滑音）。dec = 基频衰减到 −60 dB 的秒数，br = 亮度 0..1 */
void pluck(int n, double fs, const double* f, double vel, double dec, double br, double pos, double lift, uint32_t seed, float* L, float* R)
{
	Rng r = { seed * 2654435761u + 777u }; if (!r.s) r.s = 1; for (int i = 0; i < 8; ++i) rnd(&r); enum { M = 8192 }; double* b[2]; b[0] = calloc(M, 8); b[1] = calloc(M, 8); double z[2] = { 0, 0 }, lp = 0, l2 = 0; const double P0 = fs / f[0]; const int E = (int)P0, C = (int)(P0 * pos) + 1; double* ex = calloc(E + C + 2, 8);
	for (int i = 0; i < E; ++i) { const double k = .16 + .42 * br * vel; lp += k * (rnd(&r) - lp); l2 += k * (lp - l2); const double e = 1.9 * l2 * (i < 40 ? i / 40. : 1); ex[i] += e; ex[i + C] -= e; }   // 激励：越用力越亮；减去延迟副本 = 拨点陷波
	const double sm = .5 * (1 - br) + .04;
	for (int i = 0; i < n; ++i) for (int q = 0; q < 2; ++q)
	{
		const double F = f[i] * (q ? 1.0006 : .9996), P = fs / F, D = P - sm; const int d = (int)D; const double x = D - d; double* B = b[q];
#define AT(o) B[(i - d - (o)) & (M - 1)]
		const double y = AT(-1 + 0) * (-(x) * (x - 1) * (x - 2) / 6) + AT(0) * ((x + 1) * (x - 1) * (x - 2) / 2) + AT(1) * (-(x + 1) * x * (x - 2) / 2) + AT(2) * ((x + 1) * x * (x - 1) / 6);
		const double g = pow(10, -3 / (F * dec * (q ? .55 : 1))), v = g * ((1 - sm) * y + sm * z[q]); z[q] = y; const double e = i < E + C ? ex[i] : 0; B[i & (M - 1)] = v + e; const double o = B[i & (M - 1)] * (i > n - (int)(lift * fs) ? (double)(n - i) / (lift * fs) : 1);
		if (q) { L[i] += (float)(o * .35); R[i] += (float)(o * .65); } else { L[i] += (float)(o * .65); R[i] += (float)(o * .35); }
	}
	free(b[0]); free(b[1]); free(ex);
}
/* 板式混响（Dattorro 1997 拓扑）。输入按循环送两遍、只取第二遍，尾音自然绕回开头；调制频率取循环内整周期 */
void plate(int n, double fs, const float* inL, const float* inR, double pre, double dec, double damp, double bw, float* oL, float* oR)
{
	const double K = fs / 29761; enum { M = 16384 }; double* d[14]; for (int i = 0; i < 14; ++i) d[i] = calloc(M, 8); int pd = (int)(pre * fs);
#define DL(i, s) d[i][(t - (int)(s)) & (M - 1)]
	const double T = n / fs, w1 = 2 * PI * round(.93 * T) / n, w2 = 2 * PI * round(.71 * T) / n; double lp = 0, da = 0, db = 0; const int ia[4] = { (int)(142 * K), (int)(107 * K), (int)(379 * K), (int)(277 * K) }; const double ig[4] = { .75, .75, .625, .625 }; double fa = 0, fb = 0;
	const double g2 = dec + .15 < .25 ? .25 : dec + .15 > .5 ? .5 : dec + .15; const int D1 = 4453 * K, D2 = 3720 * K, D3 = 4217 * K, D4 = 3163 * K, A2 = 1800 * K, B2 = 2656 * K;
	for (int64_t T0 = 0; T0 < 2LL * n; ++T0)
	{
		const int t = (int)(T0 & 0x3fffffff), i = (int)(T0 % n), j = (i - pd + n) % n; lp += bw * (.5 * (inL[j] + inR[j]) - lp); double x = lp;
		for (int q = 0; q < 4; ++q) { const double z = DL(q, ia[q]), v = x - ig[q] * z; d[q][t & (M - 1)] = v; x = z + ig[q] * v; }
		const double ea = 672 * K + 12 * K * sin(w1 * i), eb = 908 * K + 12 * K * sin(w2 * i); const int na = (int)ea, nb = (int)eb; const double ra = ea - na, rb = eb - nb;
		double z = DL(4, na) * (1 - ra) + DL(4, na + 1) * ra, v = x + dec * fb + .7 * z; d[4][t & (M - 1)] = v; double y = z - .7 * v; d[5][t & (M - 1)] = y; da += (1 - damp) * (DL(5, D1) - da); y = da * dec; z = DL(6, A2); v = y - g2 * z; d[6][t & (M - 1)] = v; y = z + g2 * v; d[7][t & (M - 1)] = y; const double na_ = DL(7, D2);
		z = DL(8, nb) * (1 - rb) + DL(8, nb + 1) * rb; v = x + dec * fa + .7 * z; d[8][t & (M - 1)] = v; y = z - .7 * v; d[9][t & (M - 1)] = y; db += (1 - damp) * (DL(9, D3) - db); y = db * dec; z = DL(10, B2); v = y - g2 * z; d[10][t & (M - 1)] = v; y = z + g2 * v; d[11][t & (M - 1)] = y; fb = DL(11, D4); fa = na_;
		if (T0 >= n) { oL[i] = .6 * (DL(9, 266 * K) + DL(9, 2974 * K) - DL(10, 1913 * K) + DL(11, 1996 * K) - DL(5, 1990 * K) - DL(6, 187 * K) - DL(7, 1066 * K)); oR[i] = .6 * (DL(5, 353 * K) + DL(5, 3627 * K) - DL(6, 1228 * K) + DL(7, 2673 * K) - DL(9, 2111 * K) - DL(10, 335 * K) - DL(11, 121 * K)); }
	}
	for (int i = 0; i < 14; ++i) free(d[i]);
}
// 总线压缩：前馈、软拐点，循环两遍取第二遍
void comp(int n, double fs, float* l, float* r, double thr, double ratio, double at, double rel, double* gr)
{
	const double ka = 1 - exp(-1 / (at * fs)), kr = 1 - exp(-1 / (rel * fs)), kd = 1 - exp(-1 / (.012 * fs)); double p = 0, g = 0;
	for (int64_t T0 = 0; T0 < 2LL * n; ++T0) { const int i = (int)(T0 % n); const double x = .5 * (l[i] * l[i] + r[i] * r[i]); p += kd * (x - p); const double o = 10 * log10(p + 1e-12) - thr, W = 6; const double over = o < -W / 2 ? 0 : o > W / 2 ? o : (o + W / 2) * (o + W / 2) / (2 * W), want = over * (1 - 1 / ratio); g += (want > g ? ka : kr) * (want - g); if (T0 >= n) gr[i] = g; }
	for (int i = 0; i < n; ++i) { const double m = pow(10, -gr[i] / 20); l[i] *= m; r[i] *= m; }
}
