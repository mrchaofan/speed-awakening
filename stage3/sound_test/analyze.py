#!/usr/bin/env python3
"""离线声音验收：渲染每车试听与稳态，输出指标表、频谱图、wav。用法 analyze.py [车型...] [--levels 写回电平]"""
import sys, os, subprocess, json, re, concurrent.futures as cf
import numpy as np
from scipy import signal
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')); os.chdir(ROOT)
D = 'SpeedAwakening/Content/Data/'; SR = 48000; BIN = 'out/sound_test'; TMP = 'out/snd/'; WAV = 'out/声音试听/'
CARS = 'e46gtr ae86 e30m3 santana golf2 r34 supra fd3s nsx evo9 p993 r35 f40 p406 v60'.split()
FIRE = dict(e46gtr=4, f40=4, r34=3, supra=3, nsx=3, p993=3, r35=3, p406=3); os.makedirs(TMP, exist_ok=True); os.makedirs(WAV, exist_ok=True)
spec = {}
for l in open(D + 'physics.txt'):
    q = l.split()
    if q and q[0][0] != '#' and q[1] in ('idle', 'red'): spec.setdefault(q[0], {})[q[1]] = float(q[2])

def run(car, tag, *a):
    pre = f'{TMP}{car}_{tag}'; subprocess.run([BIN, D + 'physics.txt', D + 'sound.txt', car, pre, *map(str, a)], check=True, stdout=subprocess.DEVNULL)
    x = np.fromfile(pre + '.f32', np.float32).reshape(-1, 3); st = np.genfromtxt(pre + '.csv', delimiter=',', names=True); return x, st
def chase(x):   # 车后视角混音：排气为主，车头声绕过车身后变小变闷
    f = signal.lfilter(*signal.butter(1, 1800, fs=SR), x[:, 2]) * .55; return np.stack([x[:, 0] + f, x[:, 1] + f], 1)
def db(v): return 20 * np.log10(max(v, 1e-9))
def rms(x): return float(np.sqrt(np.mean(np.square(x))))
def band(x, a, b):
    f, p = signal.welch(x, SR, nperseg=16384); m = (f >= a) & (f < b); return float(np.sqrt(np.sum(p[m]) * (f[1] - f[0])))
def lufs(x):
    p = TMP + f'_l{os.getpid()}_{np.random.randint(1 << 30)}.wav'; wav(p, x); r = subprocess.run(['ffmpeg', '-hide_banner', '-nostats', '-i', p, '-af', 'ebur128=peak=true', '-f', 'null', '-'], capture_output=True, text=True).stderr; os.remove(p)
    return float(re.findall(r'I:\s+(-?[\d.]+) LUFS', r)[-1]), float(re.findall(r'Peak:\s+(-?[\d.]+) dBFS', r)[-1])
def wav(p, x):
    from scipy.io import wavfile; wavfile.write(p, SR, (np.clip(x, -1, 1) * 32767).round().astype(np.int16))

def steady(car, rpm, thr):
    x, st = run(car, f's{int(rpm)}_{thr}', 'steady', rpm, thr, 9); y = chase(x)[SR:, 0].astype(float); rev = rpm / 60; k = FIRE.get(car, 2); cyc = SR / rev * (3 if car == 'fd3s' else 2)
    n = len(y); w = np.hanning(n); X = np.abs(np.fft.rfft(y * w)) / w.sum() * 2; f = np.fft.rfftfreq(n, 1 / SR)
    lo, hi = k * rev * .93, k * rev * 1.07; m = (f > lo) & (f < hi); pk = f[m][np.argmax(np.convolve(X[m], np.ones(5) / 5, 'same'))]
    o = {}
    for h in np.arange(.5, 16.01, .5): m = np.abs(f - h * rev) < max(rev * .12, 1); o[h] = db(np.sqrt(np.sum(X[m] ** 2)))
    top = max(o.values()); o = {a: b - top for a, b in o.items()}; half = [o[h] for h in o if (h / k) % 1]; main = [o[h] for h in o if not (h / k) % 1]
    # 循环自相关：隔 1、2、8、40 个循环的相似度；若是短循环采样，远处仍为 1
    z = y - y.mean(); F = np.fft.rfft(z, 2 * n); ac = np.fft.irfft(np.abs(F) ** 2)[:n]; ac /= ac[0]; R = [float(ac[int(j * cyc) - 60:int(j * cyc) + 60].max()) for j in (1, 2, 8, 25)]
    env = signal.sosfilt(signal.butter(2, 60, fs=SR, output='sos'), np.abs(signal.hilbert(z)))[SR // 2:]; mod = float(env.std() / env.mean())
    P = np.abs(np.fft.rfft(z[:SR * 4] * np.hanning(SR * 4))) ** 2; ff = np.fft.rfftfreq(SR * 4, 1 / SR); cen = float((P * ff)[ff < 12000].sum() / P[ff < 12000].sum())
    # 非阶次窄峰（金属嗡鸣）：谱峰高出邻域中值且不落在半阶次上
    f2, p2 = signal.welch(z, SR, nperseg=65536); L = 10 * np.log10(p2 + 1e-20); med = signal.medfilt(L, 301); off = np.abs((f2 / rev * (3 if car == 'fd3s' else 2) + .5) % 1 - .5); sel = (f2 > 200) & (f2 < 9000) & (off > .3); ring = float((L - med)[sel].max())
    return dict(rpm=rpm, thr=thr, f0=k * rev, fpk=float(pk), err=abs(pk / (k * rev) - 1) * 100, half=max(half), main=[round(v, 1) for v in main[:4]], R=R, mod=mod, cen=cen, crest=db(np.abs(z).max() / z.std()), ring=ring, rms=db(rms(y)), low=db(band(y, 40, 160)), lowr=db(band(y, 40, 160) / rms(y)), small=db(band(y, 180, 12000)), orders={str(a): round(b, 1) for a, b in o.items()})

def one(car):
    s = spec[car]; x, st = run(car, 'run', 'run'); y = np.fromfile(f'{TMP}{car}_run.mix', np.float32).reshape(-1, 2).astype(float); lu, pk = lufs(y); r = dict(car=car, lufs=lu, tp=pk, peak=db(np.abs(y).max()), dc=db(abs(y.mean())), raw=db(np.abs(x).max()))
    r['idle'] = steady(car, s['idle'], 0); r['mid'] = steady(car, round(s['red'] * .5), 1); r['hi'] = steady(car, round(s['red'] * .93), 1); r['over'] = steady(car, round(s['red'] * .6), 0)
    p = np.genfromtxt(f'{TMP}{car}_run.pops.csv', delimiter=',', names=True, ndmin=1); t = p['t'] if p.size else np.zeros(0); r['pops'] = len(t); r['pop_e'] = [float(p['e'].min()), float(p['e'].max())] if len(t) else []; 
    if len(t) > 3: g = np.diff(t); r['pop_cv'] = float(g[g < .6].std() / g[g < .6].mean())
    # 换挡咔哒：换挡开始/结束 ±12 ms 内 5 kHz 以上瞬时能量 对 前后 150 ms 的比值
    h = np.abs(signal.sosfilt(signal.butter(4, 5000, 'high', fs=SR, output='sos'), y[:, 0])); k = np.flatnonzero(np.abs(np.diff(st['shift'])) > 0); c = []
    for i in k:
        a = int(st['t'][i] * SR); 
        if a > SR // 5 and a < len(h) - SR // 5 and not any(abs(t - st['t'][i]) < .05): c.append(h[a - 600:a + 600].max() / (np.percentile([h[j:j + 1200].max() for j in range(a - 9600, a + 8400, 600)], 90) + 1e-9))
    r['click'] = max(c) if c else 0; wav(f'{WAV}{car}.wav', y); plot(car, y[:, 0], st, t, r); return r

def plot(car, y, st, pt, r):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; plt.rcParams['font.sans-serif'] = ['Hiragino Sans GB', 'PingFang HK', 'Arial Unicode MS']; plt.rcParams['axes.unicode_minus'] = False
    fig, ax = plt.subplots(4, 1, figsize=(13, 13), gridspec_kw=dict(height_ratios=[1, 3, 1, 2])); T = np.arange(len(y)) / SR; ax[0].plot(T[::8], y[::8], lw=.3, color='#2a78d6'); ax[0].set_ylim(-1, 1); ax[0].set_title(f'{car}  波形   响度 {r["lufs"]:.1f} LUFS  峰值 {r["peak"]:.1f} dBFS', loc='left')
    f, t, S = signal.spectrogram(y, SR, nperseg=4096, noverlap=3584); m = f < 4000; ax[1].pcolormesh(t, f[m], 10 * np.log10(S[m] + 1e-14), vmin=-95, vmax=-30, cmap='magma', shading='auto', rasterized=True); ax[1].set_ylabel('Hz'); k = FIRE.get(car, 2); ax[1].plot(st['t'], st['rpm'] / 60 * k, color='#7fe0ff', lw=.6, ls='--', label=f'点火基频（{k} 阶）'); ax[1].legend(loc='upper left'); ax[1].set_title('频谱图', loc='left')
    ax[2].plot(st['t'], st['rpm'], color='#2a78d6', label='转速'); ax[2].fill_between(st['t'], 0, st['load'] * 2000, color='#1baf7a', alpha=.4, label='负荷'); ax[2].vlines(pt, 0, 3000, color='#e34948', lw=1, label='回火'); ax[2].legend(loc='upper left', ncol=3); 
    for a in ax[:3]: a.set_xlim(0, len(y) / SR)
    for key, c, n in (('idle', '#2a78d6', '怠速'), ('mid', '#1baf7a', '半转速全负荷'), ('hi', '#eda100', '高转速全负荷')): o = r[key]['orders']; ax[3].plot([float(a) for a in o], list(o.values()), marker='o', ms=3, lw=1.2, color=c, label=n)
    ax[3].set_ylim(-60, 2); ax[3].set_xticks(range(0, 17)); ax[3].grid(alpha=.25); ax[3].legend(); ax[3].set_title('阶次谱（相对最强阶次，dB）', loc='left'); fig.tight_layout(); fig.savefig(f'{WAV}{car}.png', dpi=75); plt.close(fig)

if __name__ == '__main__':
    subprocess.run(['stage3/sound_test/build.sh'], check=True, stderr=subprocess.DEVNULL); A = [a for a in sys.argv[1:] if a[0] != '-'] or CARS
    with cf.ProcessPoolExecutor(6) as ex: R = list(ex.map(one, A))
    if '--levels' in sys.argv:   # 把每车试听的整体响度校到各自目标：安静的车就该安静
        tgt = dict(v60=-23, santana=-20.5, p406=-20.5, golf2=-19, r35=-18, supra=-18, ae86=-18, evo9=-17.5, nsx=-17.5, r34=-17.5, p993=-17.5, e30m3=-17.5, fd3s=-16.5, e46gtr=-16.5, f40=-16.5); L = open(D + 'sound.txt').read()
        for r in R:
            c = r['car']; m = re.search(rf'^{c} level (.+)$', L, re.M); v = (float(m[1]) if m else 0) + tgt[c] - r['lufs']; ln = f'{c} level {v:.2f}'; L = re.sub(rf'^{c} level .+$', ln, L, flags=re.M) if m else re.sub(rf'^({c} tip .+)$', rf'\1\n{ln}', L, flags=re.M)
        open(D + 'sound.txt', 'w').write(L)
    json.dump(R, open('out/声音指标.json', 'w'), ensure_ascii=False, indent=1, default=float)
    print('车      LUFS 峰值 直流 | 怠速:误差% 非点火阶 R1/R25 起伏 峰均 质心 低频占比 小音箱 | 半速:误差 非点火阶 质心 峰均 | 高速:误差 非点火阶 质心 峰均 R1/R25 窄峰 低频dB | 拖转rms-高速 回火n CV 换挡')
    for r in R: i, m, h, o = r['idle'], r['mid'], r['hi'], r['over']; print(f"{r['car']:7}{r['lufs']:6.1f}{r['peak']:6.1f}{r['dc']:6.0f} |{i['err']:5.2f}{i['half']:6.1f} {i['R'][0]:.2f}/{i['R'][3]:.2f} {i['mod']:.2f}{i['crest']:5.1f}{i['cen']:5.0f}{i['lowr']:6.1f}{i['small'] - i['rms']:6.1f} |{m['err']:5.2f}{m['half']:6.1f}{m['cen']:6.0f}{m['crest']:5.1f} |{h['err']:5.2f}{h['half']:6.1f}{h['cen']:6.0f}{h['crest']:5.1f} {h['R'][0]:.2f}/{h['R'][3]:.2f}{h['ring']:5.1f}{h['lowr']:6.1f} |{o['rms'] - h['rms']:6.1f}{r['pops']:4d} {r.get('pop_cv', 0):.2f} {r['click']:.2f}")
