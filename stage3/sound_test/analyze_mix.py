#!/usr/bin/env python3
"""混音各层的客观检查。用法 analyze_mix.py [车型]；analyze_mix.py replay 录音前缀 车型：引擎录音与离线回放逐样本对照"""
import sys, os, subprocess, numpy as np
from scipy import signal
os.chdir(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))); D = 'SpeedAwakening/Content/Data/'; SR = 48000; db = lambda v: 20 * np.log10(max(v, 1e-9)); rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
def cen(x): f, p = signal.welch(x, SR, nperseg=8192); return float((f * p).sum() / p.sum())
if len(sys.argv) > 1 and sys.argv[1] == 'replay':
    pre, car = sys.argv[2:4]; subprocess.run(['out/sound_test', D + 'physics.txt', D + 'sound.txt', car, pre + '_off', 'states', pre + '.csv'], check=True); a = np.fromfile(pre + '.eng.f32', np.float32).reshape(-1, 3); b = np.fromfile(pre + '_off.f32', np.float32).reshape(-1, 3); n = min(len(a), len(b)); a, b = a[:n].astype(float), b[:n].astype(float); a = a[:, 0]; b = b[:, 0]; print(f'{car} 对照 {n / SR:.1f} s 最大差 {np.abs(a - b).max():.2e} 差值/信号 {db(rms(a - b) / rms(a)):.0f} dB 相关 {np.corrcoef(a, b)[0, 1]:.6f} 逐位相同样本 {np.mean(a == b) * 100:.2f}%')
    d = [i for i in range(0, n - SR, SR) if rms(a[i:i + SR] - b[i:i + SR]) > .02 * rms(a[i:i + SR])]; print('首个偏离秒', d[0] / SR if d else '无'); sys.exit()
if len(sys.argv) > 1 and sys.argv[1] == 'all':   # 回火因果、车间差别、断油节奏
    C = 'e46gtr ae86 e30m3 santana golf2 r34 supra fd3s nsx evo9 p993 r35 f40 p406 v60'.split(); [subprocess.run(['out/sound_test', D + 'physics.txt', D + 'sound.txt', c, 'x', 'check']) for c in C]; V = []
    for c in C:
        v = []
        for r, t in ((.14, 0), (.5, 1), (.9, 1)):   # 同一转速比例下的 1/6 倍频程谱（先去掉总响度）
            red = {l.split()[0]: float(l.split()[2]) for l in open(D + 'physics.txt') if ' red ' in l}[c]; subprocess.run(['out/sound_test', D + 'physics.txt', D + 'sound.txt', c, 'out/snd/_v', 'steady', str(red * r), str(t), '4'], check=True); x = np.fromfile('out/snd/_v.f32', np.float32).reshape(-1, 3)[SR:].astype(float); f, p = signal.welch(x[:, 0] + .55 * x[:, 2], SR, nperseg=16384); e = 40 * 2 ** (np.arange(0, 43) / 6); b = np.array([10 * np.log10(p[(f >= e[i]) & (f < max(e[i + 1], e[i] + 3))].sum() + 1e-14) for i in range(42)]); v += list(np.maximum(b - b.max(), -45))
        V.append(v)
    V = np.array(V); M = np.sqrt(((V[:, None] - V[None]) ** 2).mean(2)); np.fill_diagonal(M, 99); i, j = np.unravel_index(M.argmin(), M.shape); print('谱差均方根 dB：最近的一对', C[i], C[j], round(M.min(), 1), ' 各车到最近邻', {c: (C[int(M[k].argmin())], round(float(M[k].min()), 1)) for k, c in enumerate(C)}); sys.exit()
if len(sys.argv) > 1 and sys.argv[1] == 'limit':   # 断油：包络自相关，规律的机关枪声会在固定间隔出现高峰
    for c in sys.argv[2:]:
        rows = ['at,rpm,thr,load,cut,shift,boost,speed,ramp'] + [f'{i * 800},{7000 + 30 * np.sin(i * 1.7)},1,1,1,0,1,30,.0167' for i in range(480)]; open('out/snd/_lim.csv', 'w').write('\n'.join(rows)); subprocess.run(['out/sound_test', D + 'physics.txt', D + 'sound.txt', c, 'out/snd/_lim', 'states', 'out/snd/_lim.csv'], check=True); x = np.fromfile('out/snd/_lim.f32', np.float32).reshape(-1, 3)[SR:, 0].astype(float); e = signal.sosfiltfilt(signal.butter(2, 40, fs=SR, output='sos'), np.abs(x))[::48]; e -= e.mean(); a = np.correlate(e, e, 'full')[len(e) - 1:]; a /= a[0]; k = a[25:400]; print(f'{c} 断油 包络起伏 {e.std() / np.abs(x).mean():.2f} 25~400 ms 自相关最高 {k.max():.2f}（{25 + k.argmax()} ms）')
    sys.exit()
car = sys.argv[1] if len(sys.argv) > 1 else 'e46gtr'; subprocess.run(['out/sound_test', D + 'physics.txt', D + 'sound.txt', car, 'out/snd/' + car, 'scene'], check=True); L = lambda n: np.fromfile(f'out/snd/{car}_{n}.mix', np.float32).reshape(-1, 2).astype(float)
for n in 'engine inside squeal grass roll100 roll200 scrape hit0 hitsoft hit1 hit2 hit3 shift train city npc rain rainin siren busy'.split(): x = L(n); m = x.mean(1); print(f'{n:8} rms {db(rms(m)):6.1f}  峰 {db(np.abs(x).max()):6.1f}  质心 {cen(m):5.0f} Hz  直流 {db(abs(m.mean())):5.0f}')
m = L('mute').mean(1); print('车声淡出：之前', round(db(rms(m[:SR // 2])), 1), ' 0.5 s 后', round(db(rms(m[int(SR * 1.6):])), 1), ' 主音量 0 时峰值', np.abs(L('zero')).max())
for n in ('open', 'tunnel'):
    m = L(n).mean(1); i = np.argmax(np.abs(m)); e = np.cumsum(m[i + SR // 20:][::-1] ** 2)[::-1]; e = 10 * np.log10(e / e[0] + 1e-12); t5, t25 = np.argmax(e < -5), np.argmax(e < -25); print(f'{n} 撞击后混响 RT60 ≈ {(t25 - t5) / SR * 3:.2f} s')
x = L('npc').mean(1)[:]; f, t, S = signal.spectrogram(x, SR, nperseg=16384, noverlap=12288); k = (f > 60) & (f < 110); pk = f[k][S[k].argmax(0)]; e = np.array([rms(x[int(a * SR) - 2000:int(a * SR) + 2000]) for a in t]); print('车流驶过 点火基频 来/去 Hz', round(float(np.median(pk[t < 1.2])), 1), round(float(np.median(pk[t > 2.8])), 1), '（理论', round(80 * 343 / 321, 1), round(80 * 343 / 365, 1), '） 最响时刻', round(float(t[e.argmax()]), 2), 's')
s = L('squeal').mean(1); f, p = signal.welch(s, SR, nperseg=8192); q = 10 * np.log10(p); print('尖叫主峰', round(float(f[p.argmax()])), 'Hz，峰宽(-6 dB)', round(float((q > q.max() - 6).sum() * f[1])), 'Hz')
