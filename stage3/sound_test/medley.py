#!/usr/bin/env python3
"""15 车连播 + 引擎内录音与离线对照图"""
import os, sys, numpy as np; from scipy import signal; from scipy.io import wavfile
os.chdir(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))); W = 'out/声音试听/'; C = 'e46gtr ae86 e30m3 santana golf2 r34 supra fd3s nsx evo9 p993 r35 f40 p406 v60'.split(); out = []; t = 0; L = []
for c in C: s, x = wavfile.read(W + c + '.wav'); L.append(f'{int(t // 60)}:{t % 60:04.1f}  {c}'); out += [x, np.zeros((s // 2, 2), np.int16)]; t += len(x) / s + .5
wavfile.write(W + '15车连播.wav', 48000, np.concatenate(out)); open(W + '连播顺序.txt', 'w').write('\n'.join(L) + '\n'); print('连播', round(t, 1), 's')
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; plt.rcParams['font.sans-serif'] = ['Hiragino Sans GB', 'Arial Unicode MS']
a = np.fromfile('out/rec1.eng.f32', np.float32).reshape(-1, 3)[:, 0]; b = np.fromfile('out/rec1_off.f32', np.float32).reshape(-1, 3)[:, 0]; m = wavfile.read('out/rec1.wav')[1][:, 0] / 32768; h = wavfile.read('out/hits.wav')[1][:, 0] / 32768
f, ax = plt.subplots(4, 1, figsize=(14, 13))
for q, x, n in zip(ax, (a, b, m, h), ('引擎内录音：发动机分轨（e46gtr，测试驾驶员跑路线 1）', '同一段输入离线回放', '引擎内录音：完整混音', '引擎内录音：测试台 evo9（起步、刹停、漂移）完整混音')): F, T, S = signal.spectrogram(x, 48000, nperseg=4096); k = F < 5000; q.pcolormesh(T, F[k], 10 * np.log10(S[k] + 1e-14), vmin=-95, vmax=-30, cmap='magma', rasterized=True); q.set_title(n, loc='left')
f.tight_layout(); f.savefig('out/声音试听/引擎内与离线对照.png', dpi=70)
for n, x in (('rec1', m), ('hits', h)): print(n, '峰值', round(20 * np.log10(np.abs(x).max()), 2), 'dBFS 贴顶样本', int((np.abs(x) >= .8899).sum()), '直流', round(float(x.mean()), 5), '静音段', int((np.abs(x) < 1e-5).sum()))
