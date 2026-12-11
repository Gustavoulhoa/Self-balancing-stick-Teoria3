"""Analise dos logs da haste.

python analisa.py testes/sessao.log [--desde SEG] [--png saida.png] [--seg N]
  - lista os trechos armados (duracao, como terminou)
  - gera um grafico do trecho N (padrao: o mais longo) ou de tudo desde SEG
"""
import argparse
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--desde", type=float, default=None, help="tempo do PC (s) a partir do qual analisar")
ap.add_argument("--png", default=None)
ap.add_argument("--seg", type=int, default=None, help="indice do trecho armado a plotar (-1 = ultimo)")
ap.add_argument("--antes", type=float, default=1.0, help="segundos antes do trecho")
ap.add_argument("--depois", type=float, default=0.5, help="segundos depois do trecho")
a = ap.parse_args()

keys = ["T", "Ang", "Ref", "Giro", "Vel", "U", "Aa", "Arm", "St"]
rows, msgs = [], []
for line in open(a.log, encoding="utf-8", errors="replace"):
    if line.startswith("##"):
        rows.append(None)  # marca reinicio de sessao
        continue
    parts = line.rstrip("\n").split("\t", 1)
    if len(parts) != 2:
        continue
    try:
        pc = float(parts[0])
    except ValueError:
        continue
    if a.desde is not None and pc < a.desde:
        continue
    s = parts[1]
    if s.startswith("T:"):
        d = {}
        try:
            for kv in s.split(","):
                k, v = kv.split(":")
                d[k] = float(v)
            rows.append([d[k] for k in keys] + [pc])
        except (ValueError, KeyError):
            pass
    else:
        msgs.append((pc, s))

# usa so a ultima sessao (depois do ultimo reinicio)
if None in rows:
    last = len(rows) - 1 - rows[::-1].index(None)
    rows = rows[last + 1:]
rows = [r for r in rows if r is not None]
if not rows:
    print("sem telemetria")
    raise SystemExit
D = np.array(rows)
T = (D[:, 0] - D[0, 0]) / 1000.0
# corrige volta do millis/reinicio
Ang, Ref, Giro, Vel, U, Aa, Arm, St, PC = (D[:, i] for i in range(1, 10))
print(f"{len(T)} amostras, {T[-1]:.1f} s, taxa {len(T) / max(T[-1], 1e-9):.0f}/s, PC {PC[0]:.1f}..{PC[-1]:.1f}")

# trechos armados
segs = []
i = 0
n = len(T)
while i < n:
    if Arm[i] == 1:
        j = i
        while j + 1 < n and Arm[j + 1] == 1:
            j += 1
        segs.append((i, j))
        i = j + 1
    else:
        i += 1

print(f"{len(segs)} trechos armados:")
for k, (i, j) in enumerate(segs):
    dur = T[j] - T[i]
    e = Ang[i:j + 1] - Ref[i:j + 1]
    stdrop = np.sum(St[i:j + 1] == 0) / max(j - i + 1, 1)
    sat = np.mean(np.abs(U[i:j + 1]) >= 0.99 * np.max(np.abs(U[i:j + 1]) + 1e-9))
    # frequencia dominante do erro
    fdom = 0.0
    if j - i > 64:
        x = e - e.mean()
        sp = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        fr = np.fft.rfftfreq(len(x), d=np.median(np.diff(T[i:j + 1])))
        fdom = fr[1 + np.argmax(sp[1:])]
    print(f"  [{k}] PC {PC[i]:7.1f}s  dur {dur:6.2f}s  |err|max {np.max(np.abs(e)):5.2f}  "
          f"err fim {e[-1]:+6.2f}  vel fim {Vel[j]:+7.0f}  vel max {np.max(np.abs(Vel[i:j+1])):6.0f}  "
          f"St=0 {stdrop*100:4.0f}%  f_osc {fdom:4.1f} Hz  ref {Ref[i]:+.2f}->{Ref[j]:+.2f}")

for pc, s in msgs[-15:]:
    print(f"  msg {pc:7.1f}: {s}")

if a.png:
    if a.seg is not None and segs:
        i, j = segs[a.seg]
    elif segs:
        i, j = max(segs, key=lambda s: s[1] - s[0])
    else:
        i, j = 0, n - 1
    t0 = T[i] - a.antes
    t1 = T[j] + a.depois
    m = (T >= t0) & (T <= t1)
    t = T[m] - T[i]
    fig, ax = plt.subplots(5, 1, figsize=(13, 13), sharex=True)
    ax[0].plot(t, Ang[m], label="Ang (Kalman)")
    ax[0].plot(t, Aa[m], alpha=0.35, lw=0.8, label="Aa (acelerometro)")
    ax[0].plot(t, Ref[m], "--", label="Ref (trim)")
    ax[0].set_ylabel("graus"); ax[0].legend(loc="upper left"); ax[0].grid(alpha=.3)
    ax[1].plot(t, Ang[m] - Ref[m], color="C3", label="erro")
    ax[1].axhline(0, color="k", lw=.5)
    ax[1].set_ylabel("erro (graus)"); ax[1].grid(alpha=.3); ax[1].legend(loc="upper left")
    ax[2].plot(t, Giro[m], color="C2"); ax[2].set_ylabel("giro (graus/s)"); ax[2].grid(alpha=.3)
    ax[3].plot(t, Vel[m], color="C1", label="Vel cmd (Hz)")
    ax3b = ax[3].twinx()
    ax3b.plot(t, U[m], color="C4", lw=.7, alpha=.7, label="U acel (Hz/s)")
    ax[3].set_ylabel("Vel (Hz)"); ax3b.set_ylabel("U (Hz/s)"); ax[3].grid(alpha=.3)
    ax[3].legend(loc="upper left"); ax3b.legend(loc="upper right")
    ax[4].plot(t, St[m], drawstyle="steps-post", label="St (driver rodando)")
    ax[4].plot(t, Arm[m] * 0.5 + 0.02, drawstyle="steps-post", label="Arm/2")
    ax[4].set_ylim(-0.1, 1.2); ax[4].legend(loc="upper left"); ax[4].set_xlabel("s (0 = armou)")
    fig.suptitle(f"{a.log}  trecho {T[j]-T[i]:.2f} s")
    fig.tight_layout()
    fig.savefig(a.png, dpi=80)
    print("png:", a.png)
