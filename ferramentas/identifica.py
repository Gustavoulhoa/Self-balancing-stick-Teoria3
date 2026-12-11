"""Identificacao do modelo da haste pelos trechos armados.

Modelo:  giro' = a*(ang - c) - b * Ur(t)
         Ur = U atrasado de d segundos e filtrado por 1a ordem (tau)
         (Ur e a aceleracao REAL da roda, que o motor entrega com atraso)
Ajusta a, b, c por minimos quadrados para cada (d, tau) e mostra os melhores.

python identifica.py testes/sessao.log [--pc0 X --pc1 Y]
"""
import argparse

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--pc0", type=float, default=0)
ap.add_argument("--pc1", type=float, default=1e9)
ap.add_argument("--min", type=float, default=2.0, help="duracao minima do trecho (s)")
a = ap.parse_args()

rows = []
for line in open(a.log, encoding="utf-8", errors="replace"):
    p = line.split("\t", 1)
    if len(p) == 2 and p[1].startswith("T:"):
        try:
            d = dict(kv.split(":") for kv in p[1].strip().split(","))
            rows.append([float(p[0])] + [float(d[k]) for k in ["T", "Ang", "Giro", "U", "Arm", "Vel"]])
        except (ValueError, KeyError):
            pass
R = np.array(rows)
R = R[(R[:, 0] >= a.pc0) & (R[:, 0] <= a.pc1)]
pc, T, ang, giro, U, arm, vel = R.T
T = T / 1000.0

# trechos armados longos (corta 0,3 s do inicio e 0,6 s do fim)
segs = []
i = 0
while i < len(T):
    if arm[i] == 1:
        j = i
        while j + 1 < len(T) and arm[j + 1] == 1 and T[j + 1] - T[j] < 0.05:
            j += 1
        if T[j] - T[i] > a.min:
            i0 = np.searchsorted(T, T[i] + 0.3)
            j0 = np.searchsorted(T, T[j] - 0.6)
            if j0 - i0 > 50:
                segs.append((i0, j0))
        i = j + 1
    else:
        i += 1
print(f"{len(segs)} trechos usados, {sum(j - i for i, j in segs) / 125:.1f} s de dados")

DT = 0.008


def build(d, tau):
    X, Y = [], []
    for i, j in segs:
        t = T[i:j]
        g = giro[i:j]
        u = U[i:j]
        th = ang[i:j]
        # derivada central do giro
        gd = np.gradient(g, t)
        # U atrasado (interpolado) e filtrado
        ud = np.interp(t - d, t, u, left=u[0])
        if tau > 0:
            al = DT / (tau + DT)
            uf = np.empty_like(ud)
            acc = ud[0]
            for k in range(len(ud)):
                acc += al * (ud[k] - acc)
                uf[k] = acc
        else:
            uf = ud
        k0 = int(0.15 / DT)
        X.append(np.column_stack([th[k0:], np.ones(len(th) - k0), -uf[k0:]]))
        Y.append(gd[k0:])
    return np.vstack(X), np.concatenate(Y)


res = []
for d in np.arange(0.0, 0.081, 0.008):
    for tau in [0, 0.01, 0.02, 0.03, 0.05, 0.07, 0.1]:
        X, Y = build(d, tau)
        coef, *_ = np.linalg.lstsq(X, Y, rcond=None)
        r = Y - X @ coef
        r2 = 1 - r.var() / Y.var()
        res.append((r2, d, tau, coef))
res.sort(key=lambda x: -x[0])
print(" R2     atraso  tau    a(1/s2)   b         c(graus)")
for r2, d, tau, (ka, kc, kb) in res[:8]:
    print(f"{r2:.3f}  {d*1000:4.0f}ms  {tau*1000:3.0f}ms  {ka:8.1f}  {kb:.5f}  {-kc/ka if ka else 0:+.2f}")
