"""Projeto dos ganhos por simulacao do modelo identificado.

Modelo (identificado no teste de 10/12, sessao2):
  theta' = w ;  w' = a*theta + b*Ua
  Ua = G(s) * U,  G = wn^2 / (s^2 + 2 z wn s + wn^2)   (driver do motor: 8 Hz, z ~ 0.1)
  U  = -(Kp*theta + Kd*w - Kw*W),  W' = U   (controle a 250 Hz)
Opcional: filtro F(s) = (s^2 + 2 zn wf s + wf^2)/(s^2 + 2 zd wf s + wf^2) no comando.
Mede o raio espectral da malha fechada (discreta) para varios modelos.
"""
import itertools
import sys

import numpy as np
from scipy.linalg import expm
from scipy.signal import cont2discrete

DT = 0.004


def _eigs(a, b, wn, z, Kp, Kd, Kw, notch=None, delay_steps=1):
    # planta continua: x = [th, w, Ua, Ua']; entrada u_act (comando ja filtrado)
    Ac = np.array([[0, 1, 0, 0],
                   [a, 0, b, 0],
                   [0, 0, 0, 1],
                   [0, 0, -wn * wn, -2 * z * wn]])
    Bc = np.array([[0], [0], [0], [wn * wn]])
    M = np.zeros((5, 5)); M[:4, :4] = Ac; M[:4, 4:] = Bc
    E = expm(M * DT)
    Ad, Bd = E[:4, :4], E[:4, 4:]
    # filtro discreto (estado de 2 ordem) ou passagem direta
    if notch:
        wf, zn, zd = notch
        num = [1, 2 * zn * wf, wf * wf]; den = [1, 2 * zd * wf, wf * wf]
        from scipy.signal import tf2ss
        numd, dend, _ = cont2discrete((np.array(num, float), np.array(den, float)), DT, method="bilinear")
        Af, Bf, Cf, Df = tf2ss(np.asarray(numd).flatten(), np.asarray(dend).flatten())
    else:
        Af = np.zeros((0, 0)); Bf = np.zeros((0, 1)); Cf = np.zeros((1, 0)); Df = np.ones((1, 1))
    nf = Af.shape[0]
    # estados totais: planta(4) + W(1) + filtro(nf) + atraso(delay_steps)
    nd = delay_steps
    n = 4 + 1 + nf + nd
    A = np.zeros((n, n))
    # U = -Kp th - Kd w + Kw W   (linha de ganho sobre o estado)
    K = np.zeros(n); K[0] = -Kp; K[1] = -Kd; K[4] = Kw
    iW = 4; iF = 5; iD = 5 + nf
    # integrador W
    A[iW, :] += DT * K; A[iW, iW] += 1
    # filtro: xf+ = Af xf + Bf U ; y = Cf xf + Df U
    if nf:
        A[iF:iF + nf, iF:iF + nf] = Af
        A[iF:iF + nf, :] += np.outer(Bf.flatten(), K)
    yrow = np.zeros(n)
    if nf:
        yrow[iF:iF + nf] = Cf.flatten()
    yrow += Df[0, 0] * K
    # atraso: d0+ = y ; d1+ = d0 ...
    if nd:
        A[iD, :] = yrow
        for k in range(1, nd):
            A[iD + k, iD + k - 1] = 1
        urow = np.zeros(n); urow[iD + nd - 1] = 1
    else:
        urow = yrow
    # planta
    A[:4, :4] += Ad
    A[:4, :] += np.outer(Bd.flatten(), urow)
    return np.linalg.eigvals(A)


def closed_loop_radius(*args, **kw):
    return max(abs(_eigs(*args, **kw)))


MODELS = list(itertools.product([60, 100, 160], [0.04, 0.055], [44, 50, 57], [0.06, 0.1, 0.15]))


def worst(Kp, Kd, Kw, notch=None, delay=1):
    return max(closed_loop_radius(a, b, wn, z, Kp, Kd, Kw, notch, delay) for a, b, wn, z in MODELS)


def modes(a, b, wn, z, Kp, Kd, Kw, notch=None, delay=1):
    """devolve (sigma_rapido, sigma_lento): maior parte real (1/s) dos modos >1 Hz e <1 Hz"""
    import numpy as _np
    global closed_loop_radius
    ev = _eigs(a, b, wn, z, Kp, Kd, Kw, notch, delay)
    s = _np.log(ev.astype(complex)) / DT
    fast = [x.real for x in s if abs(x.imag) > 2 * _np.pi * 1.0 or abs(x) > 2 * _np.pi * 3]
    slow = [x.real for x in s if not (abs(x.imag) > 2 * _np.pi * 1.0 or abs(x) > 2 * _np.pi * 3)]
    return max(fast), max(slow) if slow else float('nan')


if __name__ == "__main__":
    print("raio espectral < 1 = estavel. Valores por amostra de 4 ms (0,98 ~ decai 5x em 0,3 s)")
    print("atual Kp7000 Kd180 Kw0.6 sem filtro, modelo central:",
          round(closed_loop_radius(100, 0.047, 50, 0.1, 7000, 180, 0.6), 4))
    print("atual, pior caso:", round(worst(7000, 180, 0.6), 4))
    for notch in [None, (50, 0.1, 0.7), (50, 0.1, 1.0)]:
        best = []
        for Kp in [2000, 3000, 4000, 5000, 6000, 7000, 9000]:
            for Kd in [0, 40, 80, 120, 180, 250, 350, 500]:
                r = worst(Kp, Kd, 0.6, notch)
                best.append((r, Kp, Kd))
        best.sort()
        print("filtro", notch, "melhores (pior caso):", [(round(r, 4), kp, kd) for r, kp, kd in best[:6]])
