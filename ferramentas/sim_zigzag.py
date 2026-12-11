"""Simulacao nao linear do modo zig-zag (v4): passo de 1 ms, controle a 250 Hz."""
import numpy as np, itertools, sys

def sim(a, b, wn, z, delay, faixa, antec, Kw=1.5, accMax=20000, vmax=2000, th0=0.5, T=8.0, trim_err=0.0):
    dt = 0.001; th = np.radians(0)*0 + th0; w = 0.0
    ua = 0.0; uad = 0.0            # atuador (aceleracao real da roda) 2a ordem
    W = 0.0; rateF = 0.0
    buf = [0.0] * max(1, int(delay / dt))
    out = []; u_cmd = 0.0; Wreal = 0.0
    for k in range(int(T / dt)):
        if k % 4 == 0:   # controle 250 Hz
            rateF = 0.4 * w + 0.6 * rateF
            err = th - trim_err
            kpz = accMax / faixa
            s = err + antec * rateF - Kw * W / kpz
            acc = -accMax * np.clip(s / faixa, -1, 1)
            Wn = np.clip(W + acc * 0.004, -vmax, vmax)
            u_cmd = (Wn - W) / 0.004
            # zona morta: abaixo de 200 Hz o PFM desliga (sem torque)
            if abs(Wn) < 200: u_cmd = 0.0
            W = Wn
        buf.append(u_cmd); u_del = buf.pop(0)
        uadd = wn * wn * (u_del - ua) - 2 * z * wn * uad
        uad += uadd * dt; ua += uad * dt
        wdot = a * th + b * ua
        w += wdot * dt; th += w * dt
        if abs(th) > 12: return k * dt, None
        if k % 4 == 0: out.append((th, W))
    o = np.array(out[len(out)//2:])
    return T, (np.ptp(o[:, 0]) / 2, np.abs(o[:, 1]).max())

if __name__ == "__main__":
    models = [(100, 0.05, 60, 0.1, 0.012), (140, 0.05, 60, 0.15, 0.02), (140, 0.035, 70, 0.1, 0.02), (100, 0.035, 50, 0.1, 0.03)]
    for faixa, antec in itertools.product([0.3, 0.5, 1.0], [0.03, 0.05, 0.08, 0.12]):
        res = []
        for m in models:
            for te in [0.0, 0.15]:
                t, r = sim(*m, faixa, antec, trim_err=te)
                res.append(f"{'ok' if r else 'caiu %.1fs' % t}" + (f"(±{r[0]:.2f}°,{r[1]:.0f}Hz)" if r else ""))
        print(f"faixa {faixa} antec {antec}: " + " ".join(res))
