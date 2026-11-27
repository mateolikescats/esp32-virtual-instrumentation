"""
Análisis de los registros de control_pid.py (Práctica 2), para los pasos 4 y 5 de la
puesta a punto (Sec. 3.3 del preinforme) y para el informe.

  python analizar.py datos/20261103_101500_motor.csv
      Métricas de cada escalón de referencia en modo PID: t_r (10-90 %), t_s (±0.5 °C
      o ±10 RPM), M_p y e_ss, como en la Tabla 8. Guarda la figura junto al CSV.
  python analizar.py datos/20261103_101500_temperatura.csv --identificar
      K, tau y theta de cada escalón de D en lazo abierto (Sec. 2.6) y las ganancias
      SIMC (Ec. 14) con tau_c = 2 theta, o el valor de --tauc. Son un punto de partida
      que se ajusta en el laboratorio, como indica la Sec. 2.6.
Se pueden pasar varios archivos, por ejemplo el de temperatura y el del motor, para
comparar las dos plantas.

Para el ensayo escalón: modo "Lazo abierto", un D fijo hasta el equilibrio, luego
otro D (Aplicar) y esperar el nuevo equilibrio. En el motor los dos D deben quedar
por encima de la zona muerta.
"""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
import numpy as np

from control_pid import CFG_M, CFG_T, metricas

C1, INK, INK2, GRID = "#2a78d6", "#0b0b0b", "#52514e", "#e4e3df"


def cargar(ruta):
    with open(ruta, newline="", encoding="utf-8") as f:
        filas = list(csv.reader(f))
    cab, filas = filas[0], filas[1:]
    d = {k: [fila[i] for fila in filas] for i, k in enumerate(cab)}
    termico = "referencia_C" in cab
    u = "C" if termico else "RPM"
    return dict(
        cfg=CFG_T if termico else CFG_M, termico=termico,
        t=np.array(d["t_s"], float), modo=np.array(d["modo"]), activo=np.array(d["activo"], int) == 1,
        r=np.array(d[f"referencia_{u}"], float), y=np.array(d[f"medida_{u}"], float),
        e=np.array(d[f"error_{u}"], float), D=np.array(d["D_pct"], float),
        K=np.array([d["Kp"], d["Ki"], d["Kd"]], float).T)


def tramos(mascara):
    """Índices (inicio, fin) de los tramos consecutivos donde la máscara es verdadera."""
    m = np.concatenate([[False], mascara, [False]]).astype(int)
    bordes = np.flatnonzero(np.diff(m))
    return list(zip(bordes[::2], bordes[1::2]))


def escalones_pid(d):
    """Cada inicio en modo PID o cambio de referencia abre un escalón."""
    pid = d["activo"] & (d["modo"] == "PID")
    out = []
    for i0, i1 in tramos(pid):
        cortes = [i0] + [i for i in range(i0 + 1, i1) if d["r"][i] != d["r"][i - 1]] + [i1]
        for a, b in zip(cortes[:-1], cortes[1:]):
            y0 = d["y"][a - 1] if a > 0 else d["y"][a]  # medida justo antes del escalón
            m = metricas(d["t"][a:b], d["y"][a:b], d["t"][a], y0, d["r"][a], d["cfg"].banda)
            out.append(dict(t0=d["t"][a], dur=d["t"][b - 1] - d["t"][a], y0=y0, r=d["r"][a],
                            Kp=d["K"][a, 0], Ki=d["K"][a, 1], Kd=d["K"][a, 2], **m))
    return out


def cruce(t, f, nivel):
    """Primer instante en que f llega a 'nivel', interpolando entre muestras."""
    k = int(np.argmax(f >= nivel))
    if k == 0:
        return t[0]
    return t[k - 1] + (nivel - f[k - 1]) / (f[k] - f[k - 1]) * (t[k] - t[k - 1])


def identificar(d, tauc=None):
    """Primer orden con retardo (Ec. 13) para cada cambio de D en lazo abierto, con el
    método de dos puntos: tau = 1.5 (t63 - t28) y theta = t63 - tau. Para un primer orden
    con retardo coincide con la definición de la Sec. 2.6 (theta hasta que y empieza a
    cambiar, tau hasta el 63 %), pero no depende de detectar el inicio entre el ruido.
    Para SIMC se suma T_s/2 a theta: el PWM se mantiene un período entre muestras."""
    abierto = d["activo"] & (d["modo"] == "Lazo abierto")
    t, y, D = d["t"], d["y"], d["D"]
    Ts = d["cfg"].Ts
    out = []
    for i0, i1 in tramos(abierto):
        # El escalón está en la fila i: D[i] es el nuevo ciclo, aplicado desde t[i]
        cambios = [i for i in range(i0, i1) if i > 0 and D[i] != D[i - 1]]
        for k, i in enumerate(cambios):
            ant = i - 1  # inicio del tramo anterior con D constante (puede ser antes de iniciar)
            while ant > 0 and D[ant - 1] == D[i - 1]:
                ant -= 1
            sig = cambios[k + 1] if k + 1 < len(cambios) else i1
            n_a, n_d = max(1, (i - ant) // 5), max(1, (sig - i) // 5)
            ya, yf = y[i - n_a:i + 1].mean(), y[sig - n_d:sig].mean()  # promedios del último 20 %
            dD, dy = D[i] - D[i - 1], yf - ya
            if abs(dy) < 1e-9 or sig - i < 5:
                continue
            f = (y[i:sig] - ya) / dy
            tt = t[i:sig] - t[i]
            if f.max() < 0.63:
                continue
            t28, t63 = cruce(tt, f, 0.28), cruce(tt, f, 0.63)
            tau = max(1.5 * (t63 - t28), 1e-6)
            theta = max(t63 - tau, 0.0)
            th = theta + Ts / 2
            K = dy / dD
            tc = tauc if tauc else 2 * th
            Kp = tau / (K * (tc + th)) if K > 0 else math.nan
            Ti = min(tau, 4 * (tc + th))
            q = max(1, n_d // 4)  # cambio dentro del último 20 %, con promedios contra el ruido
            deriva = abs(y[sig - q:sig].mean() - y[sig - n_d:sig - n_d + q].mean()) / abs(dy)
            out.append(dict(t0=t[i], D0=D[i - 1], D1=D[i], y0=ya, y1=yf, K=K, theta=theta, th=th, tau=tau, tauc=tc,
                            Kp=Kp, Ki=Kp / Ti, Kd=Kp * th / 2, zona_muerta=(not d["termico"]) and ya < 20,
                            sin_equilibrio=deriva > 0.05 and n_d > 3))
    return out


def figura(d, ruta):
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .6,
                         "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
                         "xtick.color": INK2, "ytick.color": INK2})
    u = d["cfg"].unidad
    fig, ax = plt.subplots(3, 1, figsize=(7, 6), sharex=True, gridspec_kw=dict(height_ratios=[2, 1, 1]))
    ax[0].plot(d["t"], d["y"], color=C1, lw=1.2, label="Medida")
    ax[0].plot(d["t"], np.where(d["modo"] == "PID", d["r"], np.nan), color=INK, ls="--", lw=.9, label="Objetivo")
    ax[1].plot(d["t"], d["D"], color=C1, lw=1.1, drawstyle="steps-post")
    ax[2].plot(d["t"], d["e"], color=C1, lw=1.1)
    ax[0].set_ylabel(f"{'T' if d['termico'] else 'Velocidad'} ({u})")
    ax[1].set_ylabel("PWM (%)")
    ax[2].set_ylabel(f"Error ({u})")
    ax[2].set_xlabel("t (s)")
    ax[0].legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(ruta, dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("archivos", nargs="+", help="CSV de control_pid.py")
    ap.add_argument("--identificar", action="store_true", help="modelo y ganancias SIMC de los escalones de D")
    ap.add_argument("--tauc", type=float, help="tau_c de SIMC en s (por defecto 2 theta)")
    args = ap.parse_args()
    for ruta in map(Path, args.archivos):
        d = cargar(ruta)
        u = d["cfg"].unidad
        nd = 2 if d["termico"] else 0
        print(f"\n== {ruta.name} ({d['cfg'].titulo}, {len(d['t'])} muestras)")
        if args.identificar:
            esc = identificar(d, args.tauc)
            if not esc:
                print("No hay escalones de D en lazo abierto que lleguen al 63 %.")
            for e in esc:
                print(f"t = {e['t0']:.1f} s: D {e['D0']:g} -> {e['D1']:g} %, y {e['y0']:.{nd}f} -> {e['y1']:.{nd}f} {u}")
                print(f"   K = {e['K']:.4g} {u}/%, tau = {e['tau']:.4g} s, theta = {e['theta']:.4g} s "
                      f"(+ T_s/2 = {e['th']:.4g} s para la sintonía)")
                print(f"   SIMC con tau_c = {e['tauc']:.4g} s: Kp = {e['Kp']:.4g}, Ki = {e['Ki']:.4g}, "
                      f"Kd = {e['Kd']:.4g}")
                if e["zona_muerta"]:
                    print("   Aviso: el escalón parte de la zona muerta; K y theta quedan mal estimados.")
                if e["sin_equilibrio"]:
                    print("   Aviso: y no llegó al equilibrio antes del siguiente cambio o de detener el lazo;"
                          " K y tau quedan subestimados.")
        else:
            esc = escalones_pid(d)
            if not esc:
                print("No hay tramos en modo PID.")
            for e in esc:
                def f(x, n, unidad=""):
                    return "-" if not math.isfinite(x) else f"{x:.{n}f}{unidad}"
                nt = 0 if d["termico"] else 2
                print(f"t = {e['t0']:.1f} s ({e['dur']:.1f} s): {e['y0']:.{nd}f} -> {e['r']:g} {u} | "
                      f"Kp = {e['Kp']:g}, Ki = {e['Ki']:g}, Kd = {e['Kd']:g} | t_r = {f(e['tr'], nt, ' s')}, "
                      f"t_s = {f(e['ts'], nt, ' s')}, M_p = {f(e['Mp'], 1, ' %')}, e_ss = {f(e['ess'], nd + 1)} {u}")
        png = ruta.with_suffix(".png")
        figura(d, png)
        print(f"Figura: {png}")


if __name__ == "__main__":
    main()
