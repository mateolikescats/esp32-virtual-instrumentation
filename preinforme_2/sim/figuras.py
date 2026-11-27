"""Genera las figuras de simulacion y la maqueta de la interfaz del preinforme 2."""
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Ellipse
from raw import read_raw
import pid_sim as ps

OUT = "../figuras/"
C1, C2, C3 = "#2a78d6", "#eb6834", "#1baf7a"      # azul, naranja, aguamarina (orden fijo)
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
plt.rcParams.update({"font.size": 9, "figure.dpi": 200, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .6,
                     "axes.edgecolor": "#9a9993", "axes.linewidth": .6, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.labelcolor": INK, "axes.spines.top": False, "axes.spines.right": False,
                     "lines.linewidth": 1.4, "legend.frameon": False, "xtick.major.size": 2, "ytick.major.size": 2})

# ---------------------------------------------------------------- Etapa de potencia
d = read_raw("etapa_potencia.raw")
t = np.abs(d["time"]); cortes = np.where(np.diff(t) < 0)[0]+1
tr = np.split(t, cortes); ir = np.split(np.abs(d["I(RH)"]), cortes); vc = np.split(d["V(c)"], cortes)
Ds = [10, 30, 50, 70, 100]
fig, ax = plt.subplots(5, 1, figsize=(3.5, 3.6), sharex=True, sharey=True)
for a, k, D in zip(ax, range(5), Ds):
    m = (tr[k] >= 2/15) & (tr[k] <= 5/15)
    a.plot((tr[k][m]-2/15)*1e3, ir[k][m]*1e3, C1, lw=1.1, drawstyle="steps-post")
    a.set_ylim(-30, 560); a.set_yticks([0, 330]); a.text(1.0, 1.0, f"D = {D} %", transform=a.transAxes, ha="right", va="top", fontsize=7.5, color=INK2)
ax[2].set_ylabel(r"$I_R$ (mA)"); ax[-1].set_xlabel("t (ms)"); ax[-1].set_xlim(0, 200)
fig.tight_layout(h_pad=.3); fig.savefig(OUT+"sim_etapa_potencia.png"); plt.close(fig)

# ---------------------------------------------------------------- Tierra del LM35
d = read_raw("filtro_lm35.raw"); t = np.abs(d["time"]); m = (t >= 1/15) & (t <= 4/15)
fig, a = plt.subplots(figsize=(3.5, 2.0))
a.plot((t[m]-1/15)*1e3, d["V(adc1)"][m]*1e3, C2, lw=1.1, label="Tierra común con el calefactor")
a.plot((t[m]-1/15)*1e3, d["V(adc2)"][m]*1e3, C1, label="Retornos separados")
a.set(xlabel="t (ms)", ylabel=r"$V_{ADC}$ (mV)", xlim=(0, 200), ylim=(325, 358))
a.legend(fontsize=7, loc="upper right", borderaxespad=0)
fig.tight_layout(); fig.savefig(OUT+"sim_filtro_lm35.png"); plt.close(fig)

# ---------------------------------------------------------------- Lazos PID
R = ps.run_all()
fig, ax = plt.subplots(2, 2, figsize=(7.2, 3.9), sharex="col", gridspec_kw=dict(height_ratios=[2, 1]))
colors = dict(P=C1, PI=C2, PID=C3)
for nm in ("P", "PI", "PID"):
    o = R["T", nm]; ax[0, 0].plot(o["t"], o["y"], colors[nm], label=nm); ax[1, 0].plot(o["t"], o["u"], colors[nm], lw=1)
    o = R["M", nm]; ax[0, 1].plot(o["t"], o["ym"], colors[nm], label=nm); ax[1, 1].plot(o["t"], o["u"], colors[nm], lw=1)
ax[0, 0].plot(R["T", "P"]["t"], R["T", "P"]["r"], color=INK, ls="--", lw=.9, label="Referencia")
ax[0, 1].plot(R["M", "P"]["t"], R["M", "P"]["r"], color=INK, ls="--", lw=.9, label="Referencia")
ax[0, 0].set(ylabel="T (°C)", title="Temperatura", ylim=(21, 37)); ax[0, 1].set(ylabel="Velocidad (RPM)", title="Motor")
ax[1, 0].set(ylabel="PWM (%)", xlabel="t (s)", xlim=(0, 1800)); ax[1, 1].set(ylabel="PWM (%)", xlabel="t (s)", xlim=(0, 5))
for a in ax[0]: a.title.set_fontsize(9)
h, l = ax[0, 0].get_legend_handles_labels(); fig.legend(h, l, fontsize=8, loc="upper center", ncol=4)
fig.tight_layout(rect=(0, 0, 1, .95)); fig.savefig(OUT+"sim_lazos_pid.png"); plt.close(fig)
for nm in ("PI", "PID"):
    print(nm, "T", ps.metrics(R["T", nm], 0, 900, ps.Tamb, 33.0, 0.5), "M", ps.metrics(R["M", nm], 0, 2.5, 0.0, 400.0, 10.0))
print("P", "T ess", ps.metrics(R["T", "P"], 0, 900, ps.Tamb, 33.0, .5)["ess"], "M ess", ps.metrics(R["M", "P"], 0, 2.5, 0, 400, 10)["ess"])

# ---------------------------------------------------------------- Maqueta de la interfaz
fig = plt.figure(figsize=(7.6, 4.3)); fig.patch.set_facecolor("#f4f4f1")
bg = fig.add_axes([0, 0, 1, 1]); bg.set_xlim(0, 100); bg.set_ylim(0, 100); bg.axis("off")
bg.add_patch(Rectangle((0, 94), 100, 6, color="#4A7729")); bg.text(1.2, 97, "Control PID - Temperatura y velocidad", color="white", fontsize=9, fontweight="bold", va="center")
bg.text(98.8, 97, "ESP32: conectado (/dev/ttyUSB0)   |   Registro: activo", color="white", fontsize=6.5, va="center", ha="right")
def caja(x, y, w, h, tit):
    bg.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=.6", fc="white", ec="#c9c8c2", lw=.6))
    bg.text(x+1, y+h-2.2, tit, fontsize=6.8, fontweight="bold", color="#4D5156", va="center")
def boton(x, y, w, h, txt, c="#e8e7e2", tc=INK):
    bg.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=.5", fc=c, ec="#9a9993", lw=.5)); bg.text(x+w/2, y+h/2, txt, fontsize=6.2, ha="center", va="center", color=tc, fontweight="bold" if c != "#e8e7e2" else "normal")
def campo(x, y, w, lab, val):
    bg.text(x, y+1.6, lab, fontsize=6.2, va="center", color=INK2); bg.add_patch(Rectangle((x+w*0.55, y), w*0.45, 3.2, fc="#fbfbf9", ec="#9a9993", lw=.5)); bg.text(x+w*0.98, y+1.6, val, fontsize=6.2, va="center", ha="right")
caja(1, 72, 22, 20, "Sistema a controlar")
for yy, txt, on in ((84, "Temperatura", True), (78.5, "Motor", False)):
    bg.add_patch(Ellipse((3.6, yy), 1.2, 2.1, fc="#4A7729" if on else "white", ec="#4D5156", lw=.6)); bg.text(5.3, yy, txt, fontsize=6.5, va="center")
bg.text(3, 74.6, "Cada lazo inicia y para por separado", fontsize=5.3, color=INK2, va="center")
caja(1, 41, 22, 29.5, "Temperatura")
campo(2.3, 60, 19.5, "Ref. (30-35 °C)", "33.0"); campo(2.3, 56, 19.5, "Kp (%/°C)", "4.17"); campo(2.3, 52, 19.5, "Ki (%/°C·s)", "0.035"); campo(2.3, 48, 19.5, "Kd (%·s/°C)", "20.8")
boton(2.3, 42.8, 9.2, 3.8, "Iniciar", "#94B43B"); boton(12.6, 42.8, 9.2, 3.8, "Parar")
caja(1, 9.6, 22, 29.8, "Motor")
campo(2.3, 29, 19.5, "Ref. (150-600)", "400"); campo(2.3, 25, 19.5, "Kp (%/RPM)", "0.011"); campo(2.3, 21, 19.5, "Ki (%/RPM·s)", "0.53"); campo(2.3, 17, 19.5, "Kd (%·s/RPM)", "0.0004")
boton(2.3, 11.4, 9.2, 3.8, "Iniciar", "#94B43B"); boton(12.6, 11.4, 9.2, 3.8, "Parar")
boton(1, 1.5, 10.6, 6.5, "EMERGENCIA", "#A61C2F", "white"); boton(12.4, 1.5, 10.6, 6.5, "Guardar CSV")
def mini(pos, x, ys, lab, cols, xl=None, labels=None, yl=None):
    a = fig.add_axes(pos); a.tick_params(labelsize=5, pad=1, length=1.5)
    for y, c, ls, lb in zip(ys, cols, ("-", "--"), labels or (None, None)): a.plot(x, y, c, ls=ls, lw=.9 if ls == "-" else .7, label=lb)
    a.set_title(lab, fontsize=6.2, color=INK, loc="left", pad=2); a.set_xlim(x[0], x[-1])
    if yl: a.set_ylim(*yl)
    if labels: a.legend(fontsize=5, loc="lower right", handlelength=1.6)
    if xl: a.set_xlabel(xl, fontsize=5.5, labelpad=1)
    else: a.set_xticklabels([])
    return a
oT = R["T", "PID"]; oM = R["M", "PI"]
L, W, G = .262, .245, .29
mini([L, .68, W, .22], oT["t"], [oT["y"], oT["r"]], "Temperatura y objetivo (°C)", [C1, INK], labels=("Medida", "Objetivo"))
mini([L, .39, W, .20], oT["t"], [oT["u"]], "PWM de la resistencia (%)", [C1])
mini([L, .10, W, .20], oT["t"], [oT["e"]], "Error de temperatura (°C)", [C1], xl="t (s)", yl=(-1, 11))
X2 = L+G
mini([X2, .68, W, .22], oM["t"], [oM["ym"], oM["r"]], "Velocidad y objetivo (RPM)", [C1, INK], labels=("Medida", "Objetivo"))
mini([X2, .39, W, .20], oM["t"], [oM["u"]], "PWM del motor (%)", [C1])
mini([X2, .10, W, .20], oM["t"], [oM["e"]], "Error de velocidad (RPM)", [C1], xl="t (s)")
# Lista numerica del sistema seleccionado (valores de la simulacion, referencia de 33 C)
k = 880; Dq = oT["u"][k-60:k].mean(); Tq = oT["ym"][k]; Mq = ps.metrics(oT, 0, 900, ps.Tamb, 33.0, .5)
caja(81.5, 1.5, 17.5, 90.5, "Sistema: Temperatura")
filas = [("Medición", None), ("T medida", f"{Tq:.2f} °C"), ("T objetivo", "33.00 °C"), ("Error", f"{33-Tq:+.2f} °C"), ("V del LM35", f"{Tq*10:.1f} mV"),
         ("Actuación", None), ("PWM", f"{Dq:.1f} %"), ("Corriente prom.", f"{Dq/100*330.5:.1f} mA"), ("Potencia en R", f"{Dq/100*2.404:.2f} W"), ("Voltaje en R", f"{Dq/100*7.272:.2f} V"),
         ("Respuesta", None), ("T. de subida", f"{ps.rise(oT, 0, 900, ps.Tamb, 33.0):.0f} s"), ("T. establecim.", f"{Mq['ts']:.0f} s"), ("Sobreimpulso", f"{Mq['Mp']:.1f} %"), ("Error estac.", f"{Mq['ess']:.2f} °C"),
         ("Control", None), ("Kp", "4.17"), ("Ki", "0.035"), ("Kd", "20.8"), ("Período Ts", "1.0 s"), ("Estado", "En control")]
yy = 86.2
for nom, val in filas:
    if val is None:
        yy -= .9; bg.text(82.4, yy, nom, fontsize=5.8, fontweight="bold", color="#4A7729", va="center"); bg.plot([82.4, 98.1], [yy-1.6, yy-1.6], color="#94B43B", lw=.5)
    else:
        bg.text(82.4, yy, nom, fontsize=5.6, color=INK2, va="center"); bg.text(98.1, yy, val, fontsize=5.7, color=INK, ha="right", va="center")
    yy -= 3.75
fig.savefig(OUT+"interfaz_propuesta.png"); plt.close(fig)
