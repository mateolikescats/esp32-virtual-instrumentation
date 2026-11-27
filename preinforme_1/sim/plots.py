import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def read_raw(path):
    s = open(path, 'rb').read()
    s = s.decode('utf-16-le') if s[1:2] == b'\x00' else s.decode('utf-8', 'replace')
    lines = s.splitlines(); names = []; i = 0; cplx = False
    while True:
        L = lines[i]
        if L.startswith('Flags:'): cplx = 'complex' in L
        if L.startswith('No. Variables:'): nv = int(L.split(':')[1])
        if L.startswith('No. Points:'): npt = int(L.split(':')[1])
        if L.startswith('Variables:'):
            names = [lines[i+1+k].split('\t')[2] for k in range(nv)]; i += nv
        if L.startswith('Values:'): i += 1; break
        i += 1
    toks = ' '.join(lines[i:]).split()
    data = np.empty((npt, nv), complex if cplx else float); p = 0
    for n in range(npt):
        p += 1
        for k in range(nv):
            t = toks[p].split(','); p += 1
            data[n, k] = complex(float(t[0]), float(t[1])) if cplx else float(t[0])
    return {nm: data[:, k] for k, nm in enumerate(names)}

plt.rcParams.update({"font.size": 10, "figure.dpi": 150, "axes.grid": True, "grid.alpha": .3})
OUT = "../figuras/"

# 1. Linealidad del fototransistor LTR-3208E (S = 2 mA/(mW/cm2), ke = 1 mW/sr/mA, d = 3 cm)
d = read_raw("lin.raw"); IF = d["IF"]*1e3; IC = d["I(R4)"]*1e3; Ee = 1.0*IF/3**2
op = (IF >= 6.2) & (IF <= 14.2)
p = np.polyfit(Ee[op], IC[op], 1); r = IC[op]-np.polyval(p, Ee[op])
print(f"pendiente {p[0]:.3f} mA/(mW/cm2), no linealidad {100*np.abs(r).max()/(IC[op].max()-IC[op].min()):.2f} %FS")
fig, ax = plt.subplots(1, 2, figsize=(8.5, 3.2))
ax[0].plot(Ee, IC, "C0", label="Modelo LTspice")
ax[0].plot([0, 4, 5], [0, 8, 8.8], "k:", lw=1, label="Hoja de datos (Fig. 4)")
ax[0].axvspan(Ee[op].min(), Ee[op].max(), color="C2", alpha=.2, label="Región de operación")
ax[0].axvline(4, color="C3", ls="--", lw=.8); ax[0].text(4.1, 10.6, "límite\nlineal", color="C3", fontsize=8)
ax[0].axhline(4/0.68, color="C1", ls="--", lw=.8); ax[0].text(0.1, 4/0.68+0.3, r"saturación ($V_{CE}<1$ V)", color="C1", fontsize=8)
ax[0].set(xlabel=r"$E_e$ (mW/cm$^2$)", ylabel=r"$I_C$ (mA)", xlim=(0, 6), ylim=(0, 12)); ax[0].legend(fontsize=7, loc="lower right")
dd = np.linspace(1.5, 6, 200)
for i, lab in [(14.2, r"$I_{F,\max}$"), (10.2, r"$I_{F,Q}$"), (6.2, r"$I_{F,\min}$")]:
    ax[1].plot(dd, 2*1.0*i/dd**2, label=lab)
ax[1].axhline(4/0.68, color="C1", ls="--", lw=.8); ax[1].axhline(8, color="C3", ls="--", lw=.8)
ax[1].text(4.6, 6.1, "saturación", color="C1", fontsize=8); ax[1].text(4.6, 8.2, "límite lineal", color="C3", fontsize=8)
ax[1].axvline(3, color="k", lw=.8); ax[1].text(3.05, 9.2, "d = 3 cm", fontsize=8)
ax[1].set(xlabel="d (cm)", ylabel=r"$I_C$ (mA)", ylim=(0, 10)); ax[1].legend(fontsize=8)
fig.tight_layout(); fig.savefig(OUT+"linealidad_ltr3208e.png")

# Transitorio
d = read_raw("fotodetector.raw"); t = np.abs(d["time"])
_, idx = np.unique(t, return_index=True); d = {k: v[idx] for k, v in d.items()}; t = d["time"]
m = (t >= 0.1) & (t <= 0.1 + 2/70)
fig, ax = plt.subplots(2, 1, figsize=(8, 4.5), sharex=True)
ax[0].plot((t[m]-.1)*1e3, d["V(dac)"][m], lw=.7); ax[0].set(ylabel=r"$v_{DAC}$ (V)")
ax[1].plot((t[m]-.1)*1e3, d["Ic(Q1)"][m]*1e3, "C3", lw=.7)
ax[1].axhline(6, ls=":", c="k"); ax[1].axhline(14, ls=":", c="k")
ax[1].set(ylabel=r"$I_F$ (mA)", xlabel="t (ms)")
fig.tight_layout(); fig.savefig(OUT+"sim_emisor.png")

fig, ax = plt.subplots(2, 1, figsize=(8, 4.5), sharex=True)
ax[0].plot((t[m]-.1)*1e3, d["V(pe)"][m], "C4", lw=.7); ax[0].set(ylabel=r"$v_{PE}$ (V)")
ax[1].plot((t[m]-.1)*1e3, d["V(adc)"][m], "C2", lw=.7)
ax[1].axhspan(0.15, 2.45, color="C2", alpha=.08, label="Rango lineal ADC ESP32")
ax[1].set(ylabel=r"$v_{ADC}$ (V)", xlabel="t (ms)", ylim=(0, 3.3)); ax[1].legend(fontsize=8, loc="upper right")
fig.tight_layout(); fig.savefig(OUT+"sim_fotodetector.png")

# Muestreo como el ESP32: fs = 20 kS/s, 12 bits, ventana de 1 s aprox (0.1-0.2 s simulado)
fs = 20e3; ts = np.arange(0.1, 0.2, 1/fs)
vs = np.interp(ts, t, d["V(adc)"]); q = np.round(vs/3.3*4095)*3.3/4095
x = q - q.mean(); N = len(x); w = np.hanning(N)
X = np.abs(np.fft.rfft(x*w))*2/w.sum(); f = np.fft.rfftfreq(N, 1/fs)
fig, ax = plt.subplots(figsize=(8, 3))
ax.plot(f, X*1e3, lw=.8); ax.set(xlim=(0, 2000), xlabel="f (Hz)", ylabel="Amplitud (mV)")
for fk in (930, 1000, 1070):
    k = np.argmin(abs(f-fk)); ax.annotate(f"{fk} Hz", (f[k], X[k]*1e3), textcoords="offset points", xytext=(0, 5), ha="center", fontsize=8)
fig.tight_layout(); fig.savefig(OUT+"fft_adc.png")

# Demodulación (envolvente por transformada de Hilbert + pasabajos) y comparación
def hilbert_env(x):
    Xf = np.fft.fft(x); h = np.zeros(len(x)); h[0] = 1; h[1:len(x)//2] = 2; h[len(x)//2] = 1
    return np.abs(np.fft.ifft(Xf*h))
def lowpass(x, fc, fs):
    Xf = np.fft.rfft(x); ff = np.fft.rfftfreq(len(x), 1/fs); Xf[ff > fc] = 0; return np.fft.irfft(Xf, len(x))
env = lowpass(hilbert_env(x), 200, fs)
msg = np.cos(2*np.pi*70*ts)  # mensaje original
a, b = np.polyfit(msg, env, 1)       # escala para comparar
sl = slice(N//10, -N//10)
err = env[sl] - (a*msg[sl]+b)
rms = np.sqrt(np.mean(err**2))/(a*np.sqrt(.5))*100
fig, ax = plt.subplots(figsize=(8, 3))
ax.plot((ts-.1)*1e3, x, lw=.4, c="0.7", label="Señal AM adquirida")
ax.plot((ts-.1)*1e3, env, "C3", label="Envolvente demodulada")
ax.plot((ts-.1)*1e3, a*msg+b, "k--", lw=.8, label="Mensaje original (escalado)")
ax.set(xlim=(10, 60), xlabel="t (ms)", ylabel="V (V)"); ax.legend(fontsize=8, loc="lower right")
fig.tight_layout(); fig.savefig(OUT+"demodulacion.png")
m_est = (env.max()-env.min())/(env.max()+env.min())
print(f"m estimado={m_est:.3f}  error RMS relativo={rms:.2f} %")
for fk in (930, 1000, 1070): print(fk, round(X[np.argmin(abs(f-fk))]*1e3, 1), "mV")

# AC
d = read_raw("ac.raw"); fa = d["frequency"].real
H = np.abs(d["V(adc)"]); HdB = 20*np.log10(H)
fig, ax = plt.subplots(figsize=(8, 3))
ax.semilogx(fa, HdB); ax.axvspan(930, 1070, color="C1", alpha=.3, label="Banda AM (930–1070 Hz)")
ax.set(xlabel="f (Hz)", ylabel=r"$|V_{ADC}/V_{DAC}|$ (dB)", xlim=(0.1, 1e6), ylim=(-40, 10)); ax.legend(fontsize=8)
fig.tight_layout(); fig.savefig(OUT+"bode_enlace.png")
k = np.argmin(abs(fa-1000)); print("ganancia 1 kHz", H[k], HdB[k])
mx = HdB.max(); band = fa[HdB >= mx-3]; print("BW -3 dB", band.min(), band.max())
