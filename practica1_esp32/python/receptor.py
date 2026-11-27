"""
Recepción de la señal AM por GPIO34 (Práctica 1 Foto-detección).

Hace los puntos 4 a 8 de la guía con el procedimiento del preinforme:
  4. Señal recibida v_ADC en el tiempo; comparación con el osciloscopio (--osc)
  5. Espectro: componentes en 930, 1000 y 1070 Hz
  6. Demodulación por envolvente de Hilbert (Sec. 2.2 del preinforme)
  7. Comparación del mensaje demodulado con el mensaje de 70 Hz del DAC
  8. Errores e incertidumbres (tipo A con -r repeticiones, tipo B del ADC),
     características estáticas y dinámicas del enlace

Circuito armado: el receptor se montó hasta el filtro antialias (R_AA, C_AA) y
GPIO34 va directo a C_AA, sin el seguidor U1B. Los valores de referencia de la
tabla son los de ese circuito: nivel DC y ganancia leídos en el osciloscopio
(v_ADC entre 1.26 V y 3.24 V con mu = 0.5, es decir 2.25 V y G = 1.65, frente a
1.32 V y 1.42 del preinforme) y la respuesta en frecuencia del diseño (los
filtros no cambiaron). Con --osc la referencia se toma de lo que se pase ahí.

La señal pasa de 2.45 V, así que la parte de arriba cae donde el ADC comprime
(2.45-3.1 V) y los picos más altos lo saturan (~3.1 V). Las muestras saturadas
se excluyen del ajuste de senos.

De dónde salen los datos:
  -p PUERTO   ESP32 con el firmware src/main.cpp (comando "m")
  --simular   respuesta supuesta del circuito armado, sin hardware:
              tabla del DAC de 8 bits -> compresión leve del fototransistor ->
              acoples (16.75 Hz) y antialias (4.82 kHz) con la ganancia de referencia a 1 kHz ->
              nivel DC de referencia + luz ambiente de 120 Hz + ruido -> ADC en mV enteros
  --archivo   reprocesa capturas guardadas (.csv de este programa)

Uso:
  python receptor.py --simular                      # respuesta esperada, mu = 0.5
  python receptor.py --simular -r 10 --mu 0.8       # 10 repeticiones (incertidumbre tipo A)
  python receptor.py -p /dev/ttyUSB0 -r 5           # medición real (en Windows: -p COM3)
  python receptor.py -p COM3 --osc 3.24 1.26 0.66   # + lo leído en el osciloscopio
  python receptor.py --archivo captura_*.csv
Guarda las capturas (.csv), la tabla de resultados y las figuras con el prefijo --salida.
"""
import argparse
import time

import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

# ---------------- Emisor (igual que src/main.cpp) ----------------
FS, FC, FM = 20000.0, 1000.0, 70.0
V_DC, A_C, V_REF_DAC = 1.65, 0.4, 3.3
N_TABLA = 2000  # 0.1 s: periodo común de f_c y f_m

# ---------------- Receptor ----------------
# Preinforme (Sec. 7): 1.32 V de DC, G = 1.42 calculada y 1.36 simulada en LTspice.
# Circuito armado (sin U1B), osciloscopio con mu = 0.5: v_ADC entre OSC_VMIN y OSC_VMAX.
OSC_VMAX, OSC_VMIN, OSC_MU = 3.24, 1.26, 0.5
F_HP, F_LP = 16.75, 4820.0   # cortes -3 dB del enlace (diseño)
ADC_LINEAL = (0.15, 2.45)    # rango lineal del ADC con atenuación de 12 dB
ADC_SAT = 3.10               # saturación típica; el firmware nuevo manda la real (vsat)
ADC_ERR = 0.060              # error máximo tras la calibración, atenuación de 12 dB (ESP-IDF)
LSB = 0.001                  # el firmware entrega mV enteros

F_SENAL = (FC - FM, FC, FC + FM)
F_LUZ = (120.0, 240.0)       # parpadeo de las lámparas de 60 Hz
F_DIST = (FM, 2 * FM, 2 * FC - 2 * FM, 2 * FC - FM, 2 * FC, 2 * FC + FM, 2 * FC + 2 * FM)  # 2.º orden

# (clave, descripción, unidad, escala, decimales) agrupadas por punto de la guía
GRUPOS = [
    ("Punto 4: señal recibida", [
        ("dc", "Nivel DC", "V", 1, 3),
        ("vmax", "Máximo de v_ADC", "V", 1, 3),
        ("vmin", "Mínimo de v_ADC", "V", 1, 3),
        ("sat", "Muestras saturadas", "%", 1, 2),
    ]),
    ("Punto 5: espectro", [
        ("a930", "Componente en 930 Hz", "mV", 1e3, 1),
        ("a1000", "Componente en 1000 Hz", "mV", 1e3, 1),
        ("a1070", "Componente en 1070 Hz", "mV", 1e3, 1),
        ("r_bl", "Banda lateral / portadora", "", 1, 3),
        ("mu_fft", "mu desde el espectro", "", 1, 3),
    ]),
    ("Puntos 6 y 7: demodulación", [
        ("mu_env", "mu por máx./mín. de la envolvente", "", 1, 3),
        ("mu_dem", "mu del mensaje demodulado", "", 1, 3),
        ("err_rms", "Error RMS demodulado vs. original", "% mu", 1, 2),
        ("rho", "Correlación demodulado vs. original", "", 1, 4),
    ]),
    ("Punto 8: características estáticas", [
        ("G", "Ganancia V_ADC/V_DAC a 1 kHz", "", 1, 3),
        ("ruido", "Ruido RMS en el ADC", "mV", 1e3, 2),
        ("snr", "Relación señal/ruido", "dB", 1, 1),
        ("dist", "Distorsión de 2.º orden", "%", 1, 2),
        ("luz", "Interferencia de 120 Hz", "mV", 1e3, 2),
    ]),
    ("Punto 8: características dinámicas", [
        ("G930", "Ganancia a 930 Hz", "", 1, 3),
        ("G1070", "Ganancia a 1070 Hz", "", 1, 3),
        ("retardo", "Retardo del mensaje en el enlace", "us", 1e6, 1),
    ]),
]


# ---------------- Fuentes de datos ----------------
def capturar_serial(args):
    import serial

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.puerto, args.baud, 2
    ser.dtr = ser.rts = False  # evita reiniciar el ESP32 al abrir el puerto
    ser.open()
    caps = []
    try:
        time.sleep(2.0)  # por si de todos modos se reinició
        for cmd in ([args.modo] if args.modo else []) + ([f"u{args.mu}"] if args.mu is not None else []):
            ser.write(f"{cmd}\n".encode())
            time.sleep(0.2)
        for k in range(args.r):
            ser.reset_input_buffer()
            ser.write(f"m{args.n}\n".encode())
            # Encabezado "#INICIO n=... fs=... idx0=... paso=... mu=... modo=... atrasos=... tlect=... vsat=..."
            while True:
                linea = ser.readline().decode(errors="ignore").strip()
                if not linea:
                    raise TimeoutError("El ESP32 no respondió. ¿Puerto correcto? ¿Firmware 'practica' cargado?")
                if linea.startswith("#INICIO"):
                    break
            cab = dict(campo.split("=") for campo in linea.split()[1:])
            datos = []
            while True:
                linea = ser.readline().decode(errors="ignore").strip()
                if linea == "#FIN" or not linea:
                    break
                datos.append(int(linea))
            if len(datos) != int(cab["n"]):
                print(f"Aviso: llegaron {len(datos)} de {cab['n']} muestras")
            if "paso" not in cab:
                raise RuntimeError("Firmware anterior (muestreaba a ~7 kS/s): vuelva a cargar src/main.cpp")
            cab["vsat"] = int(cab["vsat"]) / 1000.0
            caps.append(de_cabecera(cab, np.array(datos) / 1000.0))
            print(f"Captura {k + 1}/{args.r} recibida ({float(cab['fs']):.0f} S/s, "
                  f"lectura del ADC de {float(cab['tlect']):.1f} us)")
    finally:
        ser.close()
    return caps


def de_cabecera(cab, v):
    """Captura a partir de los campos del encabezado (los opcionales faltan en capturas viejas)."""
    return dict(v=v, fs=float(cab["fs"]), idx0=int(cab["idx0"]), mu=float(cab["mu"]), modo=cab["modo"],
                atrasos=int(cab["atrasos"]), paso=int(cab.get("paso", 1)),
                vsat=float(cab.get("vsat", ADC_SAT)), tlect=float(cab.get("tlect", "nan")))


def tabla_dac(modo, mu):
    """Una vuelta de la tabla del DAC1, cuantizada a 8 bits como en aCodigo()."""
    t = np.arange(N_TABLA) / FS
    if modo == "p":
        v = V_DC + A_C * np.sin(2 * np.pi * FC * t)
    elif modo == "c":
        v = np.full_like(t, V_DC)
    else:
        v = V_DC + A_C * (1 + mu * np.cos(2 * np.pi * FM * t)) * np.sin(2 * np.pi * FC * t)
    return np.clip(np.round(v / V_REF_DAC * 255), 0, 255) * V_REF_DAC / 255


def H_enlace(f, g):
    """Pasaaltos (acoples) y pasabajos (antialias) de primer orden, con |H(f_c)| = g."""
    h = lambda f: (1j * f / F_HP) / (1 + 1j * f / F_HP) / (1 + 1j * f / F_LP)
    return h(np.asarray(f, float)) * g / abs(h(FC))


def retardo_grupo():
    """Retardo esperado de la envolvente: retardo de grupo del enlace en f_c más
    medio periodo del DAC (retenedor de orden cero: cada valor sale durante 50 us)."""
    df = 1.0
    fase = np.unwrap(np.angle(H_enlace([FC - df, FC + df], 1)))
    return -(fase[1] - fase[0]) / (2 * np.pi * 2 * df) + 0.5 / FS


def referencia(osc=None, mu=OSC_MU, modo="a"):
    """Nivel DC y ganancia V_ADC/V_DAC a 1 kHz del circuito armado, desde el osciloscopio."""
    vmax, vmin = (osc[0], osc[1]) if osc else (OSC_VMAX, OSC_VMIN)
    pico_dac = A_C * (1 + mu) if modo == "a" else A_C
    return dict(vdc=(vmax + vmin) / 2, g=(vmax - vmin) / 2 / pico_dac)


def simular(n, mu, modo, ref, paso, compresion, ruido, luz, rng):
    """Respuesta supuesta en GPIO34 con el circuito armado."""
    x = tabla_dac(modo, mu) - V_DC
    a_pk = A_C * (1 + mu) if modo == "a" else A_C
    x = x - compresion * x**2 / a_pk  # beta del fototransistor cae cuando I_C sube
    # La tabla es periódica: la respuesta en estado estacionario sale directo de la FFT.
    # El DAC retiene cada valor 50 us: sinc en amplitud y medio periodo de retardo.
    f = np.fft.rfftfreq(N_TABLA, 1 / FS)
    zoh = np.sinc(f / FS) * np.exp(-1j * np.pi * f / FS)
    y = np.fft.irfft(np.fft.rfft(x) * H_enlace(f, ref["g"]) * zoh, N_TABLA)
    idx0 = int(rng.integers(N_TABLA))
    k = np.arange(n)
    t = k * paso / FS
    v = ref["vdc"] + y[(idx0 + paso * k) % N_TABLA]
    f1, f2 = rng.uniform(0, 2 * np.pi, 2)
    v += luz * (np.cos(2 * np.pi * 120 * t + f1) + 0.3 * np.cos(2 * np.pi * 240 * t + f2))
    v += rng.normal(0, ruido, n)
    v = np.round(np.clip(v, 0.0, ADC_SAT) / LSB) * LSB
    return dict(v=v, fs=FS / paso, idx0=idx0, mu=mu if modo == "a" else 0.0, modo=modo, atrasos=0,
                paso=paso, vsat=ADC_SAT, tlect=np.nan)


def guardar(c, ruta):
    with open(ruta, "w") as fh:
        fh.write(f"# fs={c['fs']:.0f} idx0={c['idx0']} paso={c['paso']} mu={c['mu']:.3f} modo={c['modo']} "
                 f"atrasos={c['atrasos']} tlect={c['tlect']:.1f} vsat={c['vsat']:.3f}\n")
        fh.write("t_s,v_V\n")
        np.savetxt(fh, np.column_stack([np.arange(len(c["v"])) / c["fs"], c["v"]]),
                   delimiter=",", fmt=["%.6f", "%.4f"])


def cargar(ruta):
    with open(ruta) as fh:
        cab = dict(campo.split("=") for campo in fh.readline()[1:].split())
    return de_cabecera(cab, np.loadtxt(ruta, delimiter=",", skiprows=2)[:, 1])


# ---------------- Procesamiento ----------------
def demodular(v, fs, sl):
    """Procedimiento de la Sec. 2.2 del preinforme. Devuelve m[n], la señal filtrada y la envolvente."""
    s = v - v.mean()                                                                # 1. quitar DC
    s = signal.sosfiltfilt(signal.butter(4, [850, 1150], "bandpass", fs=fs, output="sos"), s)  # 2. pasabanda
    a = np.abs(signal.hilbert(s))                                                   # 3. |señal analítica|
    a = signal.sosfiltfilt(signal.butter(4, 200, fs=fs, output="sos"), a)           # 4. pasabajos 200 Hz
    am = a[sl].mean()
    return (a - am) / am, s, a                                                      # 5. normalizar


def tono(x, t, f):
    """Amplitud y fase de x ~ A cos(2 pi f t + fase) por mínimos cuadrados."""
    M = np.column_stack([np.ones_like(t), np.cos(2 * np.pi * f * t), np.sin(2 * np.pi * f * t)])
    c, *_ = np.linalg.lstsq(M, x, rcond=None)
    return np.hypot(c[1], c[2]), -np.arctan2(c[2], c[1])


def analizar(c):
    v, fs, mu, modo = c["v"], c["fs"], c["mu"], c["modo"]
    n = len(v)
    t = np.arange(n) / fs
    sl = slice(n // 10, n - n // 10)  # sin el 10 % de cada extremo (bordes de Hilbert)

    # Ajuste de senos de frecuencia conocida (IEEE 1057): da las amplitudes sin
    # fuga espectral aunque n no sea múltiplo del periodo, y el ruido como residuo.
    # Las muestras saturadas no dicen cuánto pasó la señal de vsat: se dejan fuera.
    ok = v < c["vsat"] - 2 * LSB
    freqs = F_SENAL + F_LUZ + F_DIST
    M = np.column_stack([np.ones(n)] + [g(2 * np.pi * f * t) for f in freqs for g in (np.cos, np.sin)])
    coef, *_ = np.linalg.lstsq(M[ok], v[ok], rcond=None)
    amp = dict(zip(freqs, np.hypot(coef[1::2], coef[2::2])))
    resid = (v - M @ coef)[ok]
    cols = list(range(1 + 2 * len(F_SENAL)))
    v_sig = M[:, cols] @ coef[cols]  # señal sin ruido ni interferencia (también donde el ADC saturó)

    r = dict(dc=coef[0], ruido=resid.std(), luz=amp[120.0], sat=100 * (1 - ok.mean()))
    aux = dict(t=t, sl=sl)
    if modo == "c":
        return r, aux

    a1000 = amp[FC]
    p_sig = sum(amp[f] ** 2 / 2 for f in F_SENAL)
    r.update(vmax=v_sig.max(), vmin=v_sig.min(), a1000=a1000, G=a1000 / A_C,
             snr=10 * np.log10(p_sig / resid.var()),
             dist=100 * np.sqrt(sum(amp[f] ** 2 for f in F_DIST)) / a1000)
    if modo != "a" or mu <= 0:
        return r, aux

    a930, a1070 = amp[FC - FM], amp[FC + FM]
    r.update(a930=a930, a1070=a1070, r_bl=(a930 + a1070) / (2 * a1000), mu_fft=(a930 + a1070) / a1000,
             G930=a930 / (A_C * mu / 2), G1070=a1070 / (A_C * mu / 2))

    m_hat, s_bp, env = demodular(v, fs, sl)
    # Mensaje original: la muestra k del ADC se toma cuando el DAC saca el índice
    # idx0 + k*paso de la tabla (paso = FS/fs)
    m_ref = mu * np.cos(2 * np.pi * FM * (c["idx0"] / FS + t))
    e = env[sl]
    amp_h, fase_h = tono(m_hat[sl], t[sl], FM)
    _, fase_r = tono(m_ref[sl], t[sl], FM)
    r.update(mu_env=(e.max() - e.min()) / (e.max() + e.min()), mu_dem=amp_h,
             retardo=np.angle(np.exp(1j * (fase_r - fase_h))) / (2 * np.pi * FM),
             err_rms=100 * np.sqrt(np.mean((m_hat[sl] - m_ref[sl]) ** 2)) / mu,
             rho=np.corrcoef(m_hat[sl], m_ref[sl])[0, 1])
    aux.update(m_hat=m_hat, m_ref=m_ref, s_bp=s_bp, env=env)
    return r, aux


def esperados(mu, modo, ref):
    """Valores de referencia del circuito armado: DC y ganancia del osciloscopio,
    respuesta en frecuencia del diseño y mu del DAC."""
    vdc, G = ref["vdc"], ref["g"]
    e = dict(dc=vdc)
    if modo == "c":
        return e
    am = mu if modo == "a" else 0.0
    g = lambda f: abs(H_enlace(f, G))
    e.update(a1000=g(FC) * A_C, G=G, vmax=vdc + G * A_C * (1 + am), vmin=vdc - G * A_C * (1 + am))
    if modo == "a" and mu > 0:
        e.update(a930=g(FC - FM) * A_C * mu / 2, a1070=g(FC + FM) * A_C * mu / 2, r_bl=mu / 2,
                 mu_fft=mu, mu_env=mu, mu_dem=mu, G930=g(FC - FM), G1070=g(FC + FM), retardo=retardo_grupo())
    return e


def tipo_b(clave, valor):
    """Incertidumbre estándar tipo B (distribución rectangular)."""
    if clave in ("dc", "vmax", "vmin"):  # error absoluto del ADC calibrado + resolución
        return np.hypot(ADC_ERR / np.sqrt(3), LSB / np.sqrt(12))
    if clave in ("a930", "a1000", "a1070", "G", "G930", "G1070"):  # error de ganancia del ADC
        return ADC_ERR / ADC_LINEAL[1] / np.sqrt(3) * abs(valor)
    if clave == "retardo":  # el ADC retiene la muestra en algún punto del periodo del DAC tras la ISR
        return (1 / FS) / np.sqrt(12)
    return 0.0  # cocientes (mu, r_bl): el error de ganancia del ADC se cancela


def resumen(resultados, mu, modo, ref, ruta):
    esp = esperados(mu, modo, ref)
    R = len(resultados)
    filas = []
    print(f"\nResultados de {R} captura(s), modo={modo}, mu={mu:.3f}. U con k = 2 (95 %).")
    if R == 1:
        print("Con una sola captura no hay incertidumbre tipo A; use -r 5 o más.")
    print(f"Referencia: circuito armado, DC = {ref['vdc']:.3f} V y G = {ref['g']:.3f} (osciloscopio).")
    print(f"{'Magnitud':40s} {'Medido ± U':>22s} {'Referencia':>10s} {'ε (%)':>7s}")
    for titulo, mags in GRUPOS:
        lineas = []
        for clave, desc, unidad, esc, dec in mags:
            x = np.array([r.get(clave, np.nan) for r in resultados], float)
            if np.all(np.isnan(x)):
                continue
            m = x.mean()
            ua = x.std(ddof=1) / np.sqrt(R) if R > 1 else 0.0
            ub = tipo_b(clave, m)
            U = 2 * np.hypot(ua, ub)
            calc = esp.get(clave, np.nan)
            eps = 100 * abs(m - calc) / abs(calc) if np.isfinite(calc) and calc != 0 else np.nan
            txt = f"{m * esc:.{dec}f}" + (f" ± {U * esc:.{dec}f}" if U > 0 else "")
            nombre = f"{desc} [{unidad}]" if unidad else desc
            calc_txt = f"{calc * esc:.{dec}f}" if np.isfinite(calc) else "-"
            eps_txt = f"{eps:.1f}" if np.isfinite(eps) else "-"
            lineas.append(f"{nombre:40s} {txt:>22s} {calc_txt:>10s} {eps_txt:>7s}")
            filas.append([titulo, desc, unidad, m * esc, ua * esc, ub * esc, U * esc, calc * esc, eps])
        if lineas:
            print(f"-- {titulo}")
            print("\n".join(lineas))
    with open(ruta, "w") as fh:
        fh.write("grupo,magnitud,unidad,media,u_A,u_B,U_k2,referencia,error_pct\n")
        for f in filas:
            fh.write(",".join(f'"{x}"' if isinstance(x, str) else f"{x:.6g}" for x in f) + "\n")
    return {f[1]: f[3] for f in filas}


def comparar_osciloscopio(osc, resultados):
    """Punto 4: lo leído en el osciloscopio contra lo adquirido por el ADC."""
    vmax_o, vmin_o, ppmin_o = osc
    a_max, a_min = (vmax_o - vmin_o) / 2, ppmin_o / 2
    mu_o = (a_max - a_min) / (a_max + a_min)  # Ec. de mu del preinforme
    py = {k: np.nanmean([r.get(k, np.nan) for r in resultados]) for k in ("vmax", "vmin", "dc", "mu_dem")}
    print("\nComparación con el osciloscopio")
    print(f"{'':12s} {'Osciloscopio':>13s} {'ADC':>8s} {'Dif. (%)':>9s}")
    for nombre, o, p in [("Máximo [V]", vmax_o, py["vmax"]), ("Mínimo [V]", vmin_o, py["vmin"]),
                         ("DC [V]", (vmax_o + vmin_o) / 2, py["dc"]), ("mu", mu_o, py["mu_dem"])]:
        print(f"{nombre:12s} {o:13.3f} {p:8.3f} {100 * (p - o) / o:9.1f}")


# ---------------- Figuras ----------------
def graficar(c, aux, ref, prefijo):
    v, fs, t = c["v"], c["fs"], aux["t"]
    n = len(v)
    w = np.hanning(n)
    V = np.abs(np.fft.rfft((v - v.mean()) * w)) * 2 / w.sum()
    f = np.fft.rfftfreq(n, 1 / fs)

    fig, ax = plt.subplots(2, 1, figsize=(10, 7))
    m = t < 0.04
    ax[0].plot(t[m] * 1e3, v[m], lw=0.8)
    ax[0].axhspan(*ADC_LINEAL, color="C2", alpha=0.08, label="Rango lineal del ADC")
    ax[0].axhline(ref["vdc"], color="k", ls=":", lw=0.8)
    ax[0].axhline(c["vsat"], color="C3", ls="--", lw=0.8, label="Saturación del ADC")
    ax[0].set(title="Punto 4: señal recibida en GPIO34", xlabel="t [ms]", ylabel="$v_{ADC}$ [V]", ylim=(0, 3.3))
    ax[0].legend(loc="upper right", fontsize=8)
    ax[1].semilogy(f, V * 1e3, lw=0.8)
    for fx in F_SENAL + (120.0, 2 * FC):
        k = np.argmin(abs(f - fx))
        if V[k] * 1e3 > 0.05:
            ax[1].annotate(f"{fx:.0f} Hz", (f[k], V[k] * 1e3), textcoords="offset points", xytext=(0, 5),
                           ha="center", fontsize=8)
    ax[1].set(title="Punto 5: espectro (ventana de Hann)", xlabel="f [Hz]", ylabel="Amplitud [mV]",
              xlim=(0, 2500), ylim=(1e-2, 2e3))
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(f"{prefijo}_senal.png", dpi=120)

    if "m_hat" not in aux:
        return
    sl = aux["sl"]
    fig, ax = plt.subplots(3, 1, figsize=(10, 9))
    ini = t[sl][0]
    z = (t >= ini) & (t < ini + 3 / FM)  # tres periodos del mensaje
    ax[0].plot(t[z] * 1e3, aux["s_bp"][z], lw=0.6, c="0.6", label="Pasabanda 850-1150 Hz")
    ax[0].plot(t[z] * 1e3, aux["env"][z], "C3", label="Envolvente (Hilbert + pasabajos 200 Hz)")
    ax[0].set(title="Punto 6: demodulación", xlabel="t [ms]", ylabel="V")
    ax[1].plot(t[z] * 1e3, aux["m_ref"][z], "k", label="Mensaje generado (DAC)")
    ax[1].plot(t[z] * 1e3, aux["m_hat"][z], "C3--", label="Mensaje demodulado")
    ax[1].set(title="Punto 7: comparación", xlabel="t [ms]", ylabel="m(t) normalizado")
    ax[2].plot(t[sl] * 1e3, (aux["m_hat"] - aux["m_ref"])[sl], lw=0.7)
    ax[2].set(title="Error: demodulado - generado", xlabel="t [ms]", ylabel="Δm")
    for a in ax:
        a.grid(alpha=0.3)
    for a in ax[:2]:
        a.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(f"{prefijo}_demodulacion.png", dpi=120)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    fuente = ap.add_mutually_exclusive_group()
    fuente.add_argument("-p", "--puerto", default="/dev/ttyUSB0", help="en Windows es COM3, COM4, ...")
    fuente.add_argument("--simular", action="store_true", help="respuesta supuesta del circuito armado, sin hardware")
    fuente.add_argument("--archivo", nargs="+", help="reprocesa capturas .csv guardadas")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-n", type=int, default=8000, help="muestras por captura (máx. 20000; mejor múltiplo de 2000)")
    ap.add_argument("-r", type=int, default=1, help="repeticiones, para la incertidumbre tipo A")
    ap.add_argument("--mu", type=float, help="índice de modulación (en --simular, 0.5 por defecto)")
    ap.add_argument("--modo", choices=["a", "p", "c"], help="a: AM, p: solo portadora, c: DC (estática)")
    ap.add_argument("--osc", type=float, nargs=3, metavar=("VMAX", "VMIN", "PPMIN"),
                    help="osciloscopio: máximo y mínimo de v_ADC y pico a pico en la cintura de la envolvente")
    ap.add_argument("--salida", default="captura", help="prefijo de los archivos de salida")
    ap.add_argument("--sin-graficas", action="store_true", help="guarda las figuras sin abrir ventanas")
    sim = ap.add_argument_group("simulación")
    sim.add_argument("--paso", type=int, default=1, help="ticks del DAC entre muestras (fs = 20000/paso)")
    sim.add_argument("--ruido", type=float, default=0.006, help="ruido RMS del ADC [V]")
    sim.add_argument("--luz", type=float, default=0.02, help="amplitud de la luz ambiente de 120 Hz en el ADC [V]")
    sim.add_argument("--compresion", type=float, default=0.02, help="caída relativa de la ganancia en el pico")
    sim.add_argument("--semilla", type=int, help="semilla del ruido, para repetir la simulación")
    args = ap.parse_args()

    if args.archivo:
        caps = [cargar(ruta) for ruta in args.archivo]
        if any(c["tlect"] != c["tlect"] and c["atrasos"] > len(c["v"]) // 2 for c in caps):
            print("Aviso: capturas del firmware anterior, que muestreaba a ~7 kS/s y no a 20 kS/s; "
                  "los resultados no son válidos. Vuelva a medir.")
    elif args.simular:
        rng = np.random.default_rng(args.semilla)
        mu = 0.5 if args.mu is None else args.mu
        modo = args.modo or "a"
        ref = referencia(args.osc, mu, modo) if args.osc else referencia()
        caps = [simular(args.n, mu, modo, ref, args.paso, args.compresion, args.ruido, args.luz, rng)
                for _ in range(args.r)]
    else:
        caps = capturar_serial(args)
    ref = referencia(args.osc, caps[0]["mu"], caps[0]["modo"]) if args.osc else referencia()
    if not args.archivo:
        for k, c in enumerate(caps):
            guardar(c, f"{args.salida}.csv" if len(caps) == 1 else f"{args.salida}_{k + 1:02d}.csv")

    resultados, aux = [], None
    for c in caps:
        r, aux = analizar(c)
        resultados.append(r)
        if c["atrasos"] > 0:
            print(f"Aviso: {c['atrasos']} de {len(c['v'])} muestras se tomaron tarde")
        v = c["v"]
        if v.max() > ADC_LINEAL[1] or v.min() < ADC_LINEAL[0]:
            print(f"Nota: la señal sale del rango lineal del ADC ({v.min():.2f} a {v.max():.2f} V); "
                  f"{r['sat']:.2f} % de las muestras saturadas quedan fuera del ajuste.")

    modos = {c["modo"] for c in caps}
    if len(modos) > 1 or len({c["mu"] for c in caps}) > 1:
        print("Aviso: las capturas tienen modos o mu distintos; el resumen las mezcla")
    resumen(resultados, caps[0]["mu"], caps[0]["modo"], ref, f"{args.salida}_resultados.csv")
    if args.osc and caps[0]["modo"] == "a":
        comparar_osciloscopio(args.osc, resultados)

    graficar(caps[-1], aux, ref, args.salida)
    print(f"\nGuardado: {args.salida}*.csv, {args.salida}_senal.png" +
          (f", {args.salida}_demodulacion.png" if "m_hat" in aux else ""))
    if not args.sin_graficas:
        plt.show()


if __name__ == "__main__":
    main()
