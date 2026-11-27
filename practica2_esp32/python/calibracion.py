"""
Curva de calibración y características estáticas y dinámicas ("Sistemas de Medidas y
Características", Secs. 2-5) de los registros de control_pid.py, en un libro de Excel.

  python calibracion.py datos/<fecha>_temperatura.csv datos/<fecha>_motor.csv

Cada referencia que se mantiene en modo PID es una meseta. De los últimos W segundos de
cada meseta (estado estacionario) salen la media, sigma, el D medio y el error contra el
patrón; con eso, la curva de calibración por mínimos cuadrados, la no linealidad (Ec. 1),
la histéresis (subida contra bajada), la zona muerta y la saturación (de la curva medida
contra D), la resolución y los errores (Ecs. 2-4). Del inicio de cada meseta salen t_r,
t_s, t_u, %Su y tau (Secs. 5.2.1-5.2.2).

Todo lo estadístico queda como fórmulas: cambiar W, k o el patrón recalcula el libro.
Las métricas dinámicas buscan cruces en la serie y se escriben como valores.

Protocolo sugerido (cada referencia en modo PID, subiendo y luego bajando):
  Temperatura: 42, 44, 46, 48, 50, 48, 46, 44, 42 °C, 8 min cada una (W = 120 s).
  Motor: 200, 300, 400, 500, 600, 500, 400, 300, 200 RPM, 30 s cada una, 3 ciclos (W = 10 s).
"""
import argparse
import math
from pathlib import Path

import numpy as np
from openpyxl import Workbook
from openpyxl.chart import Reference, ScatterChart, Series
from openpyxl.chart.shapes import GraphicalProperties
from openpyxl.comments import Comment
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.utils import get_column_letter

from analizar import cargar, cruce, tramos
from control_pid import N_CUENTAS, TS

F = "Arial"
C_SUB, C_BAJ, C_GRIS = "2A78D6", "E07B39", "52514E"
NEGRO, AZUL, VERDE, ROJO = "000000", "0000FF", "008000", "C00000"
AMARILLO, GRIS = PatternFill("solid", fgColor="FFFF00"), PatternFill("solid", fgColor="E7E6E6")
BORDE = Border(bottom=Side(style="thin", color="A6A6A6"))

# Identificación en lazo abierto hecha en la práctica (entradas documentadas, no fórmulas)
IDENT = {
    "T": [("K", 0.374, "°C/%"), ("tau", 300.0, "s"), ("theta", 12.0, "s")],
    "M": [("K", 17.9, "RPM/%"), ("tau", 0.365, "s"), ("theta", 0.0, "s (+ T_s/2)"), ("D0 (zona muerta)", 57.8, "%")],
}
FUENTE = {
    "T": "Escalones de D 0-20-40 % en lazo abierto, datos/20261112_182135_temperatura.csv (ajuste por mínimos cuadrados).",
    "M": "Equilibrios del PID a 350 y 600 RPM y ajuste ARX, datos/20261110_154635_motor.csv.",
}


def celda(ws, ref, valor, color=NEGRO, negrita=False, fmt=None, relleno=None, nota=None):
    c = ws[ref]
    c.value = valor
    c.font = Font(name=F, color=color, bold=negrita)
    if fmt:
        c.number_format = fmt
    if relleno:
        c.fill = relleno
    if nota:
        c.comment = Comment(nota, "calibracion.py")
    return c


def encabezado(ws, fila, titulos, anchos=None):
    for j, t in enumerate(titulos, 1):
        c = ws.cell(fila, j, t)
        c.font = Font(name=F, bold=True)
        c.fill = GRIS
        c.alignment = Alignment(wrap_text=True, vertical="center")
        if anchos:
            ws.column_dimensions[get_column_letter(j)].width = anchos[j - 1]


def ejes(g, xr, yr):
    """Escalas que cubren los datos con divisiones redondas (1, 2 o 5 × 10^n, unas 5)."""
    for eje, (lo, hi) in ((g.x_axis, xr), (g.y_axis, yr)):
        bruto = (hi - lo) / 5 or 1.0
        e = 10 ** math.floor(math.log10(bruto))
        paso = next(k * e for k in (1, 2, 5, 10) if k * e >= bruto)
        eje.scaling.min = float(math.floor(lo / paso + 1e-9) * paso)
        eje.scaling.max = float(math.ceil(hi / paso - 1e-9) * paso)
        eje.majorUnit = float(paso)
        eje.number_format = "General"
        eje.delete = False


def mesetas(d, ventana):
    """Tramos de referencia constante en modo PID con al menos 'ventana' segundos."""
    t, y, r = d["t"], d["y"], d["r"]
    pid = d["activo"] & (d["modo"] == "PID")
    out, r_ant = [], None
    for i0, i1 in tramos(pid):
        cortes = [i0] + [i for i in range(i0 + 1, i1) if r[i] != r[i - 1]] + [i1]
        for a, b in zip(cortes[:-1], cortes[1:]):
            y0 = y[max(a - 5, 0):a].mean() if a > 0 else y[a]
            base = r_ant if r_ant is not None else y0
            r_ant = r[a]
            if t[b - 1] - t[a] < ventana + 1e-9:
                continue
            out.append(dict(a=a, b=b, t0=t[a], t1=t[b - 1], r=r[a], y0=y0,
                            sentido="Subida" if r[a] > base else "Bajada"))
    return out


def dinamica(d, m, ventana, banda, suave):
    """t_r (10-90 %), t_s (±banda), t_u y x_max (primer pico más allá de la referencia),
    M_p contra la referencia y tau (63.2 % del cambio hasta la media final). Los cruces
    y el extremo se buscan en la media móvil de 'suave' muestras: con la serie cruda el
    ruido se contaría como sobreimpulso."""
    t, y = d["t"][m["a"]:m["b"]] - m["t0"], d["y"][m["a"]:m["b"]]
    xF = y[t >= t[-1] - ventana].mean()
    if suave > 1 and len(y) > suave:
        y = np.convolve(np.pad(y, (suave // 2, suave - 1 - suave // 2), mode="edge"), np.ones(suave) / suave, "valid")
    paso = xF - m["y0"]
    res = dict(tr=math.nan, ts=math.nan, tu=math.nan, xmax=math.nan, Mp=math.nan, tau=math.nan)
    # Una meseta que arranca dentro de la banda (p. ej. la primera, si ya se estaba en la referencia) no es un escalón
    if abs(m["r"] - m["y0"]) < banda or abs(paso) < 1e-9:
        return res
    f = (y - m["y0"]) / paso
    # x_max es el primer pico: el extremo de la primera excursión más allá de la referencia. El máximo de toda la
    # meseta tomaría las oscilaciones del estado estacionario. Sin excursión no hay sobreimpulso.
    g = (y - m["y0"]) / (m["r"] - m["y0"])
    fuera_ref = np.flatnonzero(g >= 1)
    if len(fuera_ref):
        i0 = fuera_ref[0]
        vuelta = np.flatnonzero(g[i0:] < 1)
        k = i0 + int(np.argmax(g[i0:i0 + vuelta[0]] if len(vuelta) else g[i0:]))
        res.update(tu=t[k], xmax=y[k], Mp=(g[k] - 1) * 100)
    else:
        res["Mp"] = 0.0
    if f.max() >= 0.9:
        res["tr"] = cruce(t, f, 0.9) - cruce(t, f, 0.1)
    if f.max() >= 0.632:
        res["tau"] = cruce(t, f, 0.632)
    fuera = np.flatnonzero(np.abs(y - m["r"]) > banda)
    if len(fuera) == 0:
        res["ts"] = 0.0
    elif fuera[-1] < len(y) - 1:
        res["ts"] = t[fuera[-1] + 1]
    return res


def hoja_parametros(wb, sistemas, k_cob):
    ws = wb.create_sheet("Parametros")
    celda(ws, "A1", "Parámetros (las celdas amarillas se pueden cambiar; el libro se recalcula)", negrita=True)
    encabezado(ws, 3, ["Parámetro", "Sistema", "Valor", "Unidad", "Nota"], [42, 12, 12, 10, 80])
    filas = [("k", "Ambos", k_cob, "", "Factor de cobertura del error aleatorio: k·σ. k = 2 cubre ≈95 % de una normal (Sec. 4)"),
             ("Mp_umbral_T", "T", 2.0, "%", "M_p desde el cual la respuesta térmica se clasifica como de 2.º orden subamortiguada"),
             ("Mp_umbral_M", "M", 5.0, "%", "Igual para el motor; por encima de la cuantización del encoder (4.4 RPM en un "
                                           "escalón de 100 RPM ya es 4.4 %)")]
    for s in sistemas:
        if s["clave"] == "T":
            filas += [
                ("W_T", "T", s["ventana"], "s", "Ventana de estado estacionario: últimos W s de cada meseta"),
                ("banda_T", "T", s["banda"], "°C", "Banda del tiempo de establecimiento (Tabla 8 del preinforme)"),
                ("Dmax_T", "T", 40.0, "%", "D máximo del calentador (límite de seguridad, firmware y control_pid.py)"),
                ("Vref_T", "T", 1100.0, "mV", "Referencia del ADC del ESP32 a 0 dB (nominal 1.1 V; ver hoja de datos ESP32, ADC)"),
                ("bits_T", "T", 12, "bits", "Resolución del ADC del ESP32"),
                ("S_LM35", "T", 10.0, "mV/°C", "Sensibilidad del LM35 (hoja de datos)"),
            ]
        else:
            filas += [
                ("W_M", "M", s["ventana"], "s", "Ventana de estado estacionario: últimos W s de cada meseta"),
                ("banda_M", "M", s["banda"], "RPM", "Banda del tiempo de establecimiento (Tabla 8 del preinforme)"),
                ("Dmax_M", "M", 100.0, "%", "D máximo del motor"),
                ("N_cuentas", "M", s["cuentas"], "cuentas/vuelta", "Use el mismo valor de --cuentas-vuelta del registro (a mano se midieron ≈270)"),
                ("Ts_M", "M", TS, "s", "Período de muestreo del motor (tramas del ESP32)"),
            ]
    ref = {}
    for i, (nom, sis, val, uni, nota) in enumerate(filas, 4):
        celda(ws, f"A{i}", nom)
        celda(ws, f"B{i}", sis)
        celda(ws, f"C{i}", val, AZUL, relleno=AMARILLO)
        celda(ws, f"D{i}", uni)
        celda(ws, f"E{i}", nota)
        ref[nom] = f"Parametros!$C${i}"
    return ref


def hoja_datos(wb, s):
    ws = wb.create_sheet(f"Datos_{s['clave']}")
    d = s["d"]
    encabezado(ws, 1, ["t (s)", "Modo", "Activo", f"Referencia ({s['u']})", f"Medida ({s['u']})", "D (%)"],
               [10, 14, 8, 16, 16, 10])
    fuente = Font(name=F)
    for i in range(len(d["t"])):
        fila = (float(d["t"][i]), str(d["modo"][i]), int(d["activo"][i]), float(d["r"][i]),
                float(d["y"][i]), float(d["D"][i]))
        ws.append(fila)
    for col in ws.iter_cols(min_row=2, max_row=ws.max_row):
        for c in col:
            c.font = fuente
    ws.freeze_panes = "A2"
    n = len(d["t"]) + 1
    rango = {k: f"Datos_{s['clave']}!${col}$2:${col}${n}" for k, col in zip("tyD", "AEF")}
    return rango | {"n": n}


def hoja_mesetas(wb, s, P, rng):
    c, u = s["clave"], s["u"]
    ws = wb.create_sheet(f"Mesetas_{c}")
    celda(ws, "A1", f"{s['titulo']}: estado estacionario de cada referencia (últimos W s)", negrita=True)
    celda(ws, "A2", "Patrón: por defecto la referencia. Si mide con un instrumento externo (termómetro, "
                    "tacómetro), escriba su lectura encima en la columna N.")
    cab = ["#", "Sentido", f"Referencia ({u})", "t inicio (s)", "t fin (s)", "Índice inicial", "Índice final",
           "N muestras", f"Media ({u})", f"σ ({u})", f"Mín ({u})", f"Máx ({u})", "D medio (%)", f"Patrón ({u})",
           f"Error = media − patrón ({u})", f"|Error| ({u}) (Ec. 2)", "Error relativo (%) (Ec. 3)",
           f"σ de la media ({u})", f"Error aleatorio k·σ ({u})"]
    encabezado(ws, 4, cab, [5, 9, 12, 11, 11, 10, 10, 9, 12, 10, 11, 11, 11, 12, 14, 13, 13, 12, 14])
    W = P[f"W_{c}"]
    f0 = 5
    for i, m in enumerate(s["mesetas"]):
        f = f0 + i
        y, D = rng["y"], rng["D"]
        tramo = lambda col: f"INDEX({col},F{f}):INDEX({col},G{f})"
        celda(ws, f"A{f}", i + 1)
        celda(ws, f"B{f}", m["sentido"])
        celda(ws, f"C{f}", float(m["r"]), fmt="0.0#")
        celda(ws, f"D{f}", float(m["t0"]), fmt="0.0#")
        celda(ws, f"E{f}", float(m["t1"]), fmt="0.0#")
        celda(ws, f"F{f}", f"=MATCH(E{f}-{W},{rng['t']},1)+1", VERDE)
        celda(ws, f"G{f}", f"=MATCH(E{f},{rng['t']},1)", VERDE)
        celda(ws, f"H{f}", f"=G{f}-F{f}+1")
        celda(ws, f"I{f}", f"=AVERAGE({tramo(y)})", VERDE, fmt="0.000")
        celda(ws, f"J{f}", f"=STDEV({tramo(y)})", VERDE, fmt="0.000")
        celda(ws, f"K{f}", f"=MIN({tramo(y)})", VERDE, fmt="0.000")
        celda(ws, f"L{f}", f"=MAX({tramo(y)})", VERDE, fmt="0.000")
        celda(ws, f"M{f}", f"=AVERAGE({tramo(D)})", VERDE, fmt="0.00")
        celda(ws, f"N{f}", f"=C{f}", AZUL, fmt="0.00", relleno=AMARILLO)
        celda(ws, f"O{f}", f"=I{f}-N{f}", fmt="0.000")
        celda(ws, f"P{f}", f"=ABS(O{f})", fmt="0.000")
        celda(ws, f"Q{f}", f'=IF(N{f}=0,"",P{f}/ABS(N{f})*100)', fmt="0.00")
        celda(ws, f"R{f}", f"=J{f}/SQRT(H{f})", fmt="0.0000")
        celda(ws, f"S{f}", f"={P['k']}*J{f}", fmt="0.000")
    ws.freeze_panes = "C5"
    f1 = f0 + len(s["mesetas"]) - 1
    return {col: f"Mesetas_{c}!${col}${f0}:${col}${f1}" for col in "BCIJMNOPQ"}


def hoja_estatica(wb, s, P, M):
    c, u = s["clave"], s["u"]
    ws = wb.create_sheet(f"Estatica_{c}")
    celda(ws, "A1", f"{s['titulo']}: curva de calibración y características estáticas (Secs. 2-3)", negrita=True)
    cab = ["Referencia", f"Patrón medio ({u})", f"Medida subida ({u})", f"Medida bajada ({u})",
           f"Medida media ({u})", "Mesetas", f"Histéresis |sub − baj| ({u})", f"Recta ajustada ({u})",
           f"Residuo ({u})", f"|Residuo| ({u})", f"Error medio ({u})"]
    encabezado(ws, 3, cab, [11, 12, 12, 12, 12, 9, 14, 12, 11, 11, 11])
    niveles = sorted({float(m["r"]) for m in s["mesetas"]})
    f0 = 4
    S, B = "$O$5", "$O$6"  # pendiente y ordenada de la recta (filas S y B del resumen)
    for i, nv in enumerate(niveles):
        f = f0 + i
        avg = lambda col, extra="": f"IFERROR(AVERAGEIFS({M[col]},{M['C']},$A{f}{extra}),\"\")"
        celda(ws, f"A{f}", nv, fmt="0.0#")
        celda(ws, f"B{f}", f"={avg('N')}", VERDE, fmt="0.000")
        celda(ws, f"C{f}", f"={avg('I', ',' + M['B'] + ',\"Subida\"')}", VERDE, fmt="0.000")
        celda(ws, f"D{f}", f"={avg('I', ',' + M['B'] + ',\"Bajada\"')}", VERDE, fmt="0.000")
        celda(ws, f"E{f}", f"={avg('I')}", VERDE, fmt="0.000")
        celda(ws, f"F{f}", f"=COUNTIFS({M['C']},$A{f})", VERDE)
        celda(ws, f"G{f}", f'=IF(OR(C{f}="",D{f}=""),"",ABS(C{f}-D{f}))', fmt="0.000")
        celda(ws, f"H{f}", f"={S}*B{f}+{B}", fmt="0.000")
        celda(ws, f"I{f}", f"=E{f}-H{f}", fmt="0.000")
        celda(ws, f"J{f}", f"=ABS(I{f})", fmt="0.000")
        celda(ws, f"K{f}", f"=E{f}-B{f}", fmt="0.000")
    f1 = f0 + len(niveles) - 1
    col = lambda L: f"${L}${f0}:${L}${f1}"

    for j, t in enumerate(["Característica", "Valor", "Unidad", "Cómo se calcula"]):
        x = ws.cell(3, 14 + j, t)
        x.font = Font(name=F, bold=True)
        x.fill = GRIS
    for L, w in zip("MNOPQ", [2, 38, 12, 10, 70]):
        ws.column_dimensions[L].width = w
    resol = (f"={P['Vref_T']}/2^{P['bits_T']}/{P['S_LM35']}" if c == "T"
             else f"=60/({P['N_cuentas']}*{P['Ts_M']})")
    # (clave, característica, valor, unidad, nota); <clave> en una fórmula es la celda de esa fila
    filas = [
        (None, "Curva de calibración", None, None, None),
        ("S", "Sensibilidad (pendiente)", f"=SLOPE({M['I']},{M['N']})", f"{u}/{u}",
         "Mínimos cuadrados de la media de cada meseta contra el patrón (Sec. 2.1 iv)"),
        ("B", "Ordenada al origen", f"=INTERCEPT({M['I']},{M['N']})", u, "Corrimiento de la recta"),
        ("R2", "R²", f"=RSQ({M['I']},{M['N']})", "", "Coeficiente de determinación del ajuste"),
        ("xmin", "Rango de medida: mínimo", f"=MIN({M['N']})", u, "Límite inferior del patrón ensayado (Sec. 2.1 i)"),
        ("xmax", "Rango de medida: máximo", f"=MAX({M['N']})", u, "Límite superior del patrón ensayado"),
        ("Xs", "Alcance X_s", "=<xmax>-<xmin>", u, "Máximo − mínimo de la entrada (Sec. 2.1 ii)"),
        ("ymin", "Rango de salida: mínimo", f"=MIN({M['I']})", u, "Medida mínima en estado estacionario"),
        ("ymax", "Rango de salida: máximo", f"=MAX({M['I']})", u, ""),
        ("Ys", "Alcance de salida", "=<ymax>-<ymin>", u, "Salida a fondo de escala (Sec. 2.1 iii)"),
        (None, "No linealidad", None, None, None),
        ("h", "Desviación máxima h", f"=MAX({col('J')})", u, "Mayor |medida media − recta| entre los niveles (Sec. 2.2)"),
        ("NL", "No linealidad (%)", "=<h>/<Xs>*100", "%", "h / X_s × 100 (Ec. 1)"),
        (None, "Histéresis", None, None, None),
        ("H", "Histéresis máxima", f'=IF(COUNT({col('G')})=0,"",MAX({col('G')}))', u,
         "Mayor |subida − bajada| en un mismo nivel (Sec. 2.4)"),
        ("H%", "Histéresis (% del alcance de salida)", '=IF(<H>="","",<H>/<Ys>*100)', "%", ""),
        (None, "Zona muerta y saturación", None, None, None),
        ("SD", "Pendiente medida contra D", f"=SLOPE({M['I']},{M['M']})", f"{u}/%",
         "Recta de la medida estacionaria contra el D medio de cada meseta"),
    ]
    if c == "T":
        filas += [
            ("B0", "Lectura con D = 0 (zona muerta)", f"=INTERCEPT({M['I']},{M['M']})", u,
             "Sin calefacción la temperatura no baja de aquí: referencias menores no cambian la salida (Sec. 2.3)"),
            ("sat", "Saturación: salida con D_max", f"=<B0>+<SD>*{P['Dmax_T']}", u,
             "Máxima temperatura alcanzable con D_T = D_max (Sec. 2.4)"),
            (None, "Resolución", None, None, None),
            ("res", "Resolución teórica", resol, u,
             "V_ref / 2^n / (10 mV/°C): un paso del ADC (el promedio de 64×20 lecturas la mejora)"),
        ]
    else:
        filas += [
            ("D0", "Zona muerta: D con 0 RPM", f"=-INTERCEPT({M['I']},{M['M']})/<SD>", "%",
             "Por debajo de este D el motor no gira (Sec. 2.3)"),
            ("sat", "Saturación: salida con D_max", f"=<SD>*({P['Dmax_M']}-<D0>)", u,
             "Velocidad máxima con D = 100 %, extrapolando la recta (Sec. 2.4)"),
            (None, "Resolución", None, None, None),
            ("res", "Resolución teórica", resol, u, "Una cuenta por período: 60 / (N_cuentas · T_s)"),
        ]
    filas += [
        ("reso", "Resolución observada", float(s["res_obs"]), u,
         "Menor cambio no nulo entre lecturas del registro (valor de calibracion.py). Si es 0.001, es la precisión "
         "con que se guarda el CSV: el promedio de muchas lecturas oculta el paso del ADC"),
        (None, "Errores (Sec. 3)", None, None, None),
        ("ea", "Error absoluto máximo", f"=MAX({M['P']})", u, "|valor medido − valor real| (Ec. 2), con la media de la meseta"),
        ("er", "Error relativo máximo", f"=MAX({M['Q']})", "%", "Ec. 3"),
        ("es", "Error sistemático (sesgo medio)", f"=AVERAGE({M['O']})", u, "Promedio con signo del error: se mantiene en valor y signo"),
        ("sig", "Precisión: σ combinada", f"=SQRT(SUMPRODUCT({M['J']},{M['J']})/COUNT({M['J']}))", u,
         "Raíz del promedio de σ² de las mesetas (dispersión de las lecturas)"),
        ("eal", "Error aleatorio k·σ", f"={P['k']}*<sig>", u, "k de la hoja Parametros"),
        ("et", "Error total", "=SQRT(<es>^2+<eal>^2)", u, "√(sistemático² + aleatorio²) (Ec. 4)"),
        ("et%", "Error total (% del alcance)", "=<et>/<Xs>*100", "%", ""),
    ]
    fila_de = {k: f"O{i}" for i, (k, *_) in enumerate(filas, 4) if k}
    for i, (k, nom, val, uni, nota) in enumerate(filas, 4):
        if val is None:
            celda(ws, f"N{i}", nom, negrita=True)
            continue
        if isinstance(val, str):
            for kk, ref in fila_de.items():
                val = val.replace(f"<{kk}>", ref)
        color = AZUL if isinstance(val, float) else (VERDE if "!" in val else NEGRO)
        celda(ws, f"N{i}", nom)
        celda(ws, f"O{i}", val, color, fmt="0.000")
        celda(ws, f"P{i}", uni)
        celda(ws, f"Q{i}", nota)
        ws[f"Q{i}"].alignment = Alignment(wrap_text=True)

    g = ScatterChart()
    g.title = f"Curva de calibración: {s['titulo'].lower()}"
    g.style = 13
    g.x_axis.title = f"Patrón ({u})"
    g.y_axis.title = f"Medida ({u})"
    g.height, g.width = 9, 16
    x = Reference(ws, min_col=2, min_row=f0, max_row=f1)
    for colnum, nombre, color in [(3, "Subida", C_SUB), (4, "Bajada", C_BAJ), (8, "Recta ajustada", C_GRIS)]:
        se = Series(Reference(ws, min_col=colnum, min_row=f0, max_row=f1), x, title=nombre)
        if colnum == 8:
            se.marker.symbol = "none"
            se.graphicalProperties.line.solidFill = color
            se.graphicalProperties.line.width = 19050
        else:
            se.marker.symbol = "circle" if nombre == "Subida" else "triangle"
            se.marker.size = 8
            se.marker.graphicalProperties = GraphicalProperties(solidFill=color)
            se.marker.graphicalProperties.line.solidFill = color
            se.graphicalProperties.line.noFill = True
        g.series.append(se)
    ejes(g, (niveles[0], niveles[-1]), (niveles[0], niveles[-1]))
    ws.add_chart(g, f"A{f1 + 3}")
    ws.freeze_panes = "B4"


def hoja_dinamica(wb, s, P, M):
    c, u = s["clave"], s["u"]
    ws = wb.create_sheet(f"Dinamica_{c}")
    celda(ws, "A1", f"{s['titulo']}: respuesta a cada cambio de referencia (Sec. 5.2)", negrita=True)
    celda(ws, "A2", f"t_r, t_s, t_u, x_max, M_p y τ se buscan en la media móvil de {s['suave']} muestras de la serie "
                    "(valores de calibracion.py); x_F, %Su, e_ss y la clasificación son fórmulas.")
    cab = ["#", "Sentido", f"x inicial ({u})", f"Referencia ({u})", f"x_F final ({u})", "t_r 10-90 % (s)",
           "t_s ±banda (s)", "t_u al primer pico (s)", f"x_max ({u})", "%Su = Δx_max/Δx_F (%)",
           "M_p sobre la referencia (%)", "τ al 63.2 % (s)", f"e_ss ({u})", "Respuesta"]
    encabezado(ws, 4, cab, [5, 9, 11, 11, 11, 11, 11, 11, 11, 13, 13, 11, 10, 30])
    f0 = 5
    num = lambda v: None if v is None or (isinstance(v, float) and math.isnan(v)) else float(v)
    for i, (m, dy) in enumerate(zip(s["mesetas"], s["din"])):
        f = f0 + i
        celda(ws, f"A{f}", i + 1)
        celda(ws, f"B{f}", f"=Mesetas_{c}!B{f}", VERDE)
        celda(ws, f"C{f}", float(m["y0"]), AZUL, fmt="0.000")
        celda(ws, f"D{f}", f"=Mesetas_{c}!C{f}", VERDE, fmt="0.0#")
        celda(ws, f"E{f}", f"=Mesetas_{c}!I{f}", VERDE, fmt="0.000")
        for L, k in zip("FGHIKL", ["tr", "ts", "tu", "xmax", "Mp", "tau"]):
            celda(ws, f"{L}{f}", num(dy[k]), AZUL, fmt="0.000" if L == "I" else "0.00")
        celda(ws, f"J{f}", f'=IF(OR(I{f}="",E{f}=C{f}),"",(I{f}-C{f})/(E{f}-C{f})*100)', fmt="0.0")
        celda(ws, f"M{f}", f"=ABS(D{f}-E{f})", fmt="0.000")
        celda(ws, f"N{f}", f'=IF(K{f}="","",IF(K{f}>{P['Mp_umbral_' + c]},"2.º orden subamortiguado","1.er orden o sobreamortiguado"))')
    f1 = f0 + len(s["mesetas"]) - 1
    r = f1 + 2
    celda(ws, f"A{r}", "Promedios", negrita=True)
    for j, sentido in enumerate(["Subida", "Bajada"]):
        celda(ws, f"B{r + 1 + j}", sentido)
        for L in "FGHJKL":
            rango = f"${L}${f0}:${L}${f1}"
            celda(ws, f"{L}{r + 1 + j}", f'=IFERROR(AVERAGEIFS({rango},$B${f0}:$B${f1},"{sentido}"),"")', fmt="0.00")

    r += 4
    celda(ws, f"A{r}", "Identificación en lazo abierto (modelo de primer orden con retardo, Ec. 12)", negrita=True)
    for j, (nom, val, uni) in enumerate(IDENT[c], 1):
        celda(ws, f"B{r + j}", nom)
        celda(ws, f"C{r + j}", val, AZUL, fmt="0.000", nota="Fuente: " + FUENTE[c])
        celda(ws, f"D{r + j}", uni)
    celda(ws, f"B{r + len(IDENT[c]) + 1}", "Fuente: " + FUENTE[c])

    g = ScatterChart()
    g.title = f"{s['titulo']}: medida y referencia"
    g.style = 13
    g.x_axis.title = "t (s)"
    g.y_axis.title = u
    g.height, g.width = 9, 22
    nd = s["rng"]["n"]
    hoja = wb[f"Datos_{c}"]
    x = Reference(hoja, min_col=1, min_row=2, max_row=nd)
    for colnum, nombre, color in [(5, "Medida", C_SUB), (4, "Referencia", C_GRIS)]:
        se = Series(Reference(hoja, min_col=colnum, min_row=2, max_row=nd), x, title=nombre)
        se.marker.symbol = "none"
        se.smooth = False
        se.graphicalProperties.line.solidFill = color
        se.graphicalProperties.line.width = 12700
        if colnum == 4:
            se.graphicalProperties.line.dashStyle = "dash"
        g.series.append(se)
    d = s["d"]
    ejes(g, (d["t"].min(), d["t"].max()), (min(d["y"].min(), d["r"].min()), max(d["y"].max(), d["r"].max())))
    ws.add_chart(g, f"A{r + len(IDENT[c]) + 3}")
    ws.freeze_panes = "C5"


def hoja_leeme(ws, sistemas, simulado):
    ws.title = "Leeme"
    ws.column_dimensions["A"].width = 120
    lineas = []
    if simulado:
        lineas.append(("DATOS SIMULADOS: este libro es un ejemplo hecho con las plantas identificadas, no una medición.", ROJO, True))
    lineas += [
        ("Curva de calibración y características del sistema de medida (Práctica 2)", NEGRO, True),
        ("Según «Sistemas de Medidas y Características» (R. Acuña): curva de calibración, alcance, sensibilidad, "
         "no linealidad (Ec. 1), zona muerta, resolución, histéresis, saturación, errores (Ecs. 2-4) y respuesta "
         "dinámica (Sec. 5.2).", NEGRO, False),
        ("", NEGRO, False),
        ("Registros", NEGRO, True),
    ] + [(f"  {s['titulo']}: {s['archivo']}", NEGRO, False) for s in sistemas] + [
        ("", NEGRO, False),
        ("Protocolo (modo PID, cada referencia se mantiene hasta pasar a la siguiente)", NEGRO, True),
        ("  Temperatura: 42 → 44 → 46 → 48 → 50 → 48 → 46 → 44 → 42 °C, 8 min cada una. Sin calentar el LM35 lee "
         "≈40.4 °C y con D = 40 % llega a ≈55 °C, así que el ensayo queda dentro de lo alcanzable.", NEGRO, False),
        ("  Motor: 200 → 300 → 400 → 500 → 600 → 500 → 400 → 300 → 200 RPM, 30 s cada una, 3 ciclos.", NEGRO, False),
        ("  La parte que sube y la que baja dan la histéresis; los ciclos repetidos, la repetibilidad.", NEGRO, False),
        ("", NEGRO, False),
        ("Hojas", NEGRO, True),
        ("  Parametros: ventana de estado estacionario W, factor k, D_max y datos para la resolución.", NEGRO, False),
        ("  Mesetas_X: media, σ, D medio y errores de los últimos W s de cada referencia.", NEGRO, False),
        ("  Estatica_X: curva de calibración por niveles (subida y bajada), recta de mínimos cuadrados y resumen.", NEGRO, False),
        ("  Dinamica_X: t_r, t_s, t_u, %Su, M_p, τ y e_ss de cada cambio de referencia, e identificación en lazo abierto.", NEGRO, False),
        ("  Datos_X: el registro completo.", NEGRO, False),
        ("", NEGRO, False),
        ("Convenciones", NEGRO, True),
        ("  Fondo amarillo y texto azul: entradas que se pueden cambiar. Negro: fórmulas. Verde: vínculos a otra hoja.", NEGRO, False),
        ("  Patrón (Mesetas_X, columna N): por defecto es la referencia del PID. Con un PI la medida media tiende a la "
         "referencia, así que ese error mide el lazo, no el sensor. Para calibrar el sensor escriba encima la lectura "
         "de un instrumento externo (termómetro junto al LM35, tacómetro óptico) tomada en la misma meseta.", NEGRO, False),
        ("  Para regenerar: python python/calibracion.py datos/<fecha>_temperatura.csv datos/<fecha>_motor.csv", NEGRO, False),
    ]
    for i, (txt, color, neg) in enumerate(lineas, 1):
        c = ws.cell(i, 1, txt)
        c.font = Font(name=F, color=color, bold=neg, size=13 if i == 1 else 11)
        c.alignment = Alignment(wrap_text=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+", help="registros de control_pid.py (temperatura y/o motor)")
    ap.add_argument("-o", "--salida", help="libro de salida (por defecto <csv>_calibracion.xlsx)")
    ap.add_argument("--ventana-t", type=float, default=120.0, help="s de estado estacionario en temperatura")
    ap.add_argument("--ventana-m", type=float, default=10.0, help="s de estado estacionario en el motor")
    ap.add_argument("--cuentas-vuelta", type=float, default=N_CUENTAS)
    ap.add_argument("--suave-t", type=int, default=15, help="muestras de la media móvil para la dinámica térmica")
    ap.add_argument("--suave-m", type=int, default=3, help="muestras de la media móvil para la dinámica del motor")
    ap.add_argument("--k", type=float, default=2.0, help="factor de cobertura del error aleatorio")
    ap.add_argument("--simulado", action="store_true", help="marca el libro como ejemplo simulado")
    args = ap.parse_args()

    sistemas = []
    for ruta in args.csv:
        d = cargar(ruta)
        c = "T" if d["termico"] else "M"
        ventana = args.ventana_t if c == "T" else args.ventana_m
        ms = mesetas(d, ventana)
        if len(ms) < 2:
            raise SystemExit(f"{ruta}: hacen falta al menos 2 referencias en modo PID de más de {ventana:g} s")
        sistemas.append(dict(clave=c, d=d, archivo=ruta, ventana=ventana, banda=d["cfg"].banda,
                             titulo="Temperatura" if c == "T" else "Velocidad del motor", u="°C" if c == "T" else "RPM",
                             cuentas=args.cuentas_vuelta, mesetas=ms,
                             suave=args.suave_t if c == "T" else args.suave_m,
                             din=[dinamica(d, m, ventana, d["cfg"].banda, args.suave_t if c == "T" else args.suave_m)
                                  for m in ms],
                             res_obs=np.diff(np.unique(np.round(d["y"], 6))).min()))
    sistemas.sort(key=lambda s: s["clave"] != "T")

    wb = Workbook()
    hoja_leeme(wb.active, sistemas, args.simulado)
    P = hoja_parametros(wb, sistemas, args.k)
    for s in sistemas:
        s["rng"] = hoja_datos(wb, s)
    for s in sistemas:
        M = hoja_mesetas(wb, s, P, s["rng"])
        hoja_estatica(wb, s, P, M)
        hoja_dinamica(wb, s, P, M)
    orden = ["Leeme", "Parametros"] + [f"{h}_{s['clave']}" for s in sistemas for h in ("Estatica", "Dinamica", "Mesetas")] \
        + [f"Datos_{s['clave']}" for s in sistemas]
    wb._sheets = [wb[n] for n in orden]
    salida = Path(args.salida) if args.salida else Path(args.csv[0]).with_name(Path(args.csv[0]).stem + "_calibracion.xlsx")
    wb.calculation.fullCalcOnLoad = True
    wb.save(salida)
    for s in sistemas:
        print(f"{s['titulo']}: {len(s['mesetas'])} mesetas")
    print(f"Guardado {salida}")


if __name__ == "__main__":
    main()
