"""
Control PID de temperatura y velocidad (Práctica 2, Instrumentación Virtual).

Interfaz de la Sec. 3.4 del preinforme: una sola ventana con Tkinter y Matplotlib.
El ESP32 (src/main.cpp) envía cada 50 ms la trama "t,mV,cuentas" y este programa
responde "D_T,D_M". El control corre en un hilo aparte, al ritmo de las tramas, y
la ventana se redibuja a 5 Hz:
  - Velocidad:   T_s = 50 ms. RPM = cuentas / N_pulsos/vuelta * 60 / 0.05 (Ec. 8)
  - Temperatura: T_s = 1 s. T = promedio de 20 tramas de mV / 10 mV/°C (Ec. 3)
Cada lazo tiene su PID discreto (Ecs. 10-12): derivada sobre -y con filtro
T_f = K_d/(5 K_p) e integración condicional (anti-windup). Los lazos se inician y
detienen por separado. "Lazo abierto" aplica un D fijo para el ensayo escalón.

Seguridad (Sec. 3.2): D_T <= 40 %. El lazo térmico se apaga si T > 60 °C, si
V_out sale de 150-700 mV o si con D_max la temperatura no sube 1 °C en 60 s sin
haberse calentado desde el inicio, o baja más de 2 °C. El
motor se apaga si con D > 30 % no llegan cuentas en 1 s. EMERGENCIA (o la tecla
Esc) pone los dos PWM en 0 de inmediato, y el ESP32 lo hace solo si deja de
recibir comandos durante 0.5 s.

Cada muestra se guarda en datos/<fecha>_temperatura.csv y datos/<fecha>_motor.csv.
"Guardar CSV" cierra esos archivos y el registro sigue en unos nuevos.

Uso:
  python control_pid.py -p /dev/ttyUSB0           # con el ESP32 (en Windows: -p COM3)
  python control_pid.py --simular                 # plantas supuestas del preinforme, sin hardware
  python control_pid.py --simular --x 10          # simulación 10 veces más rápida
  python control_pid.py -p /dev/ttyUSB0 --contar  # cuenta el encoder girando el eje a mano (paso 2)
"""
import argparse
import csv
import math
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

# ---------------- Parámetros del preinforme ----------------
TS = 0.05            # s: período de las tramas del ESP32 = T_s del motor
TRAMAS_T = 20        # tramas por muestra térmica: T_s = 1 s
MV_POR_C = 10.0      # LM35 (Ec. 3)
N_CUENTAS = 280      # cuentas por vuelta del eje de salida: 4 flancos x 7 pulsos x 10:1 (Ec. 19)
VM = 3.0             # voltaje del motor [V]
I_R100, P_R100, V_R100 = 330.5, 2.404, 7.272  # mA, W y V en R_H a D = 100 % (Tabla 4, V2 = 8 V)
HISTORIA_T, HISTORIA_M = 4 * 3600, 20 * 60     # s que se guardan para las gráficas (el CSV lo guarda todo)
VENTANAS = {"temperatura": (("2 min", 120), ("5 min", 300), ("10 min", 600), ("30 min", 1800), ("1 h", 3600)),
            "motor": (("5 s", 5), ("10 s", 10), ("30 s", 30), ("1 min", 60), ("5 min", 300))}

# Seguridad (Sec. 3.2)
DMAX_T, T_MAX = 40.0, 60.0           # %, °C
VOUT_MIN, VOUT_MAX = 150.0, 700.0    # mV
T_SAT, SUBIDA_MIN = 60.0, 1.0        # con D_max, T debe subir 1 °C en 60 s...
CAIDA_MAX = 2.0                      # ...salvo que ya esté caliente (equilibrio); y no bajar más de 2 °C
D_ALTO, T_SIN_CUENTAS = 30.0, 1.0    # %, s


@dataclass
class Config:
    clave: str        # nombre del CSV
    titulo: str
    unidad: str
    Ts: float
    ref: tuple        # (mínima, máxima, inicial)
    ganancias: tuple  # K_p, K_i, K_d iniciales (SIMC; temperatura con la planta medida el 12/11)
    Dmax: float
    banda: float      # banda del tiempo de establecimiento (Tabla 8)
    crudo: str        # señal del sensor que se guarda en el CSV
    paso: float       # cambio de la referencia con los botones - y +


# Escalones 0-20-40 % del 12/11: K = 0.374 °C/%, tau = 300 s, theta = 12 s (+ T_s/2). SIMC con tau_c = 100 s
# da un PI; con tau_c = theta, K_p = 32 %/°C saturaría D_max con errores de 1 °C. Sin calentar el LM35 lee
# unos 40 °C, así que la referencia inicial va por encima.
CFG_T = Config("temperatura", "Temperatura", "°C", 1.0, (25.0, 50.0, 45.0), (7.1, 0.024, 0.0), DMAX_T, 0.5,
               "Vout_mV", 0.5)
CFG_M = Config("motor", "Motor", "RPM", TS, (150.0, 600.0, 400.0), (0.011, 0.53, 0.0004), 100.0, 10.0, "cuentas",
               25.0)


# ---------------- Control ----------------
class PID:
    """PID paralelo discreto del preinforme (Ecs. 10-12)."""

    def __init__(s, Ts, umax):
        s.Ts, s.umax = Ts, umax
        s.Kp = s.Ki = s.Kd = 0.0
        s.reiniciar()

    def reiniciar(s, u0=0.0):
        """La integral arranca en u0 para que la salida no salte (u0 = D que se aplicaba)."""
        s.I, s.D, s.y_ant = u0, 0.0, None

    def paso(s, r, y):
        e = r - y
        dy = 0.0 if s.y_ant is None else y - s.y_ant
        s.y_ant = y
        if s.Kd > 0:
            Tf = s.Kd / (5 * s.Kp) if s.Kp > 0 else s.Ts
            s.D = (Tf * s.D - s.Kd * dy) / (Tf + s.Ts)
        else:
            s.D = 0.0
        I = s.I + s.Ki * s.Ts * e
        un = s.Kp * e + I + s.D
        u = min(max(un, 0.0), s.umax)
        if un == u or e * (un - u) < 0:  # integración condicional
            s.I = I
        else:
            u = min(max(s.Kp * e + s.I + s.D, 0.0), s.umax)
        return u, e


def metricas(t, y, t0, y0, r, banda):
    """Tiempo de subida (10-90 %), de establecimiento (±banda), sobreimpulso (%) y error
    estacionario de un escalón de y0 a r que empezó en t0. NaN mientras no aplique."""
    res = dict(tr=math.nan, ts=math.nan, Mp=math.nan, ess=math.nan)
    t, y = np.asarray(t, float) - t0, np.asarray(y, float)
    if len(y) < 2 or abs(r - y0) < 1e-9:
        return res
    f = (y - y0) / (r - y0)  # fracción del escalón recorrida
    res["Mp"] = max(0.0, f.max() - 1) * 100
    if f.max() >= 0.9:
        res["tr"] = t[np.argmax(f >= 0.9)] - t[np.argmax(f >= 0.1)]
    fuera = np.flatnonzero(np.abs(y - r) > banda)
    if len(fuera) == 0:
        res["ts"] = 0.0
    elif fuera[-1] < len(y) - 1:
        res["ts"] = t[fuera[-1] + 1]
    if not math.isnan(res["ts"]):
        res["ess"] = abs(r - y[-max(1, len(y) // 5):].mean())
    return res


class Lazo:
    """Estado de un lazo: referencia, ganancias, modo, PID, historial y escalón en curso."""
    MAX_PASO = 36000  # muestras guardadas para las métricas (30 min del motor)

    def __init__(s, cfg, ventana):
        s.cfg = cfg
        s.pid = PID(cfg.Ts, cfg.Dmax)
        s.pid.Kp, s.pid.Ki, s.pid.Kd = cfg.ganancias
        s.ref = cfg.ref[2]
        s.modo = "PID"  # o "Lazo abierto"
        s.D_manual = 0.0
        s.activo = False
        s.D = 0.0
        s.estado, s.aviso = "Detenido", ""
        s.t = s.y = s.e = s.crudo = math.nan
        n = int(ventana / cfg.Ts) + 2
        s.hist = {k: deque(maxlen=n) for k in ("t", "r", "y", "D", "e")}
        s.paso = None  # escalón en curso: t0, y0, r y las muestras desde entonces

    def iniciar(s):
        s.activo = True
        s.pid.reiniciar(s.D)
        s.estado = "En control" if s.modo == "PID" else "Lazo abierto"
        s.nuevo_paso()

    def detener(s, motivo="Detenido"):
        s.activo, s.D, s.estado = False, 0.0, motivo

    def nuevo_paso(s):
        if s.activo and s.modo == "PID":
            s.paso = dict(t0=s.t, y0=None if math.isnan(s.y) else s.y, r=s.ref, t=[], y=[])

    def configurar(s, ref, Kp, Ki, Kd, modo, D_manual):
        """Cambiar las ganancias no hace saltar la salida, porque la integral ya incluye K_i."""
        cambio = (ref != s.ref) or (modo != s.modo)
        s.ref, s.D_manual = ref, D_manual
        s.pid.Kp, s.pid.Ki, s.pid.Kd = Kp, Ki, Kd
        if modo != s.modo:
            s.modo = modo
            if s.activo:
                s.pid.reiniciar(s.D)
                s.estado = "En control" if modo == "PID" else "Lazo abierto"
        if cambio:
            s.nuevo_paso()

    def revisar(s, t, y, crudo):
        """Reglas de seguridad propias de cada planta; devuelve el motivo de la falla o None."""
        return None

    def muestra(s, t, y, crudo):
        """Nueva medida: revisa la seguridad, calcula D y guarda el historial.
        Devuelve el motivo si una falla detuvo el lazo."""
        s.t, s.y, s.crudo = t, y, crudo
        falla = s.revisar(t, y, crudo)
        s.aviso = falla or ""
        detenido = None
        if falla and s.activo:
            s.detener("Falla")
            detenido = falla
        en_pid = s.activo and s.modo == "PID"
        if en_pid:
            s.D, s.e = s.pid.paso(s.ref, y)
        else:
            s.e = math.nan
            if s.activo:
                s.D = min(max(s.D_manual, 0.0), s.cfg.Dmax)
        for k, v in zip(("t", "r", "y", "D", "e"), (t, s.ref if en_pid else math.nan, y, s.D, s.e)):
            s.hist[k].append(v)
        if en_pid and s.paso is not None and len(s.paso["t"]) < s.MAX_PASO:
            if s.paso["y0"] is None:  # se inició antes de la primera medida
                s.paso["t0"], s.paso["y0"] = t, y
            s.paso["t"].append(t)
            s.paso["y"].append(y)
        return detenido

    def fila(s):
        p = s.pid
        return [f"{s.t:.3f}", s.modo, int(s.activo), f"{s.ref:g}", f"{s.y:.3f}", f"{s.e:.3f}", f"{s.D:.2f}",
                f"{p.Kp:g}", f"{p.Ki:g}", f"{p.Kd:g}", f"{s.crudo:g}"]


class LazoTermico(Lazo):
    def __init__(s, ventana):
        super().__init__(CFG_T, ventana)
        s.sat = None  # (t, T) al llegar a D_max
        s.T_ini = math.nan

    def iniciar(s):
        super().iniciar()
        s.T_ini = s.y

    def revisar(s, t, T, mv):
        if not VOUT_MIN <= mv <= VOUT_MAX:
            return f"V_out = {mv:.0f} mV, fuera de {VOUT_MIN:g}-{VOUT_MAX:g} mV (falla del sensor)"
        if T > T_MAX:
            return f"T = {T:.1f} °C, mayor que {T_MAX:g} °C"
        if s.activo and math.isnan(s.T_ini):  # se inició antes de la primera medida
            s.T_ini = T
        # Las caídas breves de D por la derivada no reinician la cuenta
        if s.activo and s.D >= DMAX_T - 0.5:
            if s.sat is None:
                s.sat = (t, T)
            elif t - s.sat[0] >= T_SAT:
                subio = T - s.sat[1]
                s.sat = (t, T)  # siguiente ventana de 60 s
                # Cerca del equilibrio con D_max la temperatura ya no sube: solo es falla si
                # nunca se calentó desde que se inició el lazo, o si se enfría con D_max.
                frio = T - s.T_ini < 2 * SUBIDA_MIN
                if subio < SUBIDA_MIN and frio:
                    return f"con D_max la temperatura subió {subio:.2f} °C en 60 s (¿LM35 suelto?)"
                if subio < -CAIDA_MAX:
                    return f"con D_max la temperatura bajó {-subio:.2f} °C en 60 s (¿LM35 suelto?)"
        else:
            s.sat = None
        return None


class LazoMotor(Lazo):
    def __init__(s, ventana):
        super().__init__(CFG_M, ventana)
        s.sin_cuentas = 0.0

    def revisar(s, t, rpm, cuentas):
        if s.activo and s.D > D_ALTO and cuentas <= 0:
            s.sin_cuentas += TS
        else:
            s.sin_cuentas = 0.0
        if s.sin_cuentas >= T_SIN_CUENTAS - 1e-9:
            s.sin_cuentas = 0.0
            return ("con D > 30 % no llegan cuentas positivas en 1 s "
                    "(eje bloqueado, encoder desconectado o canales A y B invertidos)")
        return None


# ---------------- Registro ----------------
class Registro:
    """Un CSV por lazo; 'guardar' los cierra y abre unos nuevos."""

    def __init__(s, carpeta, cfgs):
        s.carpeta, s.cfgs = Path(carpeta), cfgs
        s.lock = threading.Lock()
        s.arch = {}
        s.abrir()

    def abrir(s):
        s.carpeta.mkdir(parents=True, exist_ok=True)
        sello = datetime.now().strftime("%Y%m%d_%H%M%S")
        k = 1
        while any((s.carpeta / f"{sello}{'' if k == 1 else f'_{k}'}_{c.clave}.csv").exists() for c in s.cfgs):
            k += 1
        s.prefijo = s.carpeta / (sello if k == 1 else f"{sello}_{k}")
        for c in s.cfgs:
            ruta = Path(f"{s.prefijo}_{c.clave}.csv")
            f = open(ruta, "w", newline="", encoding="utf-8")
            w = csv.writer(f)
            u = "C" if c.unidad == "°C" else c.unidad
            w.writerow(["t_s", "modo", "activo", f"referencia_{u}", f"medida_{u}", f"error_{u}", "D_pct",
                        "Kp", "Ki", "Kd", c.crudo])
            s.arch[c.clave] = [f, w, ruta, 0]

    def fila(s, clave, valores):
        with s.lock:
            a = s.arch[clave]
            if not a[0].closed:
                a[1].writerow(valores)
                a[3] += 1

    def vaciar(s):
        with s.lock:
            for a in s.arch.values():
                if not a[0].closed:
                    a[0].flush()

    def _cerrar(s):
        for a in s.arch.values():
            a[0].close()
        return [(a[2], a[3]) for a in s.arch.values()]

    def cerrar(s):
        with s.lock:
            return s._cerrar()

    def guardar(s):
        with s.lock:
            hechos = s._cerrar()
            s.abrir()
        return hechos


# ---------------- Comunicación ----------------
class Controlador(threading.Thread):
    """Lee las tramas, corre los dos lazos y responde D_T,D_M a cada trama."""

    def __init__(s, disp, lazoT, lazoM, registro, n_cuentas=N_CUENTAS, signo=1, lento=False):
        super().__init__(daemon=True)
        s.disp, s.T, s.M, s.reg = disp, lazoT, lazoM, registro
        s.n_cuentas, s.signo, s.lento = n_cuentas, signo, lento
        s.lock = threading.Lock()     # estado de los lazos
        s.wlock = threading.Lock()    # escritura en el puerto
        s.eventos = queue.Queue()     # ("info" | "aviso" | "falla", texto) para la interfaz
        s.vivo, s.conectado = True, True
        s.mv = []
        s.t0, s.t_ult = None, -TS
        s.ultima = time.monotonic()
        s.tramas = 0

    def enviar(s, texto):
        with s.wlock:
            try:
                s.disp.write(texto.encode())
            except OSError:
                s.conectado = False

    def run(s):
        while s.vivo:
            try:
                linea = s.disp.readline()
            except OSError as ex:  # incluye serial.SerialException
                with s.lock:
                    s.T.detener("Sin conexión")
                    s.M.detener("Sin conexión")
                s.conectado = False
                s.eventos.put(("falla", f"Se perdió la conexión con el ESP32: {ex}"))
                return
            if not s.vivo:
                break
            txt = linea.decode(errors="ignore").strip()
            if not txt:
                if time.monotonic() - s.ultima > 3:
                    s.eventos.put(("aviso", "No llegan tramas: ¿firmware cargado? ¿puerto correcto? "
                                            "¿monitor serial cerrado?"))
                    s.ultima = time.monotonic()
                continue
            if txt.startswith("#"):
                if s.lento and "lista" in txt:  # el ESP32 se reinició y volvió al decaimiento rápido
                    s.enviar("l\n")
                s.eventos.put(("info", "ESP32: " + txt.lstrip("# ")))
                continue
            partes = txt.split(",")
            try:
                t_ms, mv, c = int(partes[0]), float(partes[1]), int(partes[2])
            except (ValueError, IndexError):
                continue
            s.ultima = time.monotonic()
            s.procesar(t_ms / 1000.0, mv, c)

    def procesar(s, t_abs, mv, c):
        if s.t0 is None or t_abs - s.t0 < s.t_ult:  # primera trama, o el ESP32 se reinició
            s.t0 = t_abs - s.t_ult - TS
        t = t_abs - s.t0
        s.t_ult = t
        s.tramas += 1
        rpm = s.signo * c / s.n_cuentas * 60.0 / TS
        fallas = []
        with s.lock:
            f = s.M.muestra(t, rpm, s.signo * c)
            if f:
                fallas.append(f"Motor: {f}")
            s.reg.fila("motor", s.M.fila())
            s.mv.append(mv)
            if len(s.mv) == TRAMAS_T:
                mv_m = sum(s.mv) / TRAMAS_T
                s.mv.clear()
                f = s.T.muestra(t, mv_m / MV_POR_C, mv_m)
                if f:
                    fallas.append(f"Temperatura: {f}")
                s.reg.fila("temperatura", s.T.fila())
                s.reg.vaciar()
            dT, dM = s.T.D, s.M.D
        s.enviar(f"{dT:.2f},{dM:.2f}\n")
        for f in fallas:
            s.eventos.put(("falla", f))

    def iniciar(s, lazo):
        with s.lock:
            lazo.iniciar()

    def parar(s, lazo, motivo="Detenido"):
        with s.lock:
            lazo.detener(motivo)
            dT, dM = s.T.D, s.M.D
        s.enviar(f"{dT:.2f},{dM:.2f}\n")

    def emergencia(s):
        with s.lock:
            s.T.detener("EMERGENCIA")
            s.M.detener("EMERGENCIA")
        s.enviar("0,0\n")

    def cerrar(s):
        s.vivo = False
        s.emergencia()
        s.join(timeout=2)
        s.disp.close()


def abrir_puerto(puerto, baud):
    import serial

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = puerto, baud, 1.0
    ser.dtr = ser.rts = False  # evita reiniciar el ESP32 al abrir el puerto
    ser.open()
    ser.reset_input_buffer()
    return ser


class ESP32Simulado:
    """Mismo protocolo que src/main.cpp. La planta térmica es la medida el 12/11 (K = 0.374 °C/%,
    tau = 300 s, retardo de 12 s) con ruido de 0.03 °C en la muestra de 1 s; la del motor, la supuesta en la Tabla 7:
    y motor de 750 RPM con zona muerta de 10 %, tau = 20 ms y la cuantización del encoder.
    x > 1 acelera el tiempo. Cada trama espera la respuesta, como el ESP32 real, que la
    recibe en pocos ms; el watchdog sigue contando 0.5 s de tiempo real."""
    TAMB, RTH, CTH, THETA_T = 40.4, 15.6, 19.3, 12.0  # °C (lectura sin calentar), K/W, J/K, s: RTH·P_R100/100 = K, RTH·CTH = tau
    KM, D0, TAU_M = 750 / 90, 10.0, 0.02              # RPM/%, %, s

    def __init__(s, x=1.0, semilla=None):
        s.x = x
        s.rng = np.random.default_rng(semilla)
        s.cola = queue.Queue()
        s.lock = threading.Lock()
        s.dT = s.dM = 0.0
        s.t, s.t_cmd = 0.0, None
        s.T = s.TAMB
        s.retardo = deque([s.TAMB] * int(s.THETA_T / TS), maxlen=int(s.THETA_T / TS))
        s.w = s.pos = 0.0
        s.vivo = True
        s.respuesta = threading.Event()
        s.cola.put(b"# ESP32 simulado con las plantas supuestas del preinforme\n")
        threading.Thread(target=s._correr, daemon=True).start()

    def _correr(s):
        prox = time.monotonic()
        while s.vivo:
            prox += TS / s.x
            espera = prox - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                prox = time.monotonic()  # no recupera el tiempo perdido de golpe
            s.respuesta.clear()
            s._paso()
            s.respuesta.wait(0.5)

    def _paso(s):
        with s.lock:
            if s.t_cmd is not None and time.monotonic() - s.t_cmd > 0.5:
                s.dT = s.dM = 0.0
                s.t_cmd = None
                s.cola.put(b"# watchdog: sin comandos en 0.5 s, PWM en 0\n")
            dT, dM = s.dT, s.dM
        s.T += TS * ((s.TAMB - s.T) / (s.RTH * s.CTH) + dT / 100 * P_R100 / s.CTH)
        s.retardo.append(s.T)
        mv = s.retardo[0] * MV_POR_C + s.rng.normal(0, 0.3 * math.sqrt(TRAMAS_T))
        objetivo = s.KM * max(0.0, dM - s.D0)
        pos0 = s.pos
        for _ in range(10):
            s.w += TS / 10 * (objetivo - s.w) / s.TAU_M
            s.pos += max(s.w * (1 + s.rng.normal(0, 0.01)), 0) / 60 * N_CUENTAS * TS / 10
        s.t += TS
        cuentas = math.floor(s.pos) - math.floor(pos0)
        s.cola.put(f"{round(s.t * 1000)},{mv:.1f},{cuentas}\n".encode())

    def readline(s):
        try:
            return s.cola.get(timeout=1.0)
        except queue.Empty:
            return b""

    def write(s, datos):
        for linea in datos.decode().splitlines():
            try:
                dT, dM = (float(v) for v in linea.split(","))
            except ValueError:
                continue
            with s.lock:
                s.dT, s.dM = min(max(dT, 0.0), DMAX_T), min(max(dM, 0.0), 100.0)
                s.t_cmd = time.monotonic()
            s.respuesta.set()

    def close(s):
        s.vivo = False


# ---------------- Puesta a punto: cuentas por vuelta ----------------
def contar(disp, n_cuentas):
    print("Gire a mano el eje de salida un número entero de vueltas (marque una referencia en el eje).")
    print("Ctrl+C para terminar.")
    total, t_imp = 0, 0.0
    try:
        while True:
            txt = disp.readline().decode(errors="ignore").strip()
            if not txt or txt.startswith("#"):
                continue
            try:
                total += int(txt.split(",")[2])
            except (ValueError, IndexError):
                continue
            disp.write(b"0,0\n")
            if time.monotonic() - t_imp > 0.3:
                print(f"\rCuentas: {total:7d}   ({total / n_cuentas:6.2f} vueltas con {n_cuentas:g} cuentas/vuelta)",
                      end="", flush=True)
                t_imp = time.monotonic()
    except KeyboardInterrupt:
        pass
    disp.close()
    if total == 0:
        print("\nNo llegaron cuentas: revise el encoder (negro a 3.3 V, azul a GND, amarillo a GPIO18, verde a GPIO19).")
        return
    try:
        vueltas = float(input("\n¿Cuántas vueltas dio el eje de salida? "))
    except (ValueError, EOFError, KeyboardInterrupt):
        return
    if vueltas <= 0:
        return
    npv = abs(total) / vueltas
    print(f"N_pulsos/vuelta = {npv:.1f} cuentas  ->  reducción de {npv / 28:.1f}:1 (4 flancos x 7 pulsos)")
    print(f"Use: python control_pid.py ... --cuentas-vuelta {npv:.0f}")


def probar(disp, dT, dM, n_cuentas):
    """Mantiene D_T y D_M fijos (reenviándolos antes del watchdog) para medir con el multímetro."""
    dT = min(max(dT, 0.0), CFG_T.Dmax)
    dM = min(max(dM, 0.0), 100.0)
    print(f"D_T = {dT:g} %  y  D_M = {dM:g} % mientras corra esto. Ctrl+C pone los dos en 0.")
    print(f"Promedio esperado con el multímetro en DC: GPIO25 = {3.3 * dT / 100:.2f} V, "
          f"GPIO26 = {3.3 * dM / 100:.2f} V")
    cmd, t_imp, cuentas = f"{dT:.2f},{dM:.2f}\n".encode(), 0.0, 0
    try:
        while True:
            disp.write(cmd)
            txt = disp.readline().decode(errors="ignore").strip()
            if txt.startswith("#"):
                print("\n" + txt)
                continue
            try:
                _, mv, c = txt.split(",")
                cuentas += int(c)
            except ValueError:
                continue
            if time.monotonic() - t_imp > 0.5:
                rpm = cuentas / n_cuentas * 60 / (time.monotonic() - t_imp) if t_imp else 0.0
                print(f"\rLM35: {float(mv):6.1f} mV ({float(mv) / MV_POR_C:5.1f} °C)   motor: {rpm:6.0f} RPM ",
                      end="", flush=True)
                t_imp, cuentas = time.monotonic(), 0
    except KeyboardInterrupt:
        pass
    disp.write(b"0,0\n")
    disp.close()
    print()


# ---------------- Interfaz ----------------
VERDE, VERDE2, ROJO, FONDO = "#4A7729", "#94B43B", "#A61C2F", "#f4f4f1"
C1, INK, INK2, GRID = "#2a78d6", "#0b0b0b", "#52514e", "#e4e3df"


class Interfaz:
    def __init__(s, ctrl, origen, ventanas, decaimiento):
        import tkinter as tk
        import tkinter.font as tkfont
        from tkinter import ttk, messagebox
        import matplotlib
        matplotlib.use("TkAgg")
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

        s.tk, s.ttk, s.mb = tk, ttk, messagebox
        s.c, s.origen, s.ventanas, s.decaimiento = ctrl, origen, ventanas, decaimiento
        s.lazos = {"temperatura": ctrl.T, "motor": ctrl.M}
        s.tramas_dib = -1

        s.raiz = tk.Tk()
        s.raiz.title("Control PID - Temperatura y velocidad")
        s.raiz.configure(bg=FONDO)
        # En pantallas HiDPI la fuente sale más grande que lo que Tk supone; la ventana y
        # el dpi de las gráficas siguen al tamaño real de la letra (17 px por línea a 96 dpi).
        escala = max(1.0, tkfont.nametofont("TkDefaultFont").metrics("linespace") / 17)
        ancho, alto = s.raiz.winfo_screenwidth(), s.raiz.winfo_screenheight()
        w, h = min(int(1500 * escala), int(0.95 * ancho)), min(int(900 * escala), int(0.88 * alto))
        s.raiz.geometry(f"{w}x{h}+{(ancho - w) // 2}+{(alto - h) // 3}")
        s.raiz.minsize(min(int(1100 * escala), w), min(int(680 * escala), h))
        s.raiz.protocol("WM_DELETE_WINDOW", s.cerrar)
        s.raiz.bind("<Escape>", lambda ev: s.emergencia())
        est = ttk.Style()
        est.theme_use("clam")
        for w in ("TFrame", "TLabel", "TLabelframe", "TLabelframe.Label", "TRadiobutton"):
            est.configure(w, background=FONDO)
        est.configure("TLabelframe.Label", font=("TkDefaultFont", 10, "bold"), foreground="#4D5156")
        est.configure("TRadiobutton", indicatorsize=round(11 * escala), indicatormargin=round(3 * escala))
        est.configure("Sec.TLabel", font=("TkDefaultFont", 9, "bold"), foreground=VERDE)
        est.configure("Nom.TLabel", foreground=INK2)
        est.configure("Falla.TLabel", foreground=ROJO, font=("TkDefaultFont", 9, "bold"))

        # Encabezado
        enc = tk.Frame(s.raiz, bg=VERDE)
        enc.pack(fill="x")
        tk.Label(enc, text="Control PID - Temperatura y velocidad", bg=VERDE, fg="white",
                 font=("TkDefaultFont", 13, "bold")).pack(side="left", padx=10, pady=6)
        s.lbl_enc = tk.Label(enc, text="", bg=VERDE, fg="white")
        s.lbl_enc.pack(side="right", padx=10)
        s.lbl_barra = tk.Label(s.raiz, text="", bg="#e8e7e2", fg=INK, anchor="w", padx=8)
        s.lbl_barra.pack(side="bottom", fill="x")

        cuerpo = ttk.Frame(s.raiz)
        cuerpo.pack(fill="both", expand=True)
        izq = ttk.Frame(cuerpo, padding=(8, 8, 4, 8))
        izq.pack(side="left", fill="y")
        s.der = ttk.Frame(cuerpo, padding=(4, 8, 8, 8))
        s.der.pack(side="right", fill="y")
        centro = ttk.Frame(cuerpo)
        centro.pack(side="left", fill="both", expand=True)

        # Selector del sistema
        sel = ttk.LabelFrame(izq, text="Sistema a controlar", padding=6)
        sel.pack(fill="x")
        s.sistema = tk.StringVar(value="temperatura")
        for clave, txt in (("temperatura", "Temperatura"), ("motor", "Motor")):
            ttk.Radiobutton(sel, text=txt, value=clave, variable=s.sistema,
                            command=s.mostrar_lista).pack(anchor="w")
        ttk.Label(sel, text="Cada lazo inicia y para por separado", style="Nom.TLabel",
                  font=("TkDefaultFont", 8)).pack(anchor="w", pady=(2, 0))

        s.campos, s.modos = {}, {}
        s.panel(izq, ctrl.T)
        s.panel(izq, ctrl.M)

        bot = ttk.Frame(izq)
        bot.pack(fill="x", pady=(10, 0))
        tk.Button(bot, text="EMERGENCIA (Esc)", bg=ROJO, fg="white", activebackground="#7d1523",
                  activeforeground="white", font=("TkDefaultFont", 10, "bold"), height=2,
                  command=s.emergencia).pack(fill="x")
        ttk.Button(bot, text="Guardar CSV", command=s.guardar).pack(fill="x", pady=(6, 0))

        # Gráficas: la columna izquierda es la temperatura y la derecha el motor
        matplotlib.rcParams.update({
            "font.size": 8.5, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .6,
            "axes.edgecolor": "#9a9993", "axes.linewidth": .6, "xtick.color": INK2, "ytick.color": INK2,
            "axes.labelcolor": INK, "axes.spines.top": False, "axes.spines.right": False,
            "legend.frameon": False, "axes.titlesize": 9, "axes.titlelocation": "left"})
        s.fig = Figure(figsize=(8, 6), dpi=100 * escala, layout="constrained", facecolor=FONDO)
        ax = s.fig.subplots(3, 2, sharex="col")
        s.ejes, s.lineas = {}, {}
        for col, (clave, u, que) in enumerate((("temperatura", "°C", "Temperatura"), ("motor", "RPM", "Velocidad"))):
            a0, a1, a2 = ax[:, col]
            a0.set_title(f"{que} y objetivo ({u})")
            a1.set_title("PWM de la resistencia (%)" if col == 0 else "PWM del motor (%)")
            a2.set_title(f"Error de {que.lower()} ({u})")
            a2.set_xlabel("t (s)")
            a1.set_ylim(-1, (DMAX_T if col == 0 else 100) + 2)
            a2.axhline(0, color="#9a9993", lw=.6)
            s.lineas[clave] = dict(
                y=a0.plot([], [], color=C1, lw=1.4, label="Medida")[0],
                r=a0.plot([], [], color=INK, ls="--", lw=.9, label="Objetivo")[0],
                D=a1.plot([], [], color=C1, lw=1.2, drawstyle="steps-post")[0],
                e=a2.plot([], [], color=C1, lw=1.2)[0])
            a0.legend(loc="lower right", fontsize=7.5)
            s.ejes[clave] = (a0, a1, a2)
        # Encima de cada columna: ventana de tiempo, pausa y desplazamiento por el historial
        s.vista, s.ult = {}, {}
        controles = ttk.Frame(centro, padding=(4, 4, 4, 0))
        controles.pack(fill="x")
        for clave, txt in (("temperatura", "Temperatura"), ("motor", "Velocidad")):
            fr = ttk.Frame(controles)
            fr.pack(side="left", fill="x", expand=True, padx=(0, 12))
            opciones = dict(VENTANAS[clave])
            ini = s.ventanas[clave]
            if ini not in opciones.values():
                opciones[f"{ini:g} s"] = ini
            opciones["Todo"] = math.inf
            nombre = next(k for k, v in opciones.items() if v == ini)
            ttk.Label(fr, text=f"{txt}:", style="Sec.TLabel").pack(side="left")
            cb = ttk.Combobox(fr, values=list(opciones), state="readonly", width=7)
            cb.set(nombre)
            cb.pack(side="left", padx=4)
            boton = ttk.Button(fr, text="Pausar", width=8)
            boton.pack(side="left")
            pos = tk.DoubleVar(value=0.0)  # con la barra deshabilitada, set() no la mueve; la variable sí
            barra = ttk.Scale(fr, orient="horizontal", from_=0, to=1, variable=pos)
            barra.pack(side="left", fill="x", expand=True, padx=(6, 0))
            barra.state(["disabled"])
            s.vista[clave] = dict(ventana=ini, pausa=False, fin=0.0, opciones=opciones, boton=boton, barra=barra,
                                  pos=pos)
            cb.bind("<<ComboboxSelected>>", lambda ev, c=clave, w=cb: s.cambiar_ventana(c, w.get()))
            boton.configure(command=lambda c=clave: s.pausar(c))
            barra.configure(command=lambda val, c=clave: s.desplazar(c, float(val)))
        s.canvas = FigureCanvasTkAgg(s.fig, master=centro)
        s.canvas.get_tk_widget().pack(fill="both", expand=True)

        # Lista numérica del sistema seleccionado
        s.listas = {}
        s.marco_lista = ttk.LabelFrame(s.der, text="", padding=8)
        s.marco_lista.pack(fill="y", expand=True)
        s.crear_lista("temperatura", [
            ("Medición", [("y", "T medida"), ("r", "T objetivo"), ("e", "Error"), ("crudo", "V del LM35")]),
            ("Actuación", [("D", "PWM"), ("I", "Corriente prom."), ("P", "Potencia en R"), ("V", "Voltaje en R")]),
            ("Respuesta", [("tr", "T. de subida"), ("ts", "T. establecim."), ("Mp", "Sobreimpulso"),
                           ("ess", "Error estac.")]),
            ("Control", [("Kp", "Kp"), ("Ki", "Ki"), ("Kd", "Kd"), ("Ts", "Período Ts"), ("modo", "Modo"),
                         ("estado", "Estado")])])
        s.crear_lista("motor", [
            ("Medición", [("y", "Velocidad"), ("r", "Objetivo"), ("e", "Error"), ("crudo", "Cuentas (50 ms)")]),
            ("Actuación", [("D", "PWM"), ("V", "Voltaje prom."), ("dec", "Decaimiento")]),
            ("Respuesta", [("tr", "T. de subida"), ("ts", "T. establecim."), ("Mp", "Sobreimpulso"),
                           ("ess", "Error estac.")]),
            ("Control", [("Kp", "Kp"), ("Ki", "Ki"), ("Kd", "Kd"), ("Ts", "Período Ts"), ("modo", "Modo"),
                         ("estado", "Estado")])])
        s.lbl_aviso = ttk.Label(s.marco_lista, text="", style="Falla.TLabel", wraplength=230, justify="left")
        s.lbl_aviso.pack(side="bottom", fill="x", pady=(8, 0))
        s.mostrar_lista()
        s.barra(f"Listo. Datos en {ctrl.reg.prefijo}_*.csv")

    # ---- Paneles de cada lazo
    def panel(s, padre, lazo):
        tk, ttk = s.tk, s.ttk
        cfg = lazo.cfg
        u = cfg.unidad
        f = ttk.LabelFrame(padre, text=cfg.titulo, padding=6)
        f.pack(fill="x", pady=(10, 0))
        lo, hi, _ = cfg.ref
        filas = [("ref", f"Ref. ({lo:g}-{hi:g} {u})", lazo.ref),
                 ("Kp", f"Kp (%/{u})", lazo.pid.Kp),
                 ("Ki", f"Ki (%/({u}·s))", lazo.pid.Ki),
                 ("Kd", f"Kd (%·s/{u})", lazo.pid.Kd),
                 ("D", f"D lazo abierto (0-{cfg.Dmax:g} %)", 0.0)]
        campos = {}
        for i, (k, txt, v) in enumerate(filas):
            ttk.Label(f, text=txt).grid(row=i, column=0, sticky="w", pady=1)
            var = tk.StringVar(value=f"{v:g}")
            caja = ttk.Frame(f)
            caja.grid(row=i, column=1, columnspan=2, sticky="e", pady=1)
            e = ttk.Entry(caja, textvariable=var, width=9, justify="right")
            e.bind("<Return>", lambda ev, l=lazo: s.aplicar(l))
            if k == "ref":  # - y + mueven la referencia un paso y la aplican
                for signo, txt_b in ((-1, "−"), (1, "+")):
                    tk.Button(caja, text=txt_b, width=2, font=("TkDefaultFont", 10, "bold"), pady=0,
                              command=lambda sg=signo: s.mover_ref(lazo, sg)).pack(
                        side="left" if signo < 0 else "right", padx=1)
            e.pack(side="left")
            campos[k] = var
        modo = tk.StringVar(value=lazo.modo)
        mf = ttk.Frame(f)
        mf.grid(row=len(filas), column=0, columnspan=3, sticky="w", pady=(3, 3))
        for m in ("PID", "Lazo abierto"):
            ttk.Radiobutton(mf, text=m, value=m, variable=modo, command=lambda l=lazo: s.aplicar(l)).pack(
                side="left", padx=(0, 8))
        r = len(filas) + 1
        tk.Button(f, text="Iniciar", bg=VERDE2, activebackground=VERDE, font=("TkDefaultFont", 9, "bold"),
                  width=7, command=lambda: s.iniciar(lazo)).grid(row=r, column=0, sticky="w")
        ttk.Button(f, text="Parar", width=6, command=lambda: s.c.parar(lazo)).grid(row=r, column=1)
        ttk.Button(f, text="Aplicar", width=7, command=lambda: s.aplicar(lazo)).grid(row=r, column=2, sticky="e")
        f.columnconfigure(0, weight=1)
        s.campos[cfg.clave], s.modos[cfg.clave] = campos, modo

    def leer(s, lazo):
        """Valida los campos del panel; None si alguno está mal."""
        cfg, campos = lazo.cfg, s.campos[lazo.cfg.clave]
        try:
            v = {k: float(var.get().replace(",", ".")) for k, var in campos.items()}
        except ValueError:
            s.mb.showerror(cfg.titulo, "Los campos deben ser números.")
            return None
        lo, hi, _ = cfg.ref
        if not lo <= v["ref"] <= hi:
            s.mb.showerror(cfg.titulo, f"La referencia debe estar entre {lo:g} y {hi:g} {cfg.unidad}.")
            return None
        if min(v["Kp"], v["Ki"], v["Kd"]) < 0:
            s.mb.showerror(cfg.titulo, "Las ganancias no pueden ser negativas.")
            return None
        if not 0 <= v["D"] <= cfg.Dmax:
            s.mb.showerror(cfg.titulo, f"D en lazo abierto debe estar entre 0 y {cfg.Dmax:g} %.")
            return None
        return v

    def aplicar(s, lazo):
        v = s.leer(lazo)
        if v is None:
            return False
        with s.c.lock:
            lazo.configurar(v["ref"], v["Kp"], v["Ki"], v["Kd"], s.modos[lazo.cfg.clave].get(), v["D"])
        return True

    def mover_ref(s, lazo, signo):
        cfg, var = lazo.cfg, s.campos[lazo.cfg.clave]["ref"]
        lo, hi, _ = cfg.ref
        try:
            v = float(var.get().replace(",", "."))
        except ValueError:
            v = lazo.ref
        v = min(max(round(v / cfg.paso + signo) * cfg.paso, lo), hi)
        var.set(f"{v:g}")
        if s.aplicar(lazo):
            s.barra(f"{cfg.titulo}: referencia {v:g} {cfg.unidad}")

    def iniciar(s, lazo):
        if s.aplicar(lazo):
            s.c.iniciar(lazo)
            s.barra(f"{lazo.cfg.titulo}: iniciado ({lazo.modo})")

    def emergencia(s):
        s.c.emergencia()
        s.barra("EMERGENCIA: los dos PWM en 0. Revise el montaje antes de volver a iniciar.", ROJO)

    def guardar(s):
        hechos = s.c.reg.guardar()
        txt = ", ".join(f"{r.name} ({n} filas)" for r, n in hechos)
        s.barra(f"Guardado: {txt}. El registro sigue en {s.c.reg.prefijo.name}_*.csv")

    def barra(s, txt, color=INK):
        s.lbl_barra.configure(text=txt, fg=color)

    # ---- Lista numérica
    def crear_lista(s, clave, secciones):
        ttk = s.ttk
        f = ttk.Frame(s.marco_lista)
        etq = {}
        for sec, filas in secciones:
            ttk.Label(f, text=sec, style="Sec.TLabel").pack(anchor="w", pady=(8, 0))
            s.tk.Frame(f, bg=VERDE2, height=1).pack(fill="x", pady=(0, 2))
            for k, nom in filas:
                fila = ttk.Frame(f)
                fila.pack(fill="x")
                ttk.Label(fila, text=nom, style="Nom.TLabel", width=15).pack(side="left")
                etq[k] = ttk.Label(fila, text="-", width=14, anchor="e")
                etq[k].pack(side="right")
        s.listas[clave] = (f, etq)

    def mostrar_lista(s):
        clave = s.sistema.get()
        for k, (f, _) in s.listas.items():
            f.pack_forget()
        s.listas[clave][0].pack(fill="x")
        s.marco_lista.configure(text=f"Sistema: {s.lazos[clave].cfg.titulo}")

    # ---- Refresco a 5 Hz
    def refrescar(s):
        while True:
            try:
                tipo, txt = s.c.eventos.get_nowait()
            except queue.Empty:
                break
            s.barra(txt, ROJO if tipo in ("falla", "aviso") else INK)
            if tipo == "falla":
                s.mb.showwarning("Lazo detenido", txt)
        datos = {}
        with s.c.lock:
            for clave, l in s.lazos.items():
                p = l.paso
                datos[clave] = dict(
                    h={k: list(v) for k, v in l.hist.items()}, y=l.y, ref=l.ref, crudo=l.crudo, D=l.D,
                    Kp=l.pid.Kp, Ki=l.pid.Ki, Kd=l.pid.Kd, modo=l.modo, activo=l.activo, estado=l.estado,
                    aviso=l.aviso, paso=None if p is None or p["y0"] is None else
                    (p["t0"], p["y0"], p["r"], list(p["t"]), list(p["y"])))
            tramas = s.c.tramas
        if tramas != s.tramas_dib:
            s.tramas_dib = tramas
            for clave, d in datos.items():
                s.ult[clave] = d["h"]
                s.dibujar(clave)
            s.canvas.draw_idle()
        for clave, d in datos.items():
            s.actualizar_lista(clave, d)
        sel = datos[s.sistema.get()]
        s.lbl_aviso.configure(text=f"Aviso: {sel['aviso']}" if sel["aviso"] else "")
        reg = f"Registro: {s.c.reg.prefijo.name}_*.csv"
        s.lbl_enc.configure(text=f"ESP32: {s.origen if s.c.conectado else 'DESCONECTADO'}   |   {reg}")
        s.raiz.after(200, s.refrescar)

    def dibujar(s, clave):
        h = s.ult.get(clave)
        if not h or not h["t"]:
            return
        ln, (a0, a1, a2), v = s.lineas[clave], s.ejes[clave], s.vista[clave]
        t = np.array(h["t"])
        W = v["ventana"]
        # En vivo la ventana termina en la última muestra; en pausa, donde quedó la barra
        t1 = min(v["fin"], t[-1]) if v["pausa"] else t[-1]
        if math.isinf(W):
            x0, x1 = t[0], max(t[-1], t[0] + 1.0)
        else:
            x0 = max(t[0] if v["pausa"] else 0.0, t1 - W)
            x1 = x0 + W
        i0 = max(int(np.searchsorted(t, x0)) - 1, 0)
        i1 = int(np.searchsorted(t, x1, side="right")) + 1
        datos = {k: np.array(h[k], dtype=float)[i0:i1] for k in ("y", "r", "D", "e")}
        for k, y in datos.items():
            ln[k].set_data(t[i0:i1], y)
        a0.set_xlim(x0, x1)
        minimo = 2.0 if clave == "temperatura" else 50.0
        s.escala(a0, [datos["y"], datos["r"]], minimo)
        s.escala(a2, [datos["e"], np.zeros(1)], minimo / 2)
        barra = v["barra"]
        barra.configure(from_=t[0], to=max(t[-1], t[0] + 1e-3))
        if not v["pausa"]:
            v["fin"] = t[-1]
            v["pos"].set(t[-1])

    def cambiar_ventana(s, clave, nombre):
        v = s.vista[clave]
        v["ventana"] = v["opciones"][nombre]
        s.dibujar(clave)
        s.canvas.draw_idle()

    def pausar(s, clave):
        v = s.vista[clave]
        v["pausa"] = not v["pausa"]
        v["boton"].configure(text="En vivo" if v["pausa"] else "Pausar")
        v["barra"].state(["!disabled"] if v["pausa"] else ["disabled"])
        if v["pausa"]:
            s.barra(f"Gráficas de {clave} en pausa: mueva la barra para recorrer el historial. "
                    "El control y el registro siguen.")
        s.dibujar(clave)
        s.canvas.draw_idle()

    def desplazar(s, clave, fin):
        v = s.vista[clave]
        if not v["pausa"]:  # en vivo la barra la mueve dibujar()
            return
        v["fin"] = fin
        s.dibujar(clave)
        s.canvas.draw_idle()

    @staticmethod
    def escala(a, series, minimo):
        v = np.concatenate([x[np.isfinite(x)] for x in series])
        if not len(v):
            return
        lo, hi = v.min(), v.max()
        if hi - lo < minimo:
            c = (hi + lo) / 2
            lo, hi = c - minimo / 2, c + minimo / 2
        m = 0.08 * (hi - lo)
        a.set_ylim(lo - m, hi + m)

    def actualizar_lista(s, clave, d):
        _, etq = s.listas[clave]
        termico = clave == "temperatura"
        u = "°C" if termico else "RPM"
        dec = 2 if termico else 0
        nan = math.nan

        def fmt(x, nd, unidad, signo=False):
            if x is None or not math.isfinite(x):
                return "-"
            return f"{x:{'+' if signo else ''}.{nd}f} {unidad}"

        pid = d["modo"] == "PID" and d["activo"]
        D = d["D"]
        val = {"y": fmt(d["y"], dec, u), "r": fmt(d["ref"], dec, u),
               "e": fmt(d["ref"] - d["y"] if pid else nan, dec, u, True),
               "crudo": fmt(d["crudo"], 1, "mV") if termico else fmt(d["crudo"], 0, ""),
               "D": fmt(D, 1, "%"),
               "Kp": f"{d['Kp']:g}", "Ki": f"{d['Ki']:g}", "Kd": f"{d['Kd']:g}",
               "Ts": "1.0 s" if termico else "50 ms", "modo": d["modo"], "estado": d["estado"]}
        if termico:
            val.update(I=fmt(D / 100 * I_R100, 1, "mA"), P=fmt(D / 100 * P_R100, 2, "W"),
                       V=fmt(D / 100 * V_R100, 2, "V"))
        else:
            val.update(V=fmt(D / 100 * VM, 2, "V"), dec=s.decaimiento)
        m = metricas(*d["paso"][3:], d["paso"][0], d["paso"][1], d["paso"][2], s.lazos[clave].cfg.banda) \
            if d["paso"] else dict(tr=nan, ts=nan, Mp=nan, ess=nan)
        nd_t = 0 if termico else 2
        val.update(tr=fmt(m["tr"], nd_t, "s"), ts=fmt(m["ts"], nd_t, "s"), Mp=fmt(m["Mp"], 1, "%"),
                   ess=fmt(m["ess"], dec if termico else 1, u))
        for k, v in val.items():
            etq[k].configure(text=v)
        falla = d["estado"] in ("Falla", "EMERGENCIA", "Sin conexión")
        etq["estado"].configure(style="Falla.TLabel" if falla else "TLabel")

    def cerrar(s):
        s.c.cerrar()
        hechos = s.c.reg.cerrar()
        print("Datos guardados en:", ", ".join(f"{r} ({n} filas)" for r, n in hechos))
        s.raiz.destroy()

    def correr(s):
        s.raiz.after(200, s.refrescar)
        s.raiz.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    fuente = ap.add_mutually_exclusive_group()
    fuente.add_argument("-p", "--puerto", default="/dev/ttyUSB0", help="en Windows es COM3, COM4, ...")
    fuente.add_argument("--simular", action="store_true", help="plantas supuestas del preinforme, sin hardware")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("--x", type=float, default=1.0, help="con --simular: factor de aceleración del tiempo")
    ap.add_argument("--contar", action="store_true",
                    help="solo cuenta el encoder, para obtener N_pulsos/vuelta girando el eje a mano")
    ap.add_argument("--probar", nargs=2, type=float, metavar=("D_T", "D_M"),
                    help="mantiene fijos D_T y D_M (en %%) para medir el montaje con el multímetro")
    ap.add_argument("--cuentas-vuelta", type=float, default=N_CUENTAS,
                    help=f"N_pulsos/vuelta del eje de salida (por defecto {N_CUENTAS} = 4 x 7 x 10)")
    ap.add_argument("--invertir-encoder", action="store_true",
                    help="cambia el signo de las cuentas, si A y B quedaron al revés")
    ap.add_argument("--decaimiento", choices=["rapido", "lento"], default="rapido",
                    help="lento: IN1 = 1 e IN2 = PWM invertido; requiere IN2 en GPIO27")
    ap.add_argument("--carpeta", default="datos", help="carpeta de los CSV")
    ap.add_argument("--ventana-t", type=float, default=600, help="ventana inicial de temperatura en las gráficas [s]")
    ap.add_argument("--ventana-m", type=float, default=10, help="ventana inicial de velocidad en las gráficas [s]")
    args = ap.parse_args()

    if args.simular:
        disp, origen = ESP32Simulado(args.x), f"simulado (x{args.x:g})"
    else:
        disp, origen = abrir_puerto(args.puerto, args.baud), f"conectado ({args.puerto})"
    if args.contar:
        contar(disp, args.cuentas_vuelta)
        return
    if args.probar:
        probar(disp, *args.probar, args.cuentas_vuelta)
        return
    if args.decaimiento == "lento":
        disp.write(b"l\n")
        print("Decaimiento lento: IN1 del DRV8833 en GPIO26 e IN2 en GPIO27. Con IN2 a GND el motor no se controla.")

    lazoT, lazoM = LazoTermico(max(HISTORIA_T, args.ventana_t)), LazoMotor(max(HISTORIA_M, args.ventana_m))
    reg = Registro(args.carpeta, (CFG_T, CFG_M))
    ctrl = Controlador(disp, lazoT, lazoM, reg, args.cuentas_vuelta, -1 if args.invertir_encoder else 1,
                       args.decaimiento == "lento")
    gui = Interfaz(ctrl, origen, {"temperatura": args.ventana_t, "motor": args.ventana_m},
                   "lento" if args.decaimiento == "lento" else "rápido")
    ctrl.start()
    gui.correr()


if __name__ == "__main__":
    main()
