"""
Practica 3 - Instrumentacion virtual: panel frontal del LED RGB.

Panel frontal en Python (tkinter + pyserial) para el ESP32.
Se comunica con el ESP32 por puerto serie (115200 8N1, lineas con '\n'):

    Panel -> ESP32 : L | H | P | T=<baja>,<alta> | ?
    ESP32 -> Panel : D,<modo>,<temp_C>,<hall_mV>,<hall_D0>,<rgb>   cada 200 ms
                     #...  respuestas y mensajes

MAQUINA DE ESTADOS DEL PANEL (misma idea que la Tarea 2: los callbacks de los
botones y el hilo del puerto solo encolan eventos; la FSM los atiende uno por
uno y cada transicion ejecuta su accion una vez, al entrar).

 +--------------+-----------------+--------------+-------------------------------+
 | Estado       | Evento          | Siguiente    | Accion                        |
 +--------------+-----------------+--------------+-------------------------------+
 | DESCONECTADO | CONECTAR        | ESPERA       | abrir puerto, enviar P        |
 | ESPERA       | INICIAR_LM35    | LM35         | enviar T=baja,alta y L        |
 | ESPERA       | INICIAR_HALL    | HALL         | enviar H                      |
 | LM35         | INICIAR_HALL    | HALL         | enviar H                      |
 | HALL         | INICIAR_LM35    | LM35         | enviar T=baja,alta y L        |
 | LM35 / HALL  | PAUSAR          | ESPERA       | enviar P                      |
 | ESPERA/LM35/ | DATO            | (el mismo)   | actualizar indicadores,       |
 | HALL         |                 |              | resincronizar si el ESP32 se  |
 |              |                 |              | reinicio                      |
 | ESPERA/LM35/ | REFERENCIAS     | (el mismo)   | validar y enviar T=baja,alta  |
 | HALL         |                 |              |                               |
 | ESPERA/LM35/ | SIN_DATOS       | ERROR        | avisar (no llegan tramas)     |
 | HALL         | FALLA_PUERTO    | ERROR        | cerrar puerto, avisar         |
 | ERROR        | DATO            | ESPERA       | volvieron los datos           |
 | ERROR        | CONECTAR        | ESPERA       | reabrir puerto                |
 | cualquiera   | DESCONECTAR     | DESCONECTADO | enviar P, cerrar puerto       |
 | otro par     | -               | (el mismo)   | se ignora (como EV_NONE)      |
 +--------------+-----------------+--------------+-------------------------------+

Uso:
    pip install pyserial
    python panel_rgb.py
En la lista de puertos aparece "SIMULADOR" para probar el panel sin el ESP32.
"""

import math
import queue
import random
import threading
import time
import tkinter as tk
from collections import deque
from dataclasses import dataclass
from enum import Enum, auto
from tkinter import ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # el panel abre igual, solo con el simulador
    serial = None
    list_ports = None

# Constantes
BAUDRATE = 115200
SIMULATOR_PORT = "SIMULADOR"
POLL_MS = 50  # periodo del lazo del panel
NO_DATA_TIMEOUT_S = 2.5  # sin tramas por este tiempo -> ERROR (el ESP32 tarda ~1 s en arrancar)
RESYNC_PERIOD_S = 1.0  # minimo entre reenvios de modo
HISTORY_LEN = 150  # 150 tramas x 200 ms = 30 s de grafica
HALL_FULL_SCALE_MV = 3300
TEMP_MIN_C, TEMP_MAX_C = 0.0, 100.0

# Colores (bits del campo rgb de la trama)
BIT_RED, BIT_GREEN, BIT_BLUE = 4, 2, 1
LINK_LOST = object()  # marca que pone el hilo lector cuando se cae el puerto

MODE_PAUSE, MODE_LM35, MODE_HALL = 0, 1, 2
MODE_NAMES = {MODE_PAUSE: "Pausa", MODE_LM35: "LM35", MODE_HALL: "Hall"}


@dataclass
class Frame:
    """Una trama D,<modo>,<temp>,<hall_mV>,<D0>,<rgb> del ESP32."""

    mode: int
    temp_c: float
    hall_mv: int
    hall_d0: int
    rgb: int

    @staticmethod
    def parse(line):
        parts = line.strip().split(",")
        if len(parts) != 6 or parts[0] != "D":
            return None
        try:
            return Frame(int(parts[1]), float(parts[2]), int(parts[3]),
                         int(parts[4]), int(parts[5]))
        except ValueError:
            return None


# ---------------------------------------------------------------------------
# Enlaces: puerto serie real y simulador (misma interfaz: lines, write, close)
# ---------------------------------------------------------------------------
class SerialLink:
    """Puerto serie con un hilo que deja cada linea recibida en una cola."""

    def __init__(self, port):
        if serial is None:
            raise RuntimeError("Falta pyserial: pip install pyserial")
        self.lines = queue.Queue()
        self._ser = serial.Serial()
        self._ser.port = port
        self._ser.baudrate = BAUDRATE
        self._ser.timeout = 0.1
        self._ser.dtr = False  # no reiniciar el ESP32 al abrir
        self._ser.rts = False
        self._ser.open()
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self):
        buffer = b""
        while self._running:
            try:
                buffer += self._ser.read(256)
            except Exception:  # cable desconectado, puerto tomado, etc.
                if self._running:
                    self.lines.put(LINK_LOST)
                return
            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    self.lines.put(text)

    def write(self, command):
        self._ser.write((command + "\n").encode("ascii"))

    def close(self):
        self._running = False
        try:
            self._ser.close()
        except Exception:
            pass


class SimulatedLink:
    """Imita al firmware: responde comandos y genera tramas cada 200 ms."""

    def __init__(self, _port=None):
        self.lines = queue.Queue()
        self._lock = threading.Lock()
        self._mode = MODE_PAUSE
        self._low, self._high = 25.0, 30.0
        self._running = True
        self._t0 = time.monotonic()
        threading.Thread(target=self._generator, daemon=True).start()
        self.lines.put("#Practica 3 - SIMULADOR")

    def _generator(self):
        while self._running:
            t = time.monotonic() - self._t0
            temp = 27.5 + 7.0 * math.sin(t / 6.0) + random.uniform(-0.2, 0.2)
            magnet = int((t % 6.0) > 3.0)  # imán cerca 3 s, lejos 3 s
            hall_mv = int((2600 if magnet else 1650) + random.uniform(-40, 40))
            with self._lock:
                mode, low, high = self._mode, self._low, self._high
            if mode == MODE_LM35:
                rgb = BIT_GREEN if temp < low else BIT_RED if temp > high else BIT_BLUE
            elif mode == MODE_HALL:
                rgb = BIT_GREEN if magnet else BIT_RED
            else:
                rgb = 0
            self.lines.put(f"D,{mode},{temp:.2f},{hall_mv},{magnet},{rgb}")
            time.sleep(0.2)

    def write(self, command):
        cmd = command.strip().upper()
        with self._lock:
            if cmd in ("L", "H", "P"):
                self._mode = {"L": MODE_LM35, "H": MODE_HALL, "P": MODE_PAUSE}[cmd]
                self.lines.put(f"#OK,MODO={MODE_NAMES[self._mode].upper()}")
            elif cmd.startswith(("T=", "TL=", "TH=")):
                if cmd.startswith("T="):
                    low, high = (float(v) for v in cmd[2:].split(","))
                else:
                    value = float(cmd[3:])
                    low = value if cmd[1] == "L" else self._low
                    high = value if cmd[1] == "H" else self._high
                if low >= high:
                    self.lines.put("#ERR,TL_DEBE_SER_MENOR_QUE_TH")
                else:
                    self._low, self._high = low, high
                    self.lines.put(f"#OK,TL={low:.1f},TH={high:.1f}")
            else:
                self.lines.put(f"#ERR,COMANDO_DESCONOCIDO={cmd}")

    def close(self):
        self._running = False


# ---------------------------------------------------------------------------
# Maquina de estados del panel
# ---------------------------------------------------------------------------
class State(Enum):
    DESCONECTADO = auto()
    ESPERA = auto()
    LM35 = auto()
    HALL = auto()
    ERROR = auto()


class Event(Enum):
    CONECTAR = auto()
    DESCONECTAR = auto()
    INICIAR_LM35 = auto()
    INICIAR_HALL = auto()
    PAUSAR = auto()
    DATO = auto()
    REFERENCIAS = auto()
    SIN_DATOS = auto()
    FALLA_PUERTO = auto()


ACTIVE_STATES = (State.ESPERA, State.LM35, State.HALL)


class PanelFSM:
    """Cola de eventos + tabla de transiciones (estado, evento) -> (siguiente, accion)."""

    def __init__(self, view):
        self.view = view
        self.state = State.DESCONECTADO
        self.link = None
        self.low_c, self.high_c = 25.0, 30.0
        self.last_frame_time = 0.0
        self._last_resync = 0.0
        self._events = deque()

        self.table = {
            (State.DESCONECTADO, Event.CONECTAR): (State.ESPERA, self._open_port),
            (State.ERROR, Event.CONECTAR): (State.ESPERA, self._open_port),
            (State.ERROR, Event.DATO): (State.ESPERA, self._show_frame),
            (State.ESPERA, Event.INICIAR_LM35): (State.LM35, self._start_lm35),
            (State.ESPERA, Event.INICIAR_HALL): (State.HALL, self._start_hall),
            (State.LM35, Event.INICIAR_HALL): (State.HALL, self._start_hall),
            (State.HALL, Event.INICIAR_LM35): (State.LM35, self._start_lm35),
            (State.LM35, Event.PAUSAR): (State.ESPERA, self._pause),
            (State.HALL, Event.PAUSAR): (State.ESPERA, self._pause),
        }
        for st in ACTIVE_STATES:
            self.table[(st, Event.DATO)] = (st, self._show_frame)
            self.table[(st, Event.REFERENCIAS)] = (st, self._apply_references)
            self.table[(st, Event.SIN_DATOS)] = (State.ERROR, self._no_data)
            self.table[(st, Event.FALLA_PUERTO)] = (State.ERROR, self._port_failed)
        for st in State:
            if st is not State.DESCONECTADO:
                self.table[(st, Event.DESCONECTAR)] = (State.DESCONECTADO, self._close_port)

    # cola de eventos
    def post(self, event, data=None):
        self._events.append((event, data))

    def run_pending(self):
        while self._events:
            event, data = self._events.popleft()
            self._dispatch(event, data)

    def _dispatch(self, event, data):
        entry = self.table.get((self.state, event))
        if entry is None:
            return  # par sin transicion: se ignora
        next_state, action = entry
        previous = self.state
        self.state = next_state  # la accion puede encolar otro evento (p.ej. FALLA_PUERTO)
        action(data)
        if self.state != previous:
            self.view.on_state_entry(self.state)

    # fuentes de eventos que se sondean (como TIM3->CNT en la Tarea 2)
    def poll_link(self):
        if self.link is None:
            return
        while True:
            try:
                item = self.link.lines.get_nowait()
            except queue.Empty:
                break
            if item is LINK_LOST:
                self.post(Event.FALLA_PUERTO)
                break
            frame = Frame.parse(item)
            if frame is not None:
                self.last_frame_time = time.monotonic()
                self.post(Event.DATO, frame)
            elif item.startswith("#"):
                self.view.show_message(item[1:], error=item.startswith("#ERR"))
        if self.state in ACTIVE_STATES and \
                time.monotonic() - self.last_frame_time > NO_DATA_TIMEOUT_S:
            self.post(Event.SIN_DATOS)

    # acciones
    def _send(self, command):
        try:
            self.link.write(command)
        except Exception:
            self.post(Event.FALLA_PUERTO)

    def _open_port(self, port):
        if self.link is not None:
            self.link.close()
            self.link = None
        try:
            self.link = SimulatedLink() if port == SIMULATOR_PORT else SerialLink(port)
        except Exception as exc:
            self.state = State.DESCONECTADO
            self.view.show_message(f"No se pudo abrir {port}: {exc}", error=True)
            return
        self.last_frame_time = time.monotonic()
        self._send("P")
        self.view.show_message(f"Conectado a {port}")

    def _close_port(self, _data):
        if self.link is not None:
            try:
                self.link.write("P")  # dejar el LED apagado
            except Exception:
                pass
            self.link.close()
            self.link = None
        self.view.clear_indicators()
        self.view.show_message("Desconectado")

    def _send_references(self):
        self._send(f"T={self.low_c:.1f},{self.high_c:.1f}")  # juntas: ninguna queda cruzada

    def _start_lm35(self, _data):
        self._send_references()
        self._send("L")

    def _start_hall(self, _data):
        self._send("H")

    def _pause(self, _data):
        self._send("P")

    def _apply_references(self, refs):
        low, high = refs
        if low >= high:
            self.view.show_message("La referencia baja debe ser menor que la alta", error=True)
            return
        self.low_c, self.high_c = low, high
        self._send_references()

    def _show_frame(self, frame):
        self.view.update_indicators(frame, self.low_c, self.high_c)
        # si el ESP32 se reinicio vuelve a pausa con referencias por defecto: resincronizar
        expected = {State.LM35: MODE_LM35, State.HALL: MODE_HALL}.get(self.state, MODE_PAUSE)
        now = time.monotonic()
        if frame.mode != expected and now - self._last_resync > RESYNC_PERIOD_S:
            self._last_resync = now
            if expected == MODE_LM35:
                self._start_lm35(None)
            elif expected == MODE_HALL:
                self._start_hall(None)
            else:
                self._pause(None)

    def _no_data(self, _data):
        self.view.show_message("No llegan datos del ESP32 (revisa cable / puerto)", error=True)

    def _port_failed(self, _data):
        if self.link is not None:
            self.link.close()
            self.link = None
        self.view.show_message("Se perdio el puerto serie", error=True)


# ---------------------------------------------------------------------------
# Indicadores graficos
# ---------------------------------------------------------------------------
class Led(tk.Canvas):
    """LED redondo con etiqueta."""

    def __init__(self, master, color_on, size=26, bg="#d9d9d9"):
        super().__init__(master, width=size, height=size, highlightthickness=0, bg=bg)
        self._on = color_on
        self._off = self._dim(color_on)
        self._dot = self.create_oval(2, 2, size - 2, size - 2, fill=self._off, outline="#333")

    @staticmethod
    def _dim(color):
        r, g, b = (int(color[i:i + 2], 16) // 4 for i in (1, 3, 5))
        return f"#{r:02x}{g:02x}{b:02x}"

    def set(self, on):
        self.itemconfig(self._dot, fill=self._on if on else self._off)

    def set_color(self, color):
        self.itemconfig(self._dot, fill=color)


class Thermometer(tk.Canvas):
    """Termometro vertical 0-100 C con marcas de las referencias."""

    def __init__(self, master, height=220, bg="#d9d9d9"):
        super().__init__(master, width=90, height=height, highlightthickness=0, bg=bg)
        self.h = height
        self.top, self.bottom = 12, height - 34
        x0, x1 = 40, 54
        self.create_rectangle(x0, self.top, x1, self.bottom, fill="white", outline="#555")
        self.create_oval(x0 - 9, self.bottom - 4, x1 + 9, self.bottom + 22, fill="#c62828", outline="#555")
        for t in range(0, 101, 20):
            y = self._y(t)
            self.create_line(x0 - 6, y, x0, y, fill="#333")
            self.create_text(x0 - 9, y, text=str(t), anchor="e", font=("Segoe UI", 8))
        self._fill = self.create_rectangle(x0 + 2, self.bottom, x1 - 2, self.bottom, fill="#c62828", width=0)
        self._low = self.create_line(x1, 0, x1 + 14, 0, fill="#1565c0", width=2)
        self._high = self.create_line(x1, 0, x1 + 14, 0, fill="#c62828", width=2)
        self._x0, self._x1 = x0, x1

    def _y(self, t):
        t = min(max(t, TEMP_MIN_C), TEMP_MAX_C)
        frac = (t - TEMP_MIN_C) / (TEMP_MAX_C - TEMP_MIN_C)
        return self.bottom - frac * (self.bottom - self.top)

    def set(self, temp, low, high):
        self.coords(self._fill, self._x0 + 2, self._y(temp), self._x1 - 2, self.bottom)
        for item, value in ((self._low, low), (self._high, high)):
            y = self._y(value)
            self.coords(item, self._x1, y, self._x1 + 14, y)


class BarGauge(tk.Canvas):
    """Barra horizontal para el voltaje del sensor Hall."""

    def __init__(self, master, full_scale, width=260, bg="#d9d9d9"):
        super().__init__(master, width=width, height=40, highlightthickness=0, bg=bg)
        self.full = full_scale
        self.w = width
        self.create_rectangle(4, 6, width - 4, 24, fill="white", outline="#555")
        self._bar = self.create_rectangle(5, 7, 5, 23, fill="#2e7d32", width=0)
        for mv in range(0, full_scale + 1, 1100):
            x = 4 + (width - 8) * mv / full_scale
            self.create_text(x, 33, text=f"{mv / 1000:.1f} V", font=("Segoe UI", 8))

    def set(self, value):
        frac = min(max(value / self.full, 0.0), 1.0)
        self.coords(self._bar, 5, 7, 5 + (self.w - 10) * frac, 23)


class TrendChart(tk.Canvas):
    """Grafica de los ultimos HISTORY_LEN valores con lineas de referencia opcionales."""

    def __init__(self, master, ymin, ymax, unit, color, width=420, height=170):
        super().__init__(master, width=width, height=height, highlightthickness=1,
                         highlightbackground="#888", bg="white")
        self.ymin, self.ymax, self.unit, self.color = ymin, ymax, unit, color
        self.w, self.h = width, height
        self.values = deque(maxlen=HISTORY_LEN)

    def push(self, value, refs=()):
        self.values.append(value)
        self._redraw(refs)

    def clear(self):
        self.values.clear()
        self.delete("all")

    def _y(self, v):
        frac = (v - self.ymin) / (self.ymax - self.ymin)
        return self.h - 18 - min(max(frac, 0.0), 1.0) * (self.h - 30)

    def _redraw(self, refs):
        self.delete("all")
        left = 40
        for i in range(5):
            v = self.ymin + (self.ymax - self.ymin) * i / 4
            y = self._y(v)
            self.create_line(left, y, self.w - 6, y, fill="#e0e0e0")
            self.create_text(left - 4, y, text=f"{v:g}", anchor="e", font=("Segoe UI", 8))
        self.create_text(left, self.h - 6, text=f"ultimos {HISTORY_LEN * 0.2:.0f} s [{self.unit}]",
                         anchor="w", font=("Segoe UI", 8), fill="#555")
        for value, color in refs:
            y = self._y(value)
            self.create_line(left, y, self.w - 6, y, fill=color, dash=(4, 3))
        if len(self.values) > 1:
            step = (self.w - 6 - left) / (HISTORY_LEN - 1)
            pts = []
            for i, v in enumerate(self.values):
                pts += [left + i * step, self._y(v)]
            self.create_line(*pts, fill=self.color, width=2)


# ---------------------------------------------------------------------------
# Ventana principal
# ---------------------------------------------------------------------------
class PanelApp(tk.Tk):
    BG = "#d9d9d9"

    def __init__(self):
        super().__init__()
        self.title("Practica 3 - Control LED RGB (LM35 / Hall)")
        self.configure(bg=self.BG)
        self.resizable(False, False)
        self.protocol("WM_DELETE_WINDOW", self._on_stop)

        style = ttk.Style(self)
        style.configure("TFrame", background=self.BG)
        style.configure("TLabel", background=self.BG)
        style.configure("TLabelframe", background=self.BG)
        style.configure("TLabelframe.Label", background=self.BG)
        style.configure("Big.TLabel", font=("Segoe UI", 16, "bold"), background=self.BG)
        style.configure("Stop.TButton", foreground="#c62828", font=("Segoe UI", 10, "bold"))

        self.fsm = PanelFSM(self)
        self._build_top()
        self._build_tabs()
        self._build_status()
        self.on_state_entry(self.fsm.state)
        self._refresh_ports()
        self.after(POLL_MS, self._tick)

    # construccion
    def _build_top(self):
        top = ttk.Frame(self, padding=(10, 8))
        top.pack(fill="x")
        ttk.Label(top, text="Puerto USB").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=16, state="readonly")
        self.port_box.grid(row=1, column=0, padx=(0, 4))
        self.refresh_btn = ttk.Button(top, text="↻", width=3, command=self._refresh_ports)
        self.refresh_btn.grid(row=1, column=1)
        self.connect_btn = ttk.Button(top, text="Conectar", command=self._on_connect)
        self.connect_btn.grid(row=1, column=2, padx=8)

        ttk.Label(top, text="Estado").grid(row=0, column=3, sticky="w", padx=(16, 0))
        self.state_lbl = ttk.Label(top, text="", font=("Segoe UI", 10, "bold"))
        self.state_lbl.grid(row=1, column=3, sticky="w", padx=(16, 0))

        ttk.Label(top, text="LED RGB").grid(row=0, column=4, padx=(24, 0))
        self.rgb_led = Led(top, "#ffffff", size=40, bg=self.BG)
        self.rgb_led.grid(row=1, column=4, padx=(24, 0))
        self.rgb_lbl = ttk.Label(top, text="apagado", width=9)
        self.rgb_lbl.grid(row=1, column=5, padx=4)

        ttk.Button(top, text="STOP", style="Stop.TButton", command=self._on_stop).grid(
            row=1, column=6, padx=(24, 0))

    def _build_tabs(self):
        self.tabs = ttk.Notebook(self)
        self.tabs.pack(padx=10, pady=4)
        self._build_hall_tab()
        self._build_temp_tab()

    def _build_hall_tab(self):
        tab = ttk.Frame(self.tabs, padding=10)
        self.tabs.add(tab, text="Sensor Hall")

        left = ttk.Frame(tab)
        left.grid(row=0, column=0, sticky="n", padx=(0, 16))
        ttk.Label(left, text="Voltaje del sensor (A0)").pack(anchor="w")
        self.hall_val = ttk.Label(left, text="-- mV", style="Big.TLabel")
        self.hall_val.pack(anchor="w")
        self.hall_gauge = BarGauge(left, HALL_FULL_SCALE_MV, bg=self.BG)
        self.hall_gauge.pack(anchor="w", pady=(2, 12))

        leds = ttk.Frame(left)
        leds.pack(anchor="w")
        self.led_field = Led(leds, "#43a047", bg=self.BG)
        self.led_field.grid(row=0, column=0, pady=3)
        ttk.Label(leds, text="Con campo magnetico").grid(row=0, column=1, sticky="w", padx=6)
        self.led_nofield = Led(leds, "#e53935", bg=self.BG)
        self.led_nofield.grid(row=1, column=0, pady=3)
        ttk.Label(leds, text="Sin campo magnetico").grid(row=1, column=1, sticky="w", padx=6)

        btns = ttk.Frame(left)
        btns.pack(anchor="w", pady=(16, 0))
        self.start_hall_btn = ttk.Button(btns, text="Iniciar Hall",
                                         command=lambda: self.fsm.post(Event.INICIAR_HALL))
        self.start_hall_btn.pack(side="left")
        self.pause_hall_btn = ttk.Button(btns, text="Pausar Hall",
                                         command=lambda: self.fsm.post(Event.PAUSAR))
        self.pause_hall_btn.pack(side="left", padx=6)

        self.hall_chart = TrendChart(tab, 0, HALL_FULL_SCALE_MV, "mV", "#2e7d32")
        self.hall_chart.grid(row=0, column=1)

    def _build_temp_tab(self):
        tab = ttk.Frame(self.tabs, padding=10)
        self.tabs.add(tab, text="Sensor de temperatura")

        left = ttk.Frame(tab)
        left.grid(row=0, column=0, sticky="n", padx=(0, 10))
        refs = ttk.LabelFrame(left, text="Referencias [C]", padding=6)
        refs.pack(anchor="w")
        self.low_var = tk.DoubleVar(value=self.fsm.low_c)
        self.high_var = tk.DoubleVar(value=self.fsm.high_c)
        ttk.Label(refs, text="Baja").grid(row=0, column=0, sticky="w")
        ttk.Spinbox(refs, from_=0, to=100, increment=0.5, width=7,
                    textvariable=self.low_var).grid(row=0, column=1, pady=2)
        ttk.Label(refs, text="Alta").grid(row=1, column=0, sticky="w")
        ttk.Spinbox(refs, from_=0, to=100, increment=0.5, width=7,
                    textvariable=self.high_var).grid(row=1, column=1, pady=2)
        self.apply_btn = ttk.Button(refs, text="Aplicar", command=self._on_apply_refs)
        self.apply_btn.grid(row=2, column=0, columnspan=2, pady=(4, 0))

        leds = ttk.Frame(left)
        leds.pack(anchor="w", pady=12)
        self.led_hot = Led(leds, "#e53935", bg=self.BG)
        self.led_amb = Led(leds, "#1e88e5", bg=self.BG)
        self.led_cold = Led(leds, "#43a047", bg=self.BG)
        for row, (led, name) in enumerate(((self.led_hot, "Caliente"),
                                           (self.led_amb, "Ambiente"),
                                           (self.led_cold, "Frio"))):
            led.grid(row=row, column=0, pady=3)
            ttk.Label(leds, text=name).grid(row=row, column=1, sticky="w", padx=6)

        btns = ttk.Frame(left)
        btns.pack(anchor="w")
        self.start_lm35_btn = ttk.Button(btns, text="Iniciar LM35",
                                         command=lambda: self.fsm.post(Event.INICIAR_LM35))
        self.start_lm35_btn.pack(side="left")
        self.pause_lm35_btn = ttk.Button(btns, text="Pausar LM35",
                                         command=lambda: self.fsm.post(Event.PAUSAR))
        self.pause_lm35_btn.pack(side="left", padx=6)

        mid = ttk.Frame(tab)
        mid.grid(row=0, column=1, sticky="n")
        self.temp_val = ttk.Label(mid, text="-- C", style="Big.TLabel")
        self.temp_val.pack()
        self.thermo = Thermometer(mid, bg=self.BG)
        self.thermo.pack()

        self.temp_chart = TrendChart(tab, TEMP_MIN_C, 50, "C", "#c62828", width=340)
        self.temp_chart.grid(row=0, column=2, padx=(10, 0))

    def _build_status(self):
        self.status = tk.Label(self, text="", anchor="w", bg="#bdbdbd", padx=8)
        self.status.pack(fill="x", side="bottom")

    # callbacks de la ventana (solo encolan eventos)
    def _refresh_ports(self):
        ports = [p.device for p in list_ports.comports()] if list_ports else []
        ports.append(SIMULATOR_PORT)
        self.port_box["values"] = ports
        if self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _on_connect(self):
        if self.fsm.state in (State.DESCONECTADO, State.ERROR) and self.fsm.link is None:
            self.fsm.post(Event.CONECTAR, self.port_var.get())
        else:
            self.fsm.post(Event.DESCONECTAR)

    def _on_apply_refs(self):
        try:
            refs = (float(self.low_var.get()), float(self.high_var.get()))
        except (tk.TclError, ValueError):
            self.show_message("Referencias invalidas", error=True)
            return
        self.fsm.post(Event.REFERENCIAS, refs)

    def _on_stop(self):
        self.fsm.post(Event.DESCONECTAR)
        self.fsm.run_pending()
        self.destroy()

    def _tick(self):
        self.fsm.poll_link()
        self.fsm.run_pending()
        self.after(POLL_MS, self._tick)

    # vista: lo que la FSM llama
    def on_state_entry(self, state):
        connected = state in ACTIVE_STATES
        self.state_lbl.config(text=state.name, foreground="#c62828" if state is State.ERROR else "#1b5e20"
                              if connected else "#555")
        self.connect_btn.config(text="Desconectar" if self.fsm.link is not None else "Conectar")
        self.port_box.config(state="disabled" if self.fsm.link is not None else "readonly")
        self.refresh_btn.config(state="disabled" if self.fsm.link is not None else "normal")
        self._enable(self.start_hall_btn, state in (State.ESPERA, State.LM35))
        self._enable(self.pause_hall_btn, state is State.HALL)
        self._enable(self.start_lm35_btn, state in (State.ESPERA, State.HALL))
        self._enable(self.pause_lm35_btn, state is State.LM35)
        self._enable(self.apply_btn, connected)
        if state is State.HALL:
            self.tabs.select(0)
        elif state is State.LM35:
            self.tabs.select(1)

    @staticmethod
    def _enable(button, on):
        button.config(state="normal" if on else "disabled")

    def update_indicators(self, frame, low, high):
        self.hall_val.config(text=f"{frame.hall_mv} mV")
        self.hall_gauge.set(frame.hall_mv)
        self.hall_chart.push(frame.hall_mv)
        self.led_field.set(frame.mode == MODE_HALL and frame.hall_d0 == 1)
        self.led_nofield.set(frame.mode == MODE_HALL and frame.hall_d0 == 0)

        self.temp_val.config(text=f"{frame.temp_c:.1f} C")
        self.thermo.set(frame.temp_c, low, high)
        self.temp_chart.push(frame.temp_c, refs=((low, "#1565c0"), (high, "#c62828")))
        in_lm35 = frame.mode == MODE_LM35
        self.led_hot.set(in_lm35 and frame.rgb == BIT_RED)
        self.led_amb.set(in_lm35 and frame.rgb == BIT_BLUE)
        self.led_cold.set(in_lm35 and frame.rgb == BIT_GREEN)

        r = 255 if frame.rgb & BIT_RED else 40
        g = 255 if frame.rgb & BIT_GREEN else 40
        b = 255 if frame.rgb & BIT_BLUE else 40
        self.rgb_led.set_color(f"#{r:02x}{g:02x}{b:02x}" if frame.rgb else "#3a3a3a")
        names = {0: "apagado", BIT_RED: "rojo", BIT_GREEN: "verde", BIT_BLUE: "azul"}
        self.rgb_lbl.config(text=names.get(frame.rgb, f"rgb={frame.rgb}"))

    def clear_indicators(self):
        self.hall_val.config(text="-- mV")
        self.temp_val.config(text="-- C")
        self.hall_gauge.set(0)
        self.thermo.set(TEMP_MIN_C, self.fsm.low_c, self.fsm.high_c)
        self.hall_chart.clear()
        self.temp_chart.clear()
        for led in (self.led_field, self.led_nofield, self.led_hot, self.led_amb, self.led_cold):
            led.set(False)
        self.rgb_led.set_color("#ffffff")
        self.rgb_lbl.config(text="apagado")

    def show_message(self, text, error=False):
        self.status.config(text=text, fg="#b71c1c" if error else "#1b1b1b")


if __name__ == "__main__":
    PanelApp().mainloop()
