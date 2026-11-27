# ESP32 Virtual Instrumentation

Coursework for **Instrumentación Virtual** (Universidad Nacional de Colombia, 2026‑2).
Each lab pairs an **ESP32 firmware** that handles the real‑time side (signal generation,
acquisition, PWM, pulse counting) with a **Python application on the PC** that acts as the
virtual instrument: front panel, processing, control and data logging. Before each lab, a
**pre‑report** designs and simulates the analog conditioning circuits.

| Folder | What it is |
|---|---|
| [`preinforme_1/`](preinforme_1) | Pre‑report 1: design and LTspice simulation of an infrared AM optical link |
| [`practica1_esp32/`](practica1_esp32) | Lab 1: AM photodetection, ESP32 transmitter and acquisition + Python demodulator |
| [`preinforme_2/`](preinforme_2) | Pre‑report 2: temperature and DC‑motor control hardware and PID simulation |
| [`practica2_esp32/`](practica2_esp32) | Lab 2: two PID loops (heater temperature and motor speed) run from a Python panel |
| [`practica3_FSM/`](practica3_FSM) | Lab 3: event‑driven state machines on the ESP32 and in a Tkinter panel (RGB LED, LM35, Hall sensor) |

Every lab folder has its own README (in Spanish) with wiring tables, build commands
and usage.

---

## Technology stack

| Layer | Tools |
|---|---|
| Microcontroller | ESP32‑WROOM‑32U (AZ‑Delivery DevKit V4), Arduino framework on ESP‑IDF |
| Firmware build | PlatformIO (multiple `env`s per project, `build_src_filter`) |
| PC software | Python 3: `pyserial`, NumPy, SciPy, Matplotlib (TkAgg), Tkinter/ttk, openpyxl |
| Circuit design | LTspice (batch runs through `wine`, netlists generated from Python), datasheet SPICE models (LM358, TIP120) |
| Documentation | LaTeX + BibTeX, Mermaid diagrams in the READMEs |

## Projects

### Pre‑report 1 + Lab 1: IR photodetection with AM ([`preinforme_1`](preinforme_1), [`practica1_esp32`](practica1_esp32))

An optical link that sends a **double‑sideband AM signal** (1 kHz carrier, 70 Hz message)
through an IR LED and recovers it with an LTR‑3208E phototransistor.

- **Analog design:** BJT emitter driver for the IR LED and a phototransistor conditioning
  stage with an LM358 plus an anti‑aliasing filter. Design equations, link budget, Bode and transient
  simulations in LTspice. `sim/gen_asc.py` builds the schematics and `sim/plots.py`
  turns the `.raw` results into the report figures.
- **Firmware:** signal synthesis on the **DAC** driven by a **hardware‑timer ISR**
  (`hw_timer_t`, `IRAM_ATTR`) and fixed‑rate sampling with the **ADC1 driver API**. A
  small serial command interpreter switches between AM, carrier only, DC and capture
  modes and sets the modulation index.
- **Python receiver:** captures over serial, computes the FFT spectrum (930 / 1000 /
  1070 Hz lines), does **envelope demodulation with the Hilbert transform** (SciPy), compares
  against the reference message and reports **Type‑A uncertainty (k = 2)** across repeated
  runs. A `--simular` mode reproduces the expected behavior from the pre‑report without
  hardware.

### Pre‑report 2 + Lab 2: PID temperature and speed control ([`preinforme_2`](preinforme_2), [`practica2_esp32`](practica2_esp32))

Two closed loops: a resistive heater measured with an **LM35**, and a geared **DC motor with
a quadrature encoder**.

- **Hardware:** TIP120 Darlington as a low‑side switch, DRV8833 H‑bridge, RC filtering of
  the LM35, all simulated in LTspice. `sim/pid_sim.py` simulates the loops with a
  first‑order‑plus‑dead‑time (FOPDT) plant.
- **Firmware as a thin I/O layer:** it only produces the PWM signals (**LEDC**, 15 Hz/13‑bit
  for the heater, 20 kHz/10‑bit for the motor) and reads the sensors (oversampled ADC, and
  the **PCNT peripheral** decoding the encoder in ×4 quadrature with a glitch filter). It
  streams `t,mV,counts` every 50 ms and has a **watchdog** that drops both PWMs to 0 if the
  PC stops sending duty cycles.
- **Python controller and front panel:** both PIDs run on the PC in a Tkinter/Matplotlib
  window (references, Kp/Ki/Kd editable live, open‑loop mode, emergency stop, six live
  plots with history scrolling). A serial **reader thread feeds a queue** to the GUI loop.
  Software interlocks cut the heater on over‑temperature, out‑of‑range sensor voltage or
  no thermal response, and cut the motor on a stalled encoder.
- **Identification and calibration:** `analizar.py` fits K, τ and θ from step tests (two‑point
  method) and proposes **SIMC tuning**. `calibracion.py` builds an Excel workbook with the
  static and dynamic sensor characteristics (openpyxl charts).

### Lab 3: Finite state machines ([`practica3_FSM`](practica3_FSM))

An RGB LED driven either by temperature (LM35, cold/ambient/hot bands) or by a KY‑036
Hall sensor, selected from a PC panel.

- **Firmware FSM:** a non‑blocking `loop()` collects **prioritized events** (serial command,
  Hall‑sensor edge from an ISR, software debounce timeout, sampling and report ticks with
  `millis()`) and dispatches them to states (`IDLE`, `PARSE_CMD`, `HALL_DEBOUNCE`,
  `HALL_CONFIRM`, `SAMPLE`, `UPDATE_LED`, `REPORT`, `ERROR`). An ISR plus deferred
  confirmation does the debouncing.
- **Panel FSM (Python/Tkinter):** buttons and the serial thread only **enqueue events**.
  A **transition table** `(state, event) → (next state, action)` drives the UI
  (`DESCONECTADO`, `ESPERA`, `LM35`, `HALL`, `ERROR`). There's a data timeout and
  **resynchronization** if the ESP32 resets.
- The README documents both machines with Mermaid state and sequence diagrams.

## Engineering approaches used

- **Split between firmware and PC:** hard real‑time work on the microcontroller,
  control, UI and logging on the PC, joined by a simple line‑based serial protocol.
- **Interrupt‑driven and event‑driven firmware:** timer ISRs, GPIO interrupts with
  deferred processing, non‑blocking loops instead of `delay()`.
- **Explicit finite state machines** on both ends, table‑driven on the PC.
- **Producer/consumer concurrency** in Python (`threading` + `queue`) to keep the GUI
  responsive.
- **Fail‑safe design:** communication watchdog in firmware, software interlocks in the controller.
- **Measurement science:** calibration curves, static/dynamic characteristics, uncertainty
  with a coverage factor, model identification.
- **Simulation before hardware:** LTspice for circuits, Python for control loops, and
  `--simular` modes that let the PC software run without the board.
- **Reproducible documentation:** report figures are generated by scripts from simulation
  data. LaTeX sources are versioned alongside the PDFs.

## Running a lab

```bash
cd practica2_esp32
pio run -t upload                       # flash the ESP32
pip install -r python/requirements.txt
python python/control_pid.py --simular  # try the panel without hardware
python python/control_pid.py -p /dev/ttyUSB0
```

Close the PlatformIO serial monitor before starting the Python tools, since only one
program can hold the port.

---

Author: Mateo Quiceno Zapata
