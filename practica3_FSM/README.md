# Práctica 3 – Instrumentación virtual: LED RGB con LM35 y sensor Hall

Un panel en Python permite elegir entre dos formas de controlar un LED RGB conectado a un ESP32:

- **LM35:** el color del LED depende de la temperatura (frío, ambiente o caliente). El panel muestra la temperatura y el color.
- **Sensor Hall (KY-036):** el LED cambia entre dos colores al acercar un imán o la mano. El panel muestra el cambio y el voltaje que mide el sensor.

El proyecto tiene dos máquinas de estados (FSM) que se comunican por el puerto serie:

| Parte | Archivo | Qué hace |
|---|---|---|
| Firmware ESP32 | [`src/main.cpp`](src/main.cpp) | Lee los sensores, controla el LED y atiende comandos. Usa la misma estructura de FSM que la Tarea 2. |
| Panel frontal | [`interfaz/panel_rgb.py`](interfaz/panel_rgb.py) | Ventana con pestañas, indicadores y gráficas. Tiene su propia FSM para conexión y modos. |

```
Practica3_FSM/
├── platformio.ini          proyecto PlatformIO (ESP32 AZ-Delivery DevKit V4)
├── src/main.cpp            firmware con la FSM
├── interfaz/
│   ├── panel_rgb.py        panel frontal en Python
│   └── requirements.txt    dependencias (pyserial)
└── README.md
```

---

## 1. Hardware

### Conexiones

| GPIO | Señal | Nota |
|---|---|---|
| 32 | LED rojo | salida |
| 25 | LED verde | salida |
| 27 | LED azul | salida |
| 33 | KY-036 D0 | entrada digital, con interrupción en cada cambio |
| 26 | KY-036 A0 | ADC2 (funciona bien porque no se usa WiFi) |
| 35 | LM35 Vout | ADC1, pin solo de entrada, atenuación 2.5 dB (0 a ~1.05 V) |

- **LM35:** alimentarlo a **5 V** (pin VIN). Su salida es de 10 mV/°C y no pasa de ~1.5 V, así que no daña el ESP32.
- **KY-036:** alimentarlo a **3.3 V** para que A0 y D0 no superen 3.3 V.
- **LED RGB:** una resistencia por color (220–330 Ω).
- Los GPIO 34 a 39 del ESP32 son solo de entrada. Por eso el LM35 va en el 35 y el LED verde en el 25.

### Ajustes según tu hardware

Están al inicio de [`src/main.cpp`](src/main.cpp):

| Define | Valor por defecto | Cuándo cambiarlo |
|---|---|---|
| `RGB_COMMON_ANODE` | `0` (cátodo común) | Ponlo en `1` si tu LED es de ánodo común: el común va a 3.3 V y cada color enciende con LOW. |
| `HALL_ACTIVE_LEVEL` | `HIGH` | Ponlo en `LOW` si "con campo" y "sin campo" aparecen al revés. |

### Colores del LED

| Modo | Condición | Color |
|---|---|---|
| LM35 | T < referencia baja | 🟢 verde (frío) |
| LM35 | baja ≤ T ≤ alta | 🔵 azul (ambiente) |
| LM35 | T > referencia alta | 🔴 rojo (caliente) |
| Hall | imán o mano cerca | 🟢 verde |
| Hall | sin campo | 🔴 rojo |
| Pausa | — | apagado |

Las referencias tienen una histéresis de ±0.5 °C. Así el LED no parpadea cuando la temperatura queda justo en el límite.

---

## 2. Cargar el firmware

1. Instala [VS Code](https://code.visualstudio.com/) y la extensión **PlatformIO IDE**.
2. Abre la carpeta `Practica3_FSM` con *File → Open Folder*.
3. Conecta el ESP32 por USB y pulsa **Upload** (→) en la barra inferior de PlatformIO.
4. Opcional: abre el **Serial Monitor** (115200 baudios). Deben llegar líneas `D,...` cada 200 ms. Puedes escribir comandos a mano, como `L`, `H`, `P` o `?`.

> Cierra el Serial Monitor antes de abrir el panel en Python. Solo un programa a la vez puede usar el puerto COM.

---

## 3. Abrir el panel

1. Instala Python 3.10 o superior desde [python.org](https://www.python.org/downloads/) y marca *Add python.exe to PATH*. Ese instalador ya incluye tkinter.
2. Instala la dependencia:

```powershell
pip install -r Practica3_FSM\interfaz\requirements.txt
```

3. Ejecuta el panel:

```powershell
python Practica3_FSM\interfaz\panel_rgb.py
```

### Uso del panel

1. Elige el puerto en **Puerto USB** (el botón ↻ refresca la lista) y pulsa **Conectar**. El estado pasa a `ESPERA`.
2. **Pestaña Sensor de temperatura**
   - Ajusta las referencias **Baja** y **Alta** y pulsa **Aplicar**.
   - **Iniciar LM35** hace que el LED siga la temperatura. El termómetro, los LEDs Caliente / Ambiente / Frío y la gráfica de 30 s se actualizan en vivo.
   - **Pausar LM35** apaga el LED.
3. **Pestaña Sensor Hall**
   - **Iniciar Hall** hace que el LED cambie de color al acercar el imán. La barra y la gráfica muestran el voltaje de A0, y los LEDs indican "Con / Sin campo magnético".
   - **Pausar Hall** apaga el LED.
4. Arriba, el **LED RGB** del panel muestra el color que el ESP32 reporta en cada momento.
5. Los botones se habilitan según el estado. Por ejemplo, "Pausar LM35" solo funciona mientras el LM35 tiene el control.
6. La barra inferior muestra las respuestas del ESP32. Los errores aparecen en rojo.
7. **STOP** apaga el LED, cierra el puerto y sale.

### Probar sin el ESP32

En la lista de puertos aparece **SIMULADOR**. Genera datos falsos:

- La temperatura oscila entre ~20 y ~35 °C.
- El "imán" se acerca y se aleja cada 3 s.

El simulador responde a los mismos comandos que el firmware, así que puedes probar todo el panel sin hardware.

---

## 4. Protocolo serie

Configuración: 115200 baudios, 8N1. Cada línea termina en `\n`.

### Panel → ESP32

| Comando | Efecto |
|---|---|
| `L` | Control por LM35 |
| `H` | Control por sensor Hall |
| `P` | Pausa (LED apagado) |
| `T=25,30` | Fija las dos referencias de temperatura a la vez (baja, alta) |
| `TL=25` / `TH=30` | Fija una sola referencia |
| `?` | El ESP32 responde con su estado completo |

Los comandos aceptan mayúsculas o minúsculas.

### ESP32 → Panel

Cada 200 ms el ESP32 envía una trama:

```
D,<modo>,<temp_C>,<hall_mV>,<hall_D0>,<rgb>
D,1,24.37,1650,0,1
```

| Campo | Significado |
|---|---|
| `modo` | 0 = pausa, 1 = LM35, 2 = Hall |
| `temp_C` | temperatura del LM35 en °C |
| `hall_mV` | voltaje en A0 del KY-036, en mV |
| `hall_D0` | 1 = campo o mano detectado, 0 = sin campo |
| `rgb` | color del LED en bits: R = 4, G = 2, B = 1 (0 apagado, 4 rojo, 2 verde, 1 azul) |

Las líneas que empiezan con `#` son respuestas o mensajes, por ejemplo `#OK,MODO=LM35` o `#ERR,TL_DEBE_SER_MENOR_QUE_TH`.

---

## 5. Máquinas de estados

### 5.1 FSM del firmware (ESP32)

La estructura es la misma de la Tarea 2:

- La **interrupción** de D0 solo levanta un flag. Nunca decide qué hace el sistema.
- `get_next_event()` revisa flags y tiempos y devuelve **un evento por pasada**, según prioridad.
- **`IDLE` es el único estado que lee eventos.** Los demás ejecutan su acción una sola vez (`state_entry_flag`) y vuelven a `IDLE`, o pasan por `UPDATE_LED`.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> IDLE

    IDLE --> IDLE : EV_NONE
    IDLE --> PARSE_CMD : EV_CMD
    IDLE --> HALL_DEBOUNCE : EV_HALL_EDGE
    IDLE --> HALL_CONFIRM : EV_HALL_CONFIRM
    IDLE --> SAMPLE : EV_SAMPLE
    IDLE --> REPORT : EV_REPORT

    PARSE_CMD --> UPDATE_LED : cmd_Execute
    HALL_DEBOUNCE --> IDLE : debounce_Start
    HALL_CONFIRM --> UPDATE_LED : hall_ReadStable y hall_Rearm
    SAMPLE --> UPDATE_LED : lm35_Read, hall_ReadVoltage, temp_Classify
    UPDATE_LED --> IDLE : led_Update
    REPORT --> IDLE : report_Send

    ERROR --> IDLE : recuperacion
```

**Fuentes de eventos**, de mayor a menor prioridad:

| Evento | Origen | Cuándo ocurre |
|---|---|---|
| `EV_CMD` | `cmd_Poll()` revisa el Serial | Llegó una línea completa del panel |
| `EV_HALL_EDGE` | ISR de D0 → `hall_edge_flag` | Primer flanco en D0, que puede ser rebote |
| `EV_HALL_CONFIRM` | `millis()` | Pasaron 20 ms desde el flanco (fin del antirrebote) |
| `EV_SAMPLE` | `millis()` | Cada 100 ms: leer los ADC |
| `EV_REPORT` | `millis()` | Cada 200 ms: enviar la trama `D,...` |
| `EV_NONE` | — | No hay nada pendiente |

El antirrebote del sensor Hall funciona igual que el del botón del encoder en la Tarea 2:

```mermaid
sequenceDiagram
    participant D0 as KY-036 D0
    participant ISR as hall_ISR
    participant FSM as loop FSM
    D0->>ISR: flanco (CHANGE)
    ISR->>ISR: hall_armed = 0 (se ignoran los rebotes)
    ISR->>FSM: hall_edge_flag = 1
    FSM->>FSM: HALL_DEBOUNCE inicia la espera de 20 ms
    Note over FSM: 20 ms despues
    FSM->>D0: HALL_CONFIRM vuelve a leer D0
    FSM->>ISR: hall_Rearm, hall_armed = 1
    FSM->>FSM: UPDATE_LED pone verde o rojo
```

**Modos** (`current_mode`): se cambian solo por comando desde el panel.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> MODE_PAUSE
    MODE_PAUSE --> MODE_LM35 : L
    MODE_PAUSE --> MODE_HALL : H
    MODE_LM35 --> MODE_HALL : H
    MODE_HALL --> MODE_LM35 : L
    MODE_LM35 --> MODE_PAUSE : P
    MODE_HALL --> MODE_PAUSE : P
```

### 5.2 FSM del panel (Python)

Sigue la misma idea:

- Los botones y el hilo que lee el puerto **solo encolan eventos**.
- Cada 50 ms el panel revisa el puerto y atiende la cola.
- Una tabla `(estado, evento) → (siguiente estado, acción)` decide qué hacer. Los pares que no están en la tabla se ignoran, como `EV_NONE`.
- Al entrar a un estado se habilitan o se apagan los botones que corresponden.

```mermaid
stateDiagram-v2
    [*] --> DESCONECTADO

    DESCONECTADO --> ESPERA : CONECTAR, abre el puerto y envia P

    ESPERA --> LM35 : INICIAR_LM35, envia T y L
    ESPERA --> HALL : INICIAR_HALL, envia H
    LM35 --> HALL : INICIAR_HALL, envia H
    HALL --> LM35 : INICIAR_LM35, envia T y L
    LM35 --> ESPERA : PAUSAR, envia P
    HALL --> ESPERA : PAUSAR, envia P

    ESPERA --> ESPERA : DATO o REFERENCIAS
    LM35 --> LM35 : DATO o REFERENCIAS
    HALL --> HALL : DATO o REFERENCIAS

    ESPERA --> ERROR : SIN_DATOS o FALLA_PUERTO
    LM35 --> ERROR : SIN_DATOS o FALLA_PUERTO
    HALL --> ERROR : SIN_DATOS o FALLA_PUERTO

    ERROR --> ESPERA : DATO, vuelven los datos
    ERROR --> ESPERA : CONECTAR, reabre el puerto

    ESPERA --> DESCONECTADO : DESCONECTAR
    LM35 --> DESCONECTADO : DESCONECTAR
    HALL --> DESCONECTADO : DESCONECTAR
    ERROR --> DESCONECTADO : DESCONECTAR
```

| Evento | Quién lo genera |
|---|---|
| `CONECTAR` / `DESCONECTAR` | Botón Conectar / Desconectar, o STOP |
| `INICIAR_LM35` / `INICIAR_HALL` / `PAUSAR` | Botones de las pestañas |
| `REFERENCIAS` | Botón Aplicar. Se valida que la referencia baja sea menor que la alta antes de enviar `T=baja,alta`. |
| `DATO` | Llegó una trama `D,...` válida |
| `SIN_DATOS` | Pasaron 2.5 s sin tramas (cable suelto o puerto equivocado) |
| `FALLA_PUERTO` | Falló la lectura o escritura del puerto (por ejemplo, se desconectó el USB) |

**Resincronización:** si el ESP32 se reinicia, vuelve a pausa con las referencias por defecto (25 / 30 °C). Cuando llega un `DATO` cuyo modo no coincide con el estado del panel, el panel reenvía el modo y las referencias, como máximo una vez por segundo.

---

## 6. Problemas comunes

| Síntoma | Causa probable |
|---|---|
| "No se pudo abrir COMx" | El Serial Monitor de PlatformIO u otro programa tiene el puerto abierto. |
| El estado pasa a `ERROR` al conectar | Elegiste un puerto equivocado, o el firmware no está cargado. |
| Los colores salen invertidos (encendido ↔ apagado) | Cambia `RGB_COMMON_ANODE`. |
| "Con campo" y "Sin campo" aparecen al revés | Cambia `HALL_ACTIVE_LEVEL`, o ajusta el potenciómetro del KY-036. |
| La temperatura marca ~0 °C o un valor sin sentido | Revisa que el LM35 esté a 5 V y su salida en el GPIO35. |
| `ModuleNotFoundError: serial` | Falta ejecutar `pip install pyserial`. |
