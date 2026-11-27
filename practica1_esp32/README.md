# Práctica 1 – Foto-detección (ESP32-WROOM-32U)

## Conexiones

| Pin ESP32 | Va a | Notas |
|---|---|---|
| GPIO25 (DAC1) | C1 (10 µF) → base de Q1 | Señal AM. Terminal + de C1 hacia la base (V_B ≈ 2.2 V > 1.65 V) |
| GPIO26 (DAC2) | Solo osciloscopio (CH2) | Mensaje de 70 Hz: disparo y referencia. **No** va al circuito |
| GPIO34 (ADC1_CH6) | v_ADC: salida del filtro antialias (nodo R_AA–C_AA) | Sin el seguidor U1B. Señal entre ~1.26 V y 3.24 V (DC ≈ 2.25 V) |
| 5V / VIN | VCC del emisor y del LM358 | ~4.7 V cuando se alimenta por USB |
| 3V3 | Divisor R5–R6 del receptor | |
| GND | Tierra común de todo | |

## Firmware (PlatformIO)

```bash
pio run -e practica -t upload      # emisor AM + adquisición
pio run -e prueba_adc -t upload    # solo imprime el voltaje de GPIO34
pio device monitor
```

Comandos del monitor serial: `a` (AM), `p` (solo portadora), `c` (DC constante),
`u0.8` (índice de modulación), `m` / `m8000` (captura del ADC), `?` (estado).

## Python (recepción por GPIO34)

```bash
pip install -r python/requirements.txt
python python/receptor.py --simular              # respuesta esperada del preinforme, sin hardware
python python/receptor.py --simular -r 10        # con incertidumbre tipo A (10 repeticiones)
python python/receptor.py -p /dev/ttyUSB0 -r 5   # medición real (Windows: -p COM3)
python python/receptor.py -p /dev/ttyUSB0 -r 5 --osc VMAX VMIN PPMIN   # + valores del osciloscopio
python python/receptor.py --archivo captura_*.csv                       # reprocesar capturas
```

Hace los puntos 4 a 8 de la guía: señal recibida, espectro (930 / 1000 / 1070 Hz),
demodulación por envolvente de Hilbert, comparación con el mensaje de 70 Hz y tabla de
resultados con incertidumbre (k = 2) frente a los valores calculados en el preinforme.
`--modo p` (solo portadora) y `--modo c` (DC, característica estática y ruido) también sirven.
Guarda `captura*.csv`, `captura_resultados.csv`, `captura_senal.png` y `captura_demodulacion.png`.
Cierra el monitor serial antes de ejecutarlo, porque los dos no pueden usar el puerto a la vez.
