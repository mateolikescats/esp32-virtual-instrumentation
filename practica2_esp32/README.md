# Práctica 2 – Control PID de temperatura y velocidad (ESP32-WROOM-32U)

El ESP32 solo genera los PWM y adquiere las medidas. Los dos PID, la interfaz y el
registro corren en Python, como en el diagrama de bloques del preinforme.

## Conexiones

| Pin ESP32 | Va a | Notas |
|---|---|---|
| GPIO25 | R_b (1 kΩ) → base del TIP120 | PWM de 15 Hz, 13 bits. Limitado a 40 % también en el firmware |
| GPIO26 | IN1 del DRV8833 | PWM de 20 kHz, 10 bits. IN2 a GND; OUT1 al cable rojo, OUT2 al blanco |
| GPIO27 | IN2 del DRV8833, **solo** en decaimiento lento | Sin conectar en el montaje del preinforme |
| GPIO34 (ADC1_CH6) | Salida del filtro RC del LM35 (R_f = 2.2 kΩ, C = 100 nF) | Atenuación de 0 dB (≈100–950 mV), promedio de 64 lecturas |
| GPIO18 | Canal A del encoder (amarillo) | Pull-up interno, PCNT en cuadratura ×4 |
| GPIO19 | Canal B del encoder (verde) | Pull-up interno |
| 3V3 | VCC del encoder (cable **negro**) y nSLEEP si el módulo no lo lleva a alto | |
| 5V | VCC del LM35 | |
| GND | Tierra común | Negativos de los dos canales de la fuente, LM35, encoder y DRV8833 |

Fuente: canal de 8 V para la resistencia y canal de 3 V para VM del DRV8833 (100 µF junto
al módulo), cada uno limitado a 0.5 A. Los colores del encoder son los de la ficha de
Didácticas Electrónicas: verifíquelos con el multímetro antes de conectar.

## Firmware (PlatformIO)

```bash
pio run -t upload
```

Cada 50 ms envía `t,mV,cuentas` y espera `D_T,D_M` (en %). Si no recibe comandos en
0.5 s, pone los dos PWM en 0. Para probarlo sin Python, abra `pio device monitor` y
escriba `?` (estado) o `10,0` (D_T = 10 % por 0.5 s). Las líneas con `#` son mensajes.
El comando `p` lee el nivel real de GPIO25/26/27 durante 200 ms y da el % del tiempo en
alto; si no coincide con el D aplicado, algo externo está forzando el pin.

Para medir el montaje con el multímetro, este modo mantiene D_T = 40 % y D_M = 100 %
hasta Ctrl+C y muestra la lectura del LM35 y la velocidad:

```bash
python python/control_pid.py -p /dev/ttyUSB0 --probar 40 100
```

## Python

```bash
pip install -r python/requirements.txt
```

```bash
python python/control_pid.py --simular --x 10
```

```bash
python python/control_pid.py -p /dev/ttyUSB0
```

En Windows el puerto es `-p COM3` (o el que corresponda). Cierre el monitor serial antes
de abrir el programa. Con `--simular` la planta térmica es la medida el 12/11 (K = 0.374 °C/%,
τ = 300 s, θ = 12 s, lectura de 40.4 °C sin calentar) y la del motor la supuesta en el
preinforme (Tabla 7); `--x` acelera el tiempo. Las ganancias iniciales de temperatura
(K_p = 7.1, K_i = 0.024, K_d = 0) salen de SIMC con esa planta y τ_c = 100 s.

La ventana sigue la maqueta de la Fig. 4: selector del sistema, un panel por lazo
(referencia, Kp, Ki, Kd, modo PID o lazo abierto, Iniciar, Parar, Aplicar), EMERGENCIA
(también con Esc), Guardar CSV, las seis gráficas y la lista numérica del sistema
seleccionado. Las ganancias y la referencia se cambian en marcha con Aplicar o Enter. Los
botones − y + junto a la referencia la mueven 0.5 °C o 25 RPM y la aplican de inmediato.
Encima de cada columna de gráficas se elige la ventana de tiempo (hasta "Todo": 4 h de
temperatura y 20 min de velocidad) y "Pausar" congela la vista; con la barra se recorre el
historial mientras el control y el registro siguen. "En vivo" vuelve a seguir los datos.

Cada muestra se guarda en `datos/<fecha>_temperatura.csv` (1 por segundo) y
`datos/<fecha>_motor.csv` (20 por segundo), con tiempo, modo, referencia, medida, error,
D, ganancias y la señal del sensor. Guardar CSV cierra esos archivos y sigue en otros.

Seguridad en el software (Sec. 3.2): el lazo térmico se apaga si T > 60 °C, si V_out
sale de 150–700 mV o si con D = 40 % la temperatura no sube 1 °C en 60 s (sin haberse
calentado desde el inicio; cerca del equilibrio ya no sube) o baja más de 2 °C; el motor, si
con D > 30 % no llegan cuentas positivas en 1 s.

## Puesta a punto (Sec. 3.3)

1. **LM35:** inicie el programa y compare "V del LM35" con el multímetro y un termómetro.
2. **Encoder:** cuente las cuentas por vuelta girando el eje de salida a mano:

   ```bash
   python python/control_pid.py -p /dev/ttyUSB0 --contar
   ```

   Si no da 280 (4 × 7 × 10), use `--cuentas-vuelta N` en adelante. Si la velocidad sale
   negativa con el motor girando, agregue `--invertir-encoder` o intercambie A y B.
3. **Ensayo escalón:** en cada panel elija "Lazo abierto", ponga un D (Iniciar), espere
   el equilibrio, cambie D (Aplicar) y espere el nuevo equilibrio. En el motor ambos D
   deben quedar por encima de la zona muerta (p. ej. 40 % → 70 %). Luego:

   ```bash
   python python/analizar.py datos/<fecha>_motor.csv --identificar
   ```

   Da K, τ y θ con el método de dos puntos y las ganancias SIMC (Ec. 14), con θ + T_s/2
   por el retenedor del PWM.
4. **P, PI y PID:** con esas ganancias, use el modo PID y cambie la referencia. La lista
   muestra t_r, t_s, M_p y e_ss del último escalón. Para el informe:

   ```bash
   python python/analizar.py datos/<fecha>_temperatura.csv datos/<fecha>_motor.csv
   ```

   Imprime las métricas de cada escalón de referencia y guarda una figura junto a cada CSV.

## Curva de calibración (características estáticas y dinámicas)

En modo PID, mantenga cada referencia y pase a la siguiente, primero subiendo y luego bajando:

- Temperatura: 42, 44, 46, 48, 50, 48, 46, 44, 42 °C, 8 min cada una.
- Motor: 200, 300, 400, 500, 600, 500, 400, 300, 200 RPM, 30 s cada una, 3 ciclos.

Con un instrumento externo (termómetro junto al LM35, tacómetro), anote su lectura al final
de cada meseta. Luego:

```bash
python python/calibracion.py datos/<fecha>_temperatura.csv datos/<fecha>_motor.csv
```

Genera `<fecha>_temperatura_calibracion.xlsx` con la curva de calibración, la sensibilidad,
el alcance, la no linealidad, la histéresis, la zona muerta, la saturación, la resolución, los
errores y t_r, t_s, t_u, %Su y τ de cada escalón. Las lecturas del instrumento externo van en
la columna "Patrón" de las hojas `Mesetas_T` y `Mesetas_M`; el libro se recalcula solo.
`datos/ejemplo_simulado_calibracion.xlsx` muestra el resultado con datos simulados. Requiere
`openpyxl` (en Ubuntu: `sudo apt install python3-openpyxl`).

## Decaimiento lento (opcional)

Si el ensayo escalón muestra que la velocidad no es proporcional a D, conecte IN2 a
GPIO27 (en lugar de GND) y abra el programa con `--decaimiento lento`. El firmware deja
IN1 en alto y aplica el PWM invertido en IN2. Sin ese cambio de cableado el motor giraría
a plena velocidad, porque IN1 queda en 1 e IN2 en 0.
