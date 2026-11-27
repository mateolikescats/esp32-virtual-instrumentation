/*
 * Práctica 1 Foto-detección (Instrumentación Virtual) - ESP32-WROOM-32U
 *
 * Emisor: genera por el DAC1 (GPIO25) la señal del preinforme (Ec. v_DAC):
 *   v_DAC(t) = V_DC + A_c [1 + mu cos(2 pi f_m t)] sin(2 pi f_c t)
 *   V_DC = 1.65 V, A_c = 0.4 V, mu = 0.5, f_c = 1 kHz, f_m = 70 Hz
 *   -> v_DAC entre 1.05 V y 2.25 V, 20 kS/s (20 muestras por periodo de portadora)
 *
 * Por el DAC2 (GPIO26) sale el mensaje de 70 Hz como referencia: sirve para
 * disparar el osciloscopio y para compararlo con la señal demodulada.
 * GPIO26 va SOLO al osciloscopio, no al circuito.
 *
 * Receptor: el comando "m" adquiere la salida del fotodetector (v_ADC) por
 * GPIO34 (ADC1_CH6, atenuación de 12 dB) a 20 kS/s y la envía por serial en mV.
 * En el montaje, GPIO34 va directo al filtro antialias (R_AA, C_AA), sin el
 * seguidor U1B.
 *
 * El DAC se actualiza desde una interrupción de timer escribiendo el registro
 * directamente (no usa I2S/DMA). Cada muestra del ADC se toma justo después de
 * un tick de esa ISR, así que se sabe qué muestra del DAC estaba saliendo.
 *
 * Lectura del ADC: analogReadMilliVolts() del core 2.0.x vuelve a caracterizar
 * la calibración (lee el eFuse) en cada llamada y tarda ~144 us, por eso el ADC
 * muestreaba a ~7 kS/s y no a 20 kS/s. Ahora se lee el valor crudo con
 * adc1_get_raw() y la calibración se aplica a todo el registro al final.
 *
 * Comandos por el monitor serial (115200 baud, terminar con Enter):
 *   a        señal AM (por defecto)
 *   p        solo portadora de 1 kHz (mu = 0)
 *   c        DC constante (1.65 V): el LED queda fijo en su punto de reposo (~10 mA)
 *   u0.8     cambia el índice de modulación (0 a 1)
 *   m        adquiere 4000 muestras del ADC (m8000 para 8000, máx. 20000)
 *   ?        muestra la configuración actual
 *
 * Formato de la adquisición (lo lee python/receptor.py):
 *   #INICIO n=<n> fs=<fs> idx0=<i0> paso=<p> mu=<mu> modo=<a|p|c> atrasos=<k> tlect=<us> vsat=<mV>
 *   <mV>        (una línea por muestra)
 *   #FIN
 * La muestra k se toma cuando el DAC está sacando el índice (i0 + k*p) mod 2000
 * de la tabla; fs = 20000/p. "atrasos" cuenta las muestras que se salieron de
 * su tick, "tlect" es el tiempo medido de una lectura del ADC y "vsat" es lo que
 * marca el ADC saturado (código 4095), en mV.
 */

#include <Arduino.h>
#include <math.h>
#include "esp_arduino_version.h"
#include "soc/rtc_io_reg.h"
#include "driver/adc.h"
#include "esp_adc_cal.h"

// ---------------- Parámetros del preinforme ----------------
const float FS    = 20000.0;  // tasa del DAC y del ADC [S/s]
const float FC    = 1000.0;   // portadora [Hz]
const float FM    = 70.0;     // mensaje [Hz]
const float V_DC  = 1.65;     // nivel DC [V]
const float A_C   = 0.4;      // amplitud de portadora [V]
const float V_REF = 3.3;      // fondo de escala del DAC [V]

// Periodo común de f_c y f_m: mcd(1000, 70) = 10 Hz -> 0.1 s -> 2000 muestras.
// La tabla contiene un número entero de periodos de ambas señales, así que se
// repite sin saltos de fase.
const int N = 2000;

const int PIN_AM  = 25;  // DAC1 -> base de Q1 (a través de C1)
const int PIN_MSG = 26;  // DAC2 -> referencia del mensaje (osciloscopio)
const int PIN_ADC = 34;  // ADC1_CH6 <- v_ADC (salida del filtro antialias)
const adc1_channel_t CANAL_ADC = ADC1_CHANNEL_6;     // GPIO34

const uint32_t PERIODO_US = 1000000 / (uint32_t)FS;  // 50 us
const int N_ADC_DEF = 4000;
const int N_ADC_MAX = 20000;                         // 1 s a 20 kS/s

uint8_t tablaAM[2][N];   // doble buffer: la ISR lee uno mientras se llena el otro
uint8_t tablaMsg[N];
volatile uint8_t *tablaActiva = tablaAM[0];
int bufLibre = 1;
volatile uint32_t idx = 0;
volatile uint32_t ticks = 0;  // interrupciones del timer desde el arranque

uint16_t muestras[N_ADC_MAX];  // crudas durante la captura, en mV después
esp_adc_cal_characteristics_t calADC;
uint32_t paso = 1;             // ticks del DAC entre muestras del ADC
float tLectura = 0;            // tiempo de una lectura del ADC [us]

float mu = 0.5;
char modo = 'a';

hw_timer_t *timer = NULL;

uint8_t aCodigo(float v) {
  int c = lroundf(v / V_REF * 255.0f);
  if (c < 0) c = 0;
  if (c > 255) c = 255;
  return (uint8_t)c;
}

void IRAM_ATTR onTimer() {
  uint32_t i = idx;
  SET_PERI_REG_BITS(RTC_IO_PAD_DAC1_REG, RTC_IO_PDAC1_DAC, tablaActiva[i], RTC_IO_PDAC1_DAC_S);
  SET_PERI_REG_BITS(RTC_IO_PAD_DAC2_REG, RTC_IO_PDAC2_DAC, tablaMsg[i], RTC_IO_PDAC2_DAC_S);
  idx = (i + 1 >= N) ? 0 : i + 1;
  ticks = ticks + 1;
}

void generarTabla() {
  uint8_t *t = tablaAM[bufLibre];
  for (int n = 0; n < N; n++) {
    float tt = n / FS;
    float v;
    switch (modo) {
      case 'p': v = V_DC + A_C * sinf(2 * PI * FC * tt); break;
      case 'c': v = V_DC; break;
      default:  v = V_DC + A_C * (1 + mu * cosf(2 * PI * FM * tt)) * sinf(2 * PI * FC * tt);
    }
    t[n] = aCodigo(v);
  }
  tablaActiva = t;  // cambio atómico de puntero
  bufLibre ^= 1;
}

void mostrarEstado() {
  Serial.printf("Modo: %s | mu = %.2f | fc = %.0f Hz | fm = %.0f Hz | DAC %.0f S/s | ADC %.0f S/s\n",
                modo == 'a' ? "AM" : modo == 'p' ? "portadora" : "DC constante",
                mu, FC, FM, FS, FS / paso);
  if (modo == 'a') {
    float vmin = V_DC - A_C * (1 + mu), vmax = V_DC + A_C * (1 + mu);
    Serial.printf("v_DAC en [%.2f, %.2f] V -> I_F aprox. %.1f +/- %.1f mA\n",
                  vmin, vmax, 10.0, A_C * (1 + mu) / 0.150);
  }
}

// Espera el tick "obj" de la ISR del DAC. Devuelve false si ya había pasado.
static inline bool esperarTick(uint32_t obj) {
  if ((int32_t)(ticks - obj) > 0) return false;
  while ((int32_t)(ticks - obj) < 0) {}
  return true;
}

// Tiempo medio de adc1_get_raw() con la ISR del DAC corriendo.
float medirLectura() {
  const int REP = 500;
  uint32_t t0 = micros();
  for (int k = 0; k < REP; k++) adc1_get_raw(CANAL_ADC);
  return (micros() - t0) / (float)REP;
}

// Muestrea GPIO34 una vez cada "paso" ticks del DAC (20 kS/s con paso = 1).
// Cada lectura arranca apenas la ISR escribe el DAC, así que el ADC y el DAC
// comparten el mismo reloj y no se desfasan. Si una lectura se demora y la
// siguiente pierde su tick, se cuenta en "atrasos".
void adquirir(int n) {
  uint32_t atrasos = 0;
  uint32_t obj = ticks + 1;
  esperarTick(obj);
  uint32_t idx0 = (idx + N - 1) % N;  // índice que la ISR acaba de escribir
  muestras[0] = adc1_get_raw(CANAL_ADC);
  for (int k = 1; k < n; k++) {
    obj += paso;
    if (!esperarTick(obj) || ticks != obj) atrasos++;
    muestras[k] = adc1_get_raw(CANAL_ADC);
  }
  for (int k = 0; k < n; k++) muestras[k] = esp_adc_cal_raw_to_voltage(muestras[k], &calADC);

  Serial.printf("#INICIO n=%d fs=%.0f idx0=%u paso=%u mu=%.3f modo=%c atrasos=%u tlect=%.1f vsat=%u\n",
                n, FS / paso, idx0, paso, modo == 'a' ? mu : 0.0f, modo, atrasos, tLectura,
                esp_adc_cal_raw_to_voltage(4095, &calADC));
  for (int k = 0; k < n; k++) Serial.println(muestras[k]);
  Serial.println("#FIN");
}

void setup() {
  Serial.begin(115200);

  // Primer dacWrite: habilita y configura los pads del DAC; luego la ISR
  // solo actualiza el valor en el registro.
  dacWrite(PIN_AM, aCodigo(V_DC));
  dacWrite(PIN_MSG, aCodigo(V_DC));

  // ADC: 12 bits, atenuación de 12 dB (rango lineal ~0.15 V a 2.45 V, satura en ~3.1 V).
  // La calibración (eFuse, Vref por defecto de 1100 mV) se carga una sola vez.
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(CANAL_ADC, ADC_ATTEN_DB_11);
  esp_adc_cal_value_t tipoCal = esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12,
                                                         1100, &calADC);

  for (int n = 0; n < N; n++)
    tablaMsg[n] = aCodigo(V_DC + 1.0f * cosf(2 * PI * FM * n / FS));  // 0.65 V a 2.65 V
  generarTabla();

  // Timer a 20 kHz (periodo de 50 us)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  timer = timerBegin(1000000);             // tick de 1 us
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, PERIODO_US, true, 0);
#else
  timer = timerBegin(0, 80, true);         // 80 MHz / 80 = 1 us
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, PERIODO_US, true);
  timerAlarmEnable(timer);
#endif

  // Con la ISR ya corriendo: si una lectura no cabe en un tick (con margen
  // para la espera), el ADC muestrea cada 2, 3, ... ticks.
  tLectura = medirLectura();
  paso = (uint32_t)ceilf((tLectura + 10.0f) / PERIODO_US);
  if (paso < 1) paso = 1;

  Serial.println("\nPractica 1 lista. GPIO25 = AM, GPIO26 = mensaje, GPIO34 = ADC.");
  Serial.printf("ADC: lectura de %.1f us -> %.0f S/s | calibración: %s\n", tLectura, FS / paso,
                tipoCal == ESP_ADC_CAL_VAL_EFUSE_TP ? "eFuse dos puntos" :
                tipoCal == ESP_ADC_CAL_VAL_EFUSE_VREF ? "eFuse Vref" : "Vref por defecto");
  Serial.println("Comandos: a, p, c, u<valor>, m[n], ?");
  mostrarEstado();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  char c = cmd.charAt(0);
  if (c == 'a' || c == 'p' || c == 'c') {
    modo = c;
    generarTabla();
  } else if (c == 'u') {
    float m = cmd.substring(1).toFloat();
    if (m < 0 || m > 1) {
      Serial.println("mu debe estar entre 0 y 1 (mu > 1 es sobremodulación)");
      return;
    }
    mu = m;
    modo = 'a';
    generarTabla();
  } else if (c == 'm') {
    int n = cmd.length() > 1 ? cmd.substring(1).toInt() : N_ADC_DEF;
    if (n < 1 || n > N_ADC_MAX) {
      Serial.printf("n debe estar entre 1 y %d\n", N_ADC_MAX);
      return;
    }
    adquirir(n);
    return;
  } else if (c != '?') {
    Serial.println("Comando no reconocido. Usa: a, p, c, u<valor>, m[n], ?");
    return;
  }
  mostrarEstado();
}
