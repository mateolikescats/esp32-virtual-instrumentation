/*
 * Práctica 2 Control PID de temperatura y velocidad (Instrumentación Virtual) - ESP32-WROOM-32U
 *
 * El ESP32 solo genera los dos PWM y adquiere las medidas; los controladores PID
 * corren en Python (python/control_pid.py), como en el bloque 5 del preinforme.
 *
 * Conexiones (Figs. 5 y 9 del preinforme):
 *   GPIO25  PWM de 15 Hz (13 bits) -> R_b -> base del TIP120 (calefactor de 22 ohm a 8 V)
 *   GPIO26  PWM de 20 kHz (10 bits) -> IN1 del DRV8833 (OUT1: cable rojo, OUT2: blanco)
 *   GPIO27  IN2 del DRV8833 solo en decaimiento lento (comando "l"). Con el montaje
 *           del preinforme IN2 va a GND y GPIO27 queda sin conectar.
 *   GPIO34  ADC1_CH6 a 0 dB <- salida del filtro RC del LM35 (R_f = 2.2 kohm, C = 100 nF)
 *   GPIO18  canal A del encoder (amarillo), con pull-up interno
 *   GPIO19  canal B del encoder (verde), con pull-up interno
 *   3V3     VCC del encoder (cable NEGRO) y nSLEEP si el módulo no lo lleva a alto
 *   5V      VCC del LM35
 *   GND     tierra común: negativos de los dos canales de la fuente, LM35, encoder y DRV8833
 *
 * Cada 50 ms un esp_timer cierra la ventana del encoder (PCNT, cuadratura x4) y el
 * loop envía la trama
 *   t,mV,cuentas
 *     t        instante en que se cerró la ventana [ms desde el arranque]
 *     mV       salida del LM35, promedio de 64 lecturas de analogReadMilliVolts
 *     cuentas  cuentas del encoder en la ventana, con signo (+ con A adelantado a B)
 * El computador responde con los ciclos de trabajo en %:
 *   D_T,D_M  p. ej. "12.50,40.00". D_T se limita a 40 % y D_M a 100 % aquí también.
 * Si en 0.5 s no llega un comando válido, los dos PWM quedan en 0 (watchdog).
 *
 * Otros comandos (terminar con Enter):
 *   ?   estado
 *   r   decaimiento rápido (por defecto): IN1 = PWM, IN2 = 0
 *   l   decaimiento lento: IN1 = 1, IN2 = PWM invertido. Requiere IN2 en GPIO27;
 *       con IN2 a GND el motor giraría a plena velocidad.
 *   p   lee el nivel real de GPIO25/26/27 durante 200 ms y da el % del tiempo en alto
 *       (si difiere del D aplicado, algo externo está forzando el pin)
 * Con D_M = 0 las dos entradas quedan en 0 (motor libre) en cualquier modo.
 * Las líneas que empiezan con "#" son mensajes, no tramas.
 */

#include <Arduino.h>
#include "esp_arduino_version.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "soc/gpio_periph.h"
#include "freertos/queue.h"
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include "driver/pulse_cnt.h"
#else
#include "driver/pcnt.h"
#endif

// ---------------- Pines del preinforme ----------------
const int PIN_PWM_T = 25;  // base del TIP120 (a través de R_b)
const int PIN_IN1   = 26;  // IN1 del DRV8833
const int PIN_IN2   = 27;  // IN2 del DRV8833 (solo decaimiento lento)
const int PIN_LM35  = 34;  // ADC1_CH6
const int PIN_ENC_A = 18;
const int PIN_ENC_B = 19;

// ---------------- PWM (LEDC) ----------------
// Canales 0 y 2 usan timers distintos (15 Hz y 20 kHz); el 3 comparte el de 20 kHz.
struct SalidaPWM { int pin; int canal; uint32_t f; uint8_t bits; };
const SalidaPWM PWM_T   = {PIN_PWM_T, 0, 15, 13};
const SalidaPWM PWM_IN1 = {PIN_IN1, 2, 20000, 10};
const SalidaPWM PWM_IN2 = {PIN_IN2, 3, 20000, 10};
const float DMAX_T = 40.0;  // % (Sec. 3.2 del preinforme)

// ---------------- Adquisición ----------------
const uint64_t VENTANA_US = 50000;  // T_s del motor y período de las tramas
const int N_ADC = 64;               // lecturas promediadas del LM35
const uint32_t WATCHDOG_MS = 500;
const int LIM_PCNT = 30000;         // el contador vuelve a 0 al llegar a +/-LIM_PCNT

struct Ventana { int64_t t_us; int16_t cuentas; };
QueueHandle_t colaVentanas;
int cuentaAnterior = 0;

float dutyT = 0, dutyM = 0;
bool lento = false;
bool recibiendo = false;    // llegan comandos (si no, el watchdog ya apagó los PWM)
uint32_t tUltimoComando = 0;
uint32_t perdidas = 0;      // ventanas que no cupieron en la cola

char buf[48];
int nbuf = 0;

// ---------------- PWM ----------------
void pwmIniciar(const SalidaPWM &s) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(s.pin, s.f, s.bits, s.canal);
#else
  ledcSetup(s.canal, s.f, s.bits);
  ledcAttachPin(s.pin, s.canal);
#endif
}

// D en % -> ciclo de LEDC. El máximo, 2^bits - 1, deja la salida siempre en alto.
void pwmEscribir(const SalidaPWM &s, float D) {
  uint32_t max = (1u << s.bits) - 1;
  uint32_t c = lroundf(D / 100.0f * max);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(s.pin, c);
#else
  ledcWrite(s.canal, c);
#endif
}

void aplicar(float dT, float dM) {
  if (!(dT > 0)) dT = 0;  // también descarta NaN
  if (dT > DMAX_T) dT = DMAX_T;
  if (!(dM > 0)) dM = 0;
  if (dM > 100) dM = 100;
  pwmEscribir(PWM_T, dT);
  if (dM == 0) {               // libre (coast)
    pwmEscribir(PWM_IN1, 0);
    pwmEscribir(PWM_IN2, 0);
  } else if (lento) {          // IN1 = 1, IN2 = PWM invertido
    pwmEscribir(PWM_IN1, 100);
    pwmEscribir(PWM_IN2, 100 - dM);
  } else {                     // IN1 = PWM, IN2 = 0
    pwmEscribir(PWM_IN1, dM);
    pwmEscribir(PWM_IN2, 0);
  }
  dutyT = dT;
  dutyM = dM;
}

// ---------------- Encoder (PCNT, cuadratura x4) ----------------
// Canal 0: flancos de A, B decide el sentido. Canal 1: flancos de B, A decide.
// Con A adelantado a B, los cuatro flancos de cada pulso suman +1.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
pcnt_unit_handle_t unidad = NULL;

void encoderIniciar() {
  pcnt_unit_config_t uc = {};
  uc.low_limit = -LIM_PCNT;
  uc.high_limit = LIM_PCNT;
  pcnt_new_unit(&uc, &unidad);
  pcnt_glitch_filter_config_t fc = {};
  fc.max_glitch_ns = 1000;
  pcnt_unit_set_glitch_filter(unidad, &fc);
  pcnt_chan_config_t ca = {}, cb = {};
  ca.edge_gpio_num = PIN_ENC_A;
  ca.level_gpio_num = PIN_ENC_B;
  cb.edge_gpio_num = PIN_ENC_B;
  cb.level_gpio_num = PIN_ENC_A;
  pcnt_channel_handle_t chA, chB;
  pcnt_new_channel(unidad, &ca, &chA);
  pcnt_new_channel(unidad, &cb, &chB);
  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_unit_enable(unidad);
  pcnt_unit_clear_count(unidad);
  pcnt_unit_start(unidad);
}

int encoderLeer() {
  int c = 0;
  pcnt_unit_get_count(unidad, &c);
  return c;
}
#else
void encoderIniciar() {
  pcnt_config_t c = {};
  c.unit = PCNT_UNIT_0;
  c.counter_h_lim = LIM_PCNT;
  c.counter_l_lim = -LIM_PCNT;
  c.channel = PCNT_CHANNEL_0;
  c.pulse_gpio_num = PIN_ENC_A;
  c.ctrl_gpio_num = PIN_ENC_B;
  c.pos_mode = PCNT_COUNT_DEC;
  c.neg_mode = PCNT_COUNT_INC;
  c.hctrl_mode = PCNT_MODE_KEEP;
  c.lctrl_mode = PCNT_MODE_REVERSE;
  pcnt_unit_config(&c);
  c.channel = PCNT_CHANNEL_1;
  c.pulse_gpio_num = PIN_ENC_B;
  c.ctrl_gpio_num = PIN_ENC_A;
  c.pos_mode = PCNT_COUNT_INC;
  c.neg_mode = PCNT_COUNT_DEC;
  pcnt_unit_config(&c);
  pcnt_set_filter_value(PCNT_UNIT_0, 100);  // ignora pulsos de menos de 1.25 us
  pcnt_filter_enable(PCNT_UNIT_0);
  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
}

int encoderLeer() {
  int16_t c = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &c);
  return c;
}
#endif

// Corre en la tarea de esp_timer cada 50 ms. El contador no se borra (se perderían
// cuentas entre la lectura y el borrado): se resta la lectura anterior, módulo LIM_PCNT.
void cerrarVentana(void *) {
  int c = encoderLeer();
  int d = c - cuentaAnterior;
  cuentaAnterior = c;
  if (d > LIM_PCNT / 2) d -= LIM_PCNT;
  else if (d < -LIM_PCNT / 2) d += LIM_PCNT;
  Ventana v = {esp_timer_get_time(), (int16_t)d};
  if (xQueueSend(colaVentanas, &v, 0) != pdTRUE) perdidas++;
}

// ---------------- LM35 ----------------
float leerLM35() {
  uint32_t s = 0;
  for (int k = 0; k < N_ADC; k++) s += analogReadMilliVolts(PIN_LM35);
  return s / (float)N_ADC;
}

// ---------------- Comandos ----------------
void mostrarEstado() {
  Serial.printf("# D_T = %.2f %% | D_M = %.2f %% | decaimiento %s | comandos: %s | ventanas perdidas: %u\n",
                dutyT, dutyM, lento ? "lento (IN2 en GPIO27)" : "rápido", recibiendo ? "sí" : "no (watchdog)",
                perdidas);
}

// Muestrea el nivel real de los pines PWM (habilita su entrada, que no afecta la salida).
// 200 ms cubren tres períodos de 15 Hz.
void medirPines() {
  const int pines[3] = {PIN_PWM_T, PIN_IN1, PIN_IN2};
  uint32_t altos[3] = {0, 0, 0}, n = 0;
  for (int k = 0; k < 3; k++) PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[pines[k]]);
  uint32_t t0 = micros();
  while (micros() - t0 < 200000) {
    for (int k = 0; k < 3; k++) altos[k] += gpio_get_level((gpio_num_t)pines[k]);
    n++;
    delayMicroseconds(7);  // evita sincronizarse con los 20 kHz
  }
  Serial.printf("# en alto: GPIO25 %.1f %% (D_T = %.1f) | GPIO26 %.1f %% | GPIO27 %.1f %% (D_M = %.1f, %s)\n",
                100.0 * altos[0] / n, dutyT, 100.0 * altos[1] / n, 100.0 * altos[2] / n, dutyM,
                lento ? "lento" : "rápido");
}

void procesar(const char *s) {
  if (s[0] == 0) return;
  if (s[0] == '?') {
    mostrarEstado();
    return;
  }
  if (s[0] == 'p') {
    medirPines();
    return;
  }
  if (s[0] == 'l' || s[0] == 'r') {
    lento = s[0] == 'l';
    aplicar(dutyT, dutyM);
    mostrarEstado();
    return;
  }
  float dT, dM;
  if (sscanf(s, "%f,%f", &dT, &dM) == 2) {
    aplicar(dT, dM);
    tUltimoComando = millis();
    recibiendo = true;
    return;
  }
  Serial.printf("# comando no reconocido: %s (use D_T,D_M, ?, p, r o l)\n", s);
}

// Lee sin bloquear; un comando termina en '\n'.
void leerComandos() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') {
      if (nbuf < (int)sizeof(buf) - 1) buf[nbuf++] = ch;
      continue;
    }
    buf[nbuf] = 0;
    nbuf = 0;
    procesar(buf);
  }
}

void setup() {
  // Lo primero: los dos PWM en 0
  pwmIniciar(PWM_T);
  pwmIniciar(PWM_IN1);
  pwmIniciar(PWM_IN2);
  aplicar(0, 0);

  Serial.begin(115200);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_LM35, ADC_0db);  // rango de ~100 mV a 950 mV

  encoderIniciar();
  gpio_pullup_en((gpio_num_t)PIN_ENC_A);  // por si las salidas del encoder son de colector abierto
  gpio_pullup_en((gpio_num_t)PIN_ENC_B);

  colaVentanas = xQueueCreate(8, sizeof(Ventana));
  esp_timer_create_args_t ta = {};
  ta.callback = cerrarVentana;
  ta.dispatch_method = ESP_TIMER_TASK;
  ta.name = "ventana";
  esp_timer_handle_t timer;
  esp_timer_create(&ta, &timer);
  cuentaAnterior = encoderLeer();
  esp_timer_start_periodic(timer, VENTANA_US);

  Serial.println("\n# Practica 2 lista. GPIO25 = PWM del TIP120 (15 Hz), GPIO26 = IN1 del DRV8833 (20 kHz),");
  Serial.println("# GPIO34 = LM35, GPIO18/19 = encoder A/B. Trama cada 50 ms: t,mV,cuentas. Comando: D_T,D_M");
}

void loop() {
  leerComandos();

  Ventana v;
  while (xQueueReceive(colaVentanas, &v, 0) == pdTRUE) {
    float mv = leerLM35();
    Serial.printf("%lu,%.1f,%d\n", (unsigned long)(v.t_us / 1000), mv, v.cuentas);
    leerComandos();
  }

  if (recibiendo && millis() - tUltimoComando > WATCHDOG_MS) {
    aplicar(0, 0);
    recibiendo = false;
    Serial.println("# watchdog: sin comandos en 0.5 s, PWM en 0");
  }
}
