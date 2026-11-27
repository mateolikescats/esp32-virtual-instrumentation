#include "Arduino.h"

// Prueba rápida del ADC: imprime el voltaje del pin cada 50 ms.
// Se compila con el entorno "prueba_adc" de platformio.ini.

// Definicion del pin a utilizar. Revise si el pin tiene el ADC disponible.
// GPIO34 = ADC1_CH6, la entrada del receptor en el preinforme.
const int PIN_SENAL = 34;

void setup() {

    // Configura el pin de señal como entrada.
    pinMode(PIN_SENAL, INPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_SENAL, ADC_11db);  // rango de hasta ~3.1 V
    Serial.begin(115200);
    Serial.println("Holi");
}

void loop() {

  // Lee el valor digitalizado del pin. El resultado sera un numero entre 0 y 4095 (para resolucion de 12 bits).
  int valorCrudo = analogRead(PIN_SENAL);

  // Convierte el valor numerico crudo a un valor de voltaje aproximado.
  // Se hace la conversión considerando que se tiene una referencia de voltaje de 3.3V
  float voltaje = valorCrudo * (3.3 / 4095.0);

  // Voltaje con la calibración de fábrica del ADC (más exacto que la conversión lineal)
  float voltajeCal = analogReadMilliVolts(PIN_SENAL) / 1000.0;

  Serial.printf("crudo=%4d  V=%.3f  V_cal=%.3f\n", valorCrudo, voltaje, voltajeCal);

  delay(50);

}
