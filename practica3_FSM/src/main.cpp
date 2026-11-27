/**
 ******************************************************************************
 * @file           : main.cpp
 * @author         : Mateo Quiceno Zapata
 * @brief          : Practica 3 Instrumentacion Virtual: LED RGB controlado por
 *                   LM35 o por sensor KY-036 (Hall / toque), elegido desde
 *                   la interfaz en Python por puerto serie. FSM igual a la de la Tarea 2.
 ******************************************************************************
 *** DESCRIPCION

 El ESP32 tiene dos formas de controlar el LED RGB, elegidas desde el panel
 frontal de la interfaz en Python (puerto serie):

   MODE_LM35  -> el color depende de la temperatura del LM35:
                   T <  ref. baja ............ FRIO      (verde)
                   ref. baja <= T <= ref. alta AMBIENTE  (azul)
                   T >  ref. alta ............ CALIENTE  (rojo)
                 (histeresis de +-0.5 C para que el LED no parpadee en el borde)
   MODE_HALL  -> el LED cambia entre 2 colores con el KY-036:
                   con campo / mano cerca .... verde
                   sin campo ................. rojo
   MODE_PAUSE -> LED apagado (botones "Pausar LM35" / "Pausar Hall").

 Siempre se envian a la interfaz la temperatura, el voltaje del sensor Hall (A0),
 el estado digital D0 y el color del LED, para los indicadores del panel.

 ***ESTRUCTURA DEL SOFTWARE (igual que la Tarea 2)

 - La ISR solo hace trabajo de hardware y levanta un flag volatile. Nunca
   decide que hace el sistema.
 - get_next_event() lee flags y "timers" (millis, sondeados como el encoder
   en la Tarea 2) y devuelve UN evento por pasada, por prioridad.
 - STATE_IDLE es el unico estado que lee eventos. Los demas ejecutan su accion
   una vez (state_entry_flag) y vuelven a IDLE (o encadenan UPDATE_LED).

 ***MAQUINA DE ESTADOS

 Fuentes de eventos (mayor prioridad primero):

   Linea completa por Serial (sondeo) .... cmd_Poll() ....... EV_CMD
   Flanco en D0 (ISR CHANGE, GPIO33) ..... hall_edge_flag ... EV_HALL_EDGE
   20 ms despues del flanco (millis) ..... debounce_running . EV_HALL_CONFIRM
   Cada 100 ms (millis) .................. sample_t0 ........ EV_SAMPLE
   Cada 200 ms (millis) .................. report_t0 ........ EV_REPORT
   nada pendiente ............................................ EV_NONE

 Tabla de transiciones:

 +---------------+-----------------+--------------+-----------------------------------+
 | Estado actual | Evento          | Siguiente    | Accion (entrada, una sola vez)    |
 +---------------+-----------------+--------------+-----------------------------------+
 | IDLE          | EV_CMD          | PARSE_CMD    | -                                 |
 | IDLE          | EV_HALL_EDGE    | HALL_DEBOUNCE| -                                 |
 | IDLE          | EV_HALL_CONFIRM | HALL_CONFIRM | -                                 |
 | IDLE          | EV_SAMPLE       | SAMPLE       | -                                 |
 | IDLE          | EV_REPORT       | REPORT       | -                                 |
 | IDLE          | EV_NONE         | IDLE         | -                                 |
 | PARSE_CMD     | (siempre)       | UPDATE_LED   | cmd_Execute(): modo / referencias |
 | HALL_DEBOUNCE | (siempre)       | IDLE         | debounce_Start()                  |
 | HALL_CONFIRM  | (siempre)       | UPDATE_LED   | hall_ReadStable(), hall_Rearm()   |
 | SAMPLE        | (siempre)       | UPDATE_LED   | lm35_Read(), hall_ReadVoltage(),  |
 |               |                 |              | temp_Classify()                   |
 | UPDATE_LED    | (siempre)       | IDLE         | led_Update() segun el modo        |
 | REPORT        | (siempre)       | IDLE         | report_Send()                     |
 | ERROR / otro  | (siempre)       | IDLE         | -                                 |
 +---------------+-----------------+--------------+-----------------------------------+

 Modos (current_mode, cambiados por comando desde la interfaz):

   +------------+---------------------------+------------------------------+
   | Modo       | Quien controla el LED     | Colores                      |
   +------------+---------------------------+------------------------------+
   | MODE_PAUSE | nadie                     | apagado                      |
   | MODE_LM35  | temperatura LM35          | verde / azul / rojo          |
   | MODE_HALL  | D0 del KY-036             | verde (campo) / rojo (nada)  |
   +------------+---------------------------+------------------------------+

 ***PROTOCOLO SERIE CON LA INTERFAZ (115200 8N1, cada linea termina en '\n')

 Interfaz -> ESP32 (comandos, mayusculas o minusculas):
   L          inicia control por LM35      (boton "Iniciar LM35")
   H          inicia control por Hall      (boton "Iniciar Hall")
   P          pausa, LED apagado           (botones "Pausar ...")
   TL=25.0    referencia de temperatura baja [C]
   TH=30.0    referencia de temperatura alta [C]
   T=25,30    las dos referencias en un solo comando (lo que usa la interfaz)
   ?          estado actual

 ESP32 -> Interfaz:
   D,<modo>,<temp_C>,<hall_mV>,<hall_D0>,<rgb>     cada 200 ms
       modo : 0 = pausa, 1 = LM35, 2 = Hall
       rgb  : bits R=4, G=2, B=1  (0 apagado, 4 rojo, 2 verde, 1 azul)
       ej.  : D,1,24.37,1650,0,1
   #...      respuestas a comandos y mensajes (van a la barra de estado)

   La interfaz grafica esta en interfaz/panel_rgb.py (Python, tkinter, pyserial).

 ***PINES (ESP32 AZ-Delivery DevKit V4)

 +--------+--------------+---------------------------------------------+
 | GPIO   | Senal        | Nota                                        |
 +--------+--------------+---------------------------------------------+
 | 32     | LED rojo     | salida                                      |
 | 25     | LED verde    | salida                                      |
 | 27     | LED azul     | salida                                      |
 | 33     | KY-036 D0    | entrada digital, interrupcion CHANGE        |
 | 26     | KY-036 A0    | ADC2 (sin WiFi funciona bien)               |
 | 35     | LM35 Vout    | ADC1, solo entrada, atenuacion 2.5 dB       |
 |        |              | (0 - ~1.05 V)                               |
 +--------+--------------+---------------------------------------------+
 GPIO34-39 son solo entrada en el ESP32: por eso el LM35 va en el 35 y el
 LED verde en el 25.
 LM35 alimentado a 5 V (pin VIN/5V): su salida (10 mV/C) no pasa de ~1.5 V.
 KY-036 alimentado a 3.3 V para que A0 y D0 no superen 3.3 V.
 */

#include <Arduino.h>

//Pines
#define PIN_LED_RED   32
#define PIN_LED_GREEN 25
#define PIN_LED_BLUE  27
#define PIN_HALL_D0   33
#define PIN_HALL_A0   26
#define PIN_LM35      35 //ADC1, solo entrada

//Configuracion de hardware
#define RGB_COMMON_ANODE 0 //1 si el LED es anodo comun (enciende con LOW)
#define HALL_ACTIVE_LEVEL HIGH //nivel de D0 cuando detecta campo / mano (cambiar si el modulo es al reves)

//Constantes
#define SAMPLE_PERIOD_MS 100 //periodo de lectura de los ADC
#define REPORT_PERIOD_MS 200 //periodo de envio a la interfaz
#define DEBOUNCE_MS 20 //antirrebote de D0
#define ADC_SAMPLES 16 //muestras promediadas por lectura
#define TEMP_HYST_C 0.5f //histeresis de los umbrales de temperatura
#define CMD_BUF_LEN 32 //largo maximo de un comando

//Colores (bits R G B)
#define COLOR_OFF   0
#define COLOR_BLUE  1
#define COLOR_GREEN 2
#define COLOR_RED   4

//Estados de la FSM
typedef enum {
     STATE_IDLE, //Espera, el unico estado que lee eventos
     STATE_PARSE_CMD, //Ejecuta el comando que llego de la interfaz
     STATE_HALL_DEBOUNCE, //Flanco en D0: arranca el antirrebote
     STATE_HALL_CONFIRM, //Fin del antirrebote: confirma el estado de D0
     STATE_SAMPLE, //Lee LM35 y A0 del Hall
     STATE_UPDATE_LED, //Aplica el color segun el modo
     STATE_REPORT, //Envia la trama de datos a la interfaz
     STATE_ERROR, //Estado de recuperacion
     NUM_STATES, //Numero de estados
} State_t;

//Modos de control del LED
typedef enum {
     MODE_PAUSE, //LED apagado
     MODE_LM35, //LED segun temperatura
     MODE_HALL, //LED segun sensor Hall
     NUM_MODES, //Numero de modos
} Mode_t;

//Eventos de la FSM
typedef enum {
     EV_NONE, //No paso nada
     EV_CMD, //Llego una linea completa por Serial
     EV_HALL_EDGE, //Primer flanco en D0 (puede ser rebote)
     EV_HALL_CONFIRM, //Termino el antirrebote, leer D0 otra vez
     EV_SAMPLE, //Toca leer los ADC
     EV_REPORT, //Toca enviar datos
} Event_t;

//Zonas de temperatura
typedef enum {
     ZONE_COLD, //Frio
     ZONE_AMBIENT, //Ambiente
     ZONE_HOT, //Caliente
} TempZone_t;

State_t current_state = STATE_IDLE; //Inicia en espera
Mode_t current_mode = MODE_PAUSE; //Inicia en pausa hasta que la interfaz elija

//flags (escritos por la ISR, leidos por la FSM)
volatile uint8_t hall_edge_flag = 0; //la ISR vio un flanco en D0
volatile uint8_t hall_armed = 1; //la ISR escucha (equivale a EXTI->IMR de la Tarea 2)
uint8_t state_entry_flag = 1; //inicializacion de la fsm

//"timers" por software (sondeados en get_next_event)
uint8_t debounce_running = 0; //antirrebote en curso
uint32_t debounce_t0 = 0; //inicio del antirrebote
uint32_t sample_t0 = 0; //ultima lectura de ADC
uint32_t report_t0 = 0; //ultimo envio

//buffer de comandos
char cmd_buf[CMD_BUF_LEN]; //linea recibida
uint8_t cmd_len = 0; //caracteres en el buffer

//Datos de la FSM (solo los usa el loop)
float temp_c = 0.0f; //temperatura del LM35 [C]
float temp_low_c = 25.0f; //referencia de temperatura baja
float temp_high_c = 30.0f; //referencia de temperatura alta
TempZone_t temp_zone = ZONE_AMBIENT; //zona actual
uint32_t hall_mv = 0; //voltaje en A0 del KY-036 [mV]
uint8_t hall_present = 0; //1 = campo / mano detectado (D0 confirmado)
uint8_t current_color = COLOR_OFF; //color actual del LED

Event_t get_next_event(void);
//acciones
uint8_t cmd_Poll(void); //acumula caracteres, 1 cuando hay linea completa
void cmd_Execute(void); //interpreta la linea recibida
void debounce_Start(void); //arranca el antirrebote de 20 ms
void hall_ReadStable(void); //lee D0 ya estable
void hall_Rearm(void); //vuelve a escuchar flancos en D0
void hall_CheckMissedEdge(void); //recupera un flanco perdido mientras estaba desarmado
void lm35_Read(void); //lee la temperatura
void hall_ReadVoltage(void); //lee el voltaje de A0
TempZone_t temp_Classify(float t, TempZone_t prev); //zona con histeresis
void led_Update(void); //aplica el color segun el modo
void rgb_Write(uint8_t color); //escribe los 3 pines del LED
void report_Send(void); //trama de datos para la interfaz
void status_Send(void); //estado para el comando '?'

//Inicializacion
void init_GPIO(void); //Inicializa GPIOs
void init_ADC(void); //Inicializa ADC
void init_Hall_ISR(void); //Inicializa la interrupcion de D0

//Interrupcion: trabajo de hardware + flag, sin decisiones
void IRAM_ATTR hall_ISR(void) {
     if (hall_armed) {
          hall_armed = 0; //"enmascara" para que los rebotes no cuenten
          hall_edge_flag = 1; //la FSM arranca el antirrebote
     }
}

void setup()
{
     Serial.begin(115200);
     init_GPIO(); //pines del LED y D0
     init_ADC(); //atenuaciones del ADC
     init_Hall_ISR(); //interrupcion de D0

     Serial.println("#Practica 3 - Instrumentacion virtual (FSM)");
     Serial.println("#Comandos: L, H, P, T=<baja>,<alta>, TL=<C>, TH=<C>, ?");
     hall_ReadStable(); //estado inicial de D0
     sample_t0 = report_t0 = millis();
}

void loop()
{
     static Event_t current_event = EV_NONE; //evento evaluado

     //Proteccion
     if (current_state >= NUM_STATES) {
          current_state = STATE_ERROR; //error si el estado se sale de rango
          state_entry_flag = 1;
     }

     //FSM (una pasada por llamada a loop)
     switch (current_state) {
          case STATE_IDLE:
               if (state_entry_flag) {
                    state_entry_flag = 0; //entrada, nada que hacer
               }

               current_event = get_next_event(); //buscar el siguiente evento

               if (current_event == EV_CMD) {
                    current_state = STATE_PARSE_CMD; //la interfaz envio algo
                    state_entry_flag = 1;
               }
               else if (current_event == EV_HALL_EDGE) {
                    current_state = STATE_HALL_DEBOUNCE; //evita cambios falsos por rebote
                    state_entry_flag = 1;
               }
               else if (current_event == EV_HALL_CONFIRM) {
                    current_state = STATE_HALL_CONFIRM; //confirma el estado de D0
                    state_entry_flag = 1;
               }
               else if (current_event == EV_SAMPLE) {
                    current_state = STATE_SAMPLE; //leer sensores
                    state_entry_flag = 1;
               }
               else if (current_event == EV_REPORT) {
                    current_state = STATE_REPORT; //enviar a la interfaz
                    state_entry_flag = 1;
               }
               break;

          case STATE_PARSE_CMD:
               if (state_entry_flag) {
                    cmd_Execute(); //cambia modo o referencias
                    state_entry_flag = 0;
               }
               current_state = STATE_UPDATE_LED; //el LED refleja el nuevo modo enseguida
               state_entry_flag = 1;
               break;

          case STATE_HALL_DEBOUNCE:
               if (state_entry_flag) {
                    debounce_Start(); //esperar 20 ms antes de creerle a D0
                    state_entry_flag = 0;
               }
               current_state = STATE_IDLE; //volver a espera
               state_entry_flag = 1;
               break;

          case STATE_HALL_CONFIRM:
               if (state_entry_flag) {
                    hall_ReadStable(); //D0 ya estable -> hall_present
                    hall_Rearm(); //escuchar el siguiente flanco
                    state_entry_flag = 0;
               }
               current_state = STATE_UPDATE_LED; //en modo Hall el LED cambia ya
               state_entry_flag = 1;
               break;

          case STATE_SAMPLE:
               if (state_entry_flag) {
                    lm35_Read(); //temperatura
                    hall_ReadVoltage(); //voltaje del Hall para el indicador
                    temp_zone = temp_Classify(temp_c, temp_zone); //frio / ambiente / caliente
                    hall_CheckMissedEdge(); //por si se perdio un flanco
                    state_entry_flag = 0;
               }
               current_state = STATE_UPDATE_LED;
               state_entry_flag = 1;
               break;

          case STATE_UPDATE_LED:
               if (state_entry_flag) {
                    led_Update(); //color segun el modo
                    state_entry_flag = 0;
               }
               current_state = STATE_IDLE;
               state_entry_flag = 1;
               break;

          case STATE_REPORT:
               if (state_entry_flag) {
                    report_Send(); //trama D,...
                    state_entry_flag = 0;
               }
               current_state = STATE_IDLE;
               state_entry_flag = 1;
               break;

          case STATE_ERROR: //recuperacion
          default: //cualquier estado desconocido vuelve a espera
               current_state = STATE_IDLE;
               state_entry_flag = 1;
               break;
     }
}

//Drivers
Event_t get_next_event(void) {
     uint32_t now = millis();

     if (cmd_Poll()) { //linea completa desde la interfaz
          return EV_CMD;
     }

     if (hall_edge_flag == 1) { //primer flanco en D0
          hall_edge_flag = 0; //bajar el flag
          return EV_HALL_EDGE;
     }

     if (debounce_running && (now - debounce_t0 >= DEBOUNCE_MS)) { //termino el antirrebote
          debounce_running = 0; //one pulse: se detiene solo
          return EV_HALL_CONFIRM;
     }

     if (now - sample_t0 >= SAMPLE_PERIOD_MS) { //resta sin signo: sobrevive al desborde de millis
          sample_t0 += SAMPLE_PERIOD_MS;
          return EV_SAMPLE;
     }

     if (now - report_t0 >= REPORT_PERIOD_MS) {
          report_t0 += REPORT_PERIOD_MS;
          return EV_REPORT;
     }

     return EV_NONE;
}

//Acciones
uint8_t cmd_Poll(void) {
     while (Serial.available() > 0) {
          char c = (char) Serial.read();
          if (c == '\n' || c == '\r') { //fin de linea (la interfaz puede mandar \r\n)
               if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    cmd_len = 0;
                    return 1; //lo que quede en el buffer se lee en la siguiente pasada
               }
          }
          else if (cmd_len < CMD_BUF_LEN - 1) {
               cmd_buf[cmd_len++] = (char) toupper((unsigned char) c);
          }
          //si la linea es demasiado larga se descartan los caracteres extra
     }
     return 0;
}

void cmd_Execute(void) {
     if (strcmp(cmd_buf, "L") == 0) {
          current_mode = MODE_LM35;
          Serial.println("#OK,MODO=LM35");
     }
     else if (strcmp(cmd_buf, "H") == 0) {
          current_mode = MODE_HALL;
          Serial.println("#OK,MODO=HALL");
     }
     else if (strcmp(cmd_buf, "P") == 0) {
          current_mode = MODE_PAUSE;
          Serial.println("#OK,MODO=PAUSA");
     }
     else if (strncmp(cmd_buf, "T=", 2) == 0) { //T=<baja>,<alta>: las dos a la vez
          char *end = NULL;
          float low = strtof(&cmd_buf[2], &end);
          if (end == &cmd_buf[2] || *end != ',') {
               Serial.println("#ERR,NUMERO_INVALIDO");
               return;
          }
          char *start = end + 1;
          float high = strtof(start, &end);
          if (end == start || *end != '\0') {
               Serial.println("#ERR,NUMERO_INVALIDO");
               return;
          }
          if (low >= high) {
               Serial.println("#ERR,TL_DEBE_SER_MENOR_QUE_TH");
               return;
          }
          temp_low_c = low;
          temp_high_c = high;
          temp_zone = temp_Classify(temp_c, temp_zone);
          Serial.printf("#OK,TL=%.1f,TH=%.1f\n", temp_low_c, temp_high_c);
     }
     else if (strncmp(cmd_buf, "TL=", 3) == 0 || strncmp(cmd_buf, "TH=", 3) == 0) {
          char *end = NULL;
          float value = strtof(&cmd_buf[3], &end);
          if (end == &cmd_buf[3] || *end != '\0') {
               Serial.println("#ERR,NUMERO_INVALIDO");
               return;
          }
          float low = (cmd_buf[1] == 'L') ? value : temp_low_c;
          float high = (cmd_buf[1] == 'H') ? value : temp_high_c;
          if (low >= high) { //la referencia baja debe quedar por debajo de la alta
               Serial.println("#ERR,TL_DEBE_SER_MENOR_QUE_TH");
               return;
          }
          temp_low_c = low;
          temp_high_c = high;
          temp_zone = temp_Classify(temp_c, temp_zone); //reclasificar con los nuevos umbrales
          Serial.printf("#OK,TL=%.1f,TH=%.1f\n", temp_low_c, temp_high_c);
     }
     else if (strcmp(cmd_buf, "?") == 0) {
          status_Send();
     }
     else {
          Serial.printf("#ERR,COMANDO_DESCONOCIDO=%s\n", cmd_buf);
     }
}

void debounce_Start(void) {
     debounce_t0 = millis(); //cuenta desde 0
     debounce_running = 1; //EV_HALL_CONFIRM en 20 ms
}

void hall_ReadStable(void) {
     hall_present = (digitalRead(PIN_HALL_D0) == HALL_ACTIVE_LEVEL) ? 1U : 0U;
}

void hall_Rearm(void) {
     hall_edge_flag = 0; //descartar flancos vistos mientras estaba desarmado
     hall_armed = 1; //escuchar de nuevo
}

void hall_CheckMissedEdge(void) {
     //si D0 cambio justo despues de confirmar y antes de rearmar, la ISR no lo vio
     uint8_t level = (digitalRead(PIN_HALL_D0) == HALL_ACTIVE_LEVEL) ? 1U : 0U;
     if (hall_armed && !debounce_running && level != hall_present) {
          hall_armed = 0;
          hall_edge_flag = 1; //pasa por el mismo antirrebote
     }
}

void lm35_Read(void) {
     uint32_t sum = 0;
     for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
          sum += analogReadMilliVolts(PIN_LM35); //mV calibrados por el eFuse del ESP32
     }
     temp_c = (sum / (float) ADC_SAMPLES) / 10.0f; //LM35: 10 mV/C
}

void hall_ReadVoltage(void) {
     uint32_t sum = 0;
     for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
          sum += analogReadMilliVolts(PIN_HALL_A0);
     }
     hall_mv = sum / ADC_SAMPLES;
}

TempZone_t temp_Classify(float t, TempZone_t prev) {
     //para salir de la zona actual hay que pasar el umbral +-TEMP_HYST_C
     switch (prev) {
          case ZONE_COLD:
               if (t > temp_high_c + TEMP_HYST_C) return ZONE_HOT;
               if (t > temp_low_c + TEMP_HYST_C) return ZONE_AMBIENT;
               return ZONE_COLD;
          case ZONE_HOT:
               if (t < temp_low_c - TEMP_HYST_C) return ZONE_COLD;
               if (t < temp_high_c - TEMP_HYST_C) return ZONE_AMBIENT;
               return ZONE_HOT;
          case ZONE_AMBIENT:
          default:
               if (t < temp_low_c - TEMP_HYST_C) return ZONE_COLD;
               if (t > temp_high_c + TEMP_HYST_C) return ZONE_HOT;
               return ZONE_AMBIENT;
     }
}

void led_Update(void) {
     uint8_t color = COLOR_OFF;

     if (current_mode == MODE_LM35) {
          if (temp_zone == ZONE_COLD) {
               color = COLOR_GREEN; //frio
          }
          else if (temp_zone == ZONE_HOT) {
               color = COLOR_RED; //caliente
          }
          else {
               color = COLOR_BLUE; //ambiente
          }
     }
     else if (current_mode == MODE_HALL) {
          color = hall_present ? COLOR_GREEN : COLOR_RED; //con campo / sin campo
     }
     //MODE_PAUSE -> COLOR_OFF

     if (color != current_color) { //solo escribe cuando cambia
          current_color = color;
          rgb_Write(color);
     }
}

void rgb_Write(uint8_t color) {
     uint8_t on = RGB_COMMON_ANODE ? LOW : HIGH; //anodo comun enciende con LOW
     uint8_t off = RGB_COMMON_ANODE ? HIGH : LOW;
     digitalWrite(PIN_LED_RED, (color & COLOR_RED) ? on : off);
     digitalWrite(PIN_LED_GREEN, (color & COLOR_GREEN) ? on : off);
     digitalWrite(PIN_LED_BLUE, (color & COLOR_BLUE) ? on : off);
}

void report_Send(void) {
     //D,<modo>,<temp_C>,<hall_mV>,<hall_D0>,<rgb>
     Serial.printf("D,%d,%.2f,%lu,%u,%u\n", (int) current_mode, temp_c,
                   (unsigned long) hall_mv, hall_present, current_color);
}

void status_Send(void) {
     static const char *mode_name[NUM_MODES] = {"PAUSA", "LM35", "HALL"};
     Serial.printf("#ESTADO,MODO=%s,TL=%.1f,TH=%.1f,T=%.2f,HALL_mV=%lu,D0=%u,RGB=%u\n",
                   mode_name[current_mode], temp_low_c, temp_high_c, temp_c,
                   (unsigned long) hall_mv, hall_present, current_color);
}

//Hardware
void init_GPIO(void) {
     pinMode(PIN_LED_RED, OUTPUT); //LED rojo
     pinMode(PIN_LED_GREEN, OUTPUT); //LED verde
     pinMode(PIN_LED_BLUE, OUTPUT); //LED azul
     rgb_Write(COLOR_OFF); //inicia apagado

     pinMode(PIN_HALL_D0, INPUT); //el KY-036 ya trae su comparador con salida activa
}

void init_ADC(void) {
     analogReadResolution(12); //0..4095
     analogSetPinAttenuation(PIN_LM35, ADC_2_5db); //~0..1.05 V: mejor resolucion para 10 mV/C
     analogSetPinAttenuation(PIN_HALL_A0, ADC_11db); //~0..3.1 V: rango completo del KY-036
}

void init_Hall_ISR(void) {
     attachInterrupt(digitalPinToInterrupt(PIN_HALL_D0), hall_ISR, CHANGE); //acercar y alejar
}
