#ifndef VISCOMETER_SLAVE_DEFINITIONS_H
#define VISCOMETER_SLAVE_DEFINITIONS_H

#include <stdint.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include "H_bridge.h"
#include "PID.h"
#include "QuadratureEncoder.h"
#include "SimplePWM.h"
#include "Buzzer.h"
#include "SimpleUART.h"
#include "Protocol.h"
#include "stepmotor.h"
#include "SimpleI2C.h"
#include "rgb_sensor.h"
#include <esp_err.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <cmath>
#include <cstdio>

// SLAVE: recibe ordenes de la VISCO master; no avanza con BOOT.
// BOOT local se usa exclusivamente para paro y reporta FAULT por UART.
// Logs de aplicacion se envian como LOG al monitor USB de la master.
// TODO_UART_ARDUINO: integrar posteriormente en un enlace separado.
constexpr gpio_num_t UART_TX = GPIO_NUM_27;
constexpr gpio_num_t UART_RX = GPIO_NUM_14;
constexpr int BAUD_RATE = 9600;

constexpr gpio_num_t BOOT_PIN = GPIO_NUM_0;
constexpr int64_t BOOT_DEBOUNCE_US = 50000LL;
constexpr int64_t STOP_HOLD_US = 2000000LL;

constexpr gpio_num_t IR = GPIO_NUM_34;
constexpr int IR_ACTIVE_LEVEL = 0; // Cambiar a 1 si tu sensor detecta en alto.
constexpr int64_t IR_DEBOUNCE_US = 100000LL; // 100 ms, no 100 us.
constexpr bool REQUIRE_IR_TO_START = false; // true: START exige presencia IR estable.

// STEPPER 1: eje vertical. Confirmar estos sentidos en tu mecanismo.
constexpr gpio_num_t DIR_1 = GPIO_NUM_17;
constexpr gpio_num_t PUL_1 = GPIO_NUM_18;
constexpr uint32_t STEP_DELAY_1 = 1000;
constexpr bool DIR_DOWN = false;
constexpr bool DIR_UP = !DIR_DOWN;
constexpr int NUM_STEPS_1 = 26500; // Altura inicial <-> jabon / muestra.

// STEPPER 2: traslado horizontal.
constexpr gpio_num_t DIR_2 = GPIO_NUM_16;
constexpr gpio_num_t PUL_2 = GPIO_NUM_4;
constexpr uint32_t STEP_DELAY_2 = 5000;
constexpr bool DIR_TO_CLEANING = false;
constexpr bool DIR_TO_HOME = !DIR_TO_CLEANING;
constexpr int NUM_STEPS_2 = 400;

// Recorrido actual: el agua esta 20000 pasos debajo de la altura de traslado.
// Bajada y subida iguales para regresar a la misma altura.
constexpr int NUM_STEPS_DRY = 20000;
constexpr int NUM_STEPS_WATER = NUM_STEPS_DRY;
// La duracion y el duty del lavado giratorio se configuran en VISCO master.
constexpr int64_t DRYING_TIME_US = 10000000LL;  // 10 s con ventilador.

// Bomba IR2112 + IRF3205: PWM al pin logico de mando de la etapa existente.
// Canales 0/1 y TIMER_0 son del puente H. La bomba usa canal 2 y TIMER_1.
constexpr gpio_num_t PUMP_PIN = GPIO_NUM_21;
constexpr uint8_t PUMP_CHANNEL = 2;
constexpr ledc_timer_t PUMP_TIMER = LEDC_TIMER_1;
constexpr uint32_t PUMP_FREQUENCY_HZ = 1000;
constexpr float PUMP_DUTY = 50.0f;
constexpr int64_t PUMP_HIGH_TIME_US = 100000LL; // Verde -> HIGH: 3 s.
constexpr int64_t PUMP_LOW_TIME_US  = 930000LL; // Rojo -> LOW: 6 s.

// Ventilador DC con encoder y puente H.
constexpr uint8_t FAN_IN_1 = 25;
constexpr uint8_t FAN_IN_2 = 26;
constexpr uint8_t FAN_CHANNEL_1 = 0;
constexpr uint8_t FAN_CHANNEL_2 = 1;
constexpr ledc_timer_t FAN_TIMER = LEDC_TIMER_0;
constexpr float FAN_THRESHOLD = 56.0f;
constexpr float FAN_TARGET_RPM = 120.0f; // Valor de prueba; ajustar al ventilador.
constexpr float FAN_DIRECTION = 1.0f;    // Cambiar a -1.0f para invertir giro.
constexpr uint8_t ENCODER_A = 36;
constexpr uint8_t ENCODER_B = 39;
constexpr float PPR = 495.45f;
constexpr float DEGREES_PER_EDGE = 360.0f / (2.0f * PPR);
constexpr int64_t PID_DT_US = 20000LL;
constexpr float RPM_FILTER_ALPHA = 0.2f;
constexpr float KP = 0.3f;
constexpr float KI = 4.6f;
constexpr float KD = 0.0f;

// Buzzer PASIVO: red BUZZER del esquema -> IO19 (pin fisico 31).
// Canal 3 / TIMER_2: cambiar de nota no altera bomba ni ventilador.
constexpr gpio_num_t BUZZER_PIN = GPIO_NUM_19;
constexpr uint8_t BUZZER_CHANNEL = 3;
constexpr ledc_timer_t BUZZER_TIMER = LEDC_TIMER_2;

// {frecuencia Hz, duracion ms}; frecuencia 0 = silencio.
// Do5 - Mi5 - Sol5 - Do6, con pausas: 760 ms en total.
// Arreglo estatico: permanece valido mientras Buzzer lo reproduce.
static constexpr Buzzer::Note RESULT_MELODY[] = {
    {523, 120},
    {0,    40},
    {659, 120},
    {0,    40},
    {784, 120},
    {0,    40},
    {1047, 280}
};
constexpr std::size_t RESULT_MELODY_SIZE =
    sizeof(RESULT_MELODY) / sizeof(RESULT_MELODY[0]);

// Sensor de color en la slave. GPIO21 sigue reservado para la bomba.
constexpr gpio_num_t COLOR_SDA_PIN = GPIO_NUM_23;
constexpr gpio_num_t COLOR_SCL_PIN = GPIO_NUM_22;
constexpr i2c_port_t COLOR_I2C_PORT = I2C_NUM_0;
constexpr int COLOR_I2C_HZ = 100000;
constexpr int64_t COLOR_READ_INTERVAL_US = 500000LL;
constexpr int64_t COLOR_TIMEOUT_US = 60000000LL;
constexpr unsigned COLOR_STABLE_READINGS = 3;
constexpr uint16_t COLOR_MIN_CLEAR = 200;
// Rangos EXACTOS del programa de color que ya funciono con tu amigo.
static rgb_sensor::Range COLOR_RED_RANGE = {62,72, 13,22, 11,21};
static rgb_sensor::Range COLOR_GREEN_RANGE = {25,33, 41,49, 23,30};
enum class ViscosityMode { NONE, LOW, HIGH };

constexpr int64_t ACTION_TIMEOUT_US=60000000LL;

enum class Action { IDLE, SELECT_COLOR, DOWN, UP, DOSE, BEEP, CLEAN_MOVE, WASH, DRY, HOME, ERROR, NONE };
// Valida el orden de las operaciones; la master gobierna la secuencia completa.
enum class NextCommand { START, DOWN, UP, DOSE, BEEP, CLEAN_MOVE, WASH, DRY, HOME };

static_assert(COLOR_SDA_PIN != PUMP_PIN && COLOR_SCL_PIN != PUMP_PIN,
              "I2C no debe usar el pin de bomba");
static_assert(COLOR_STABLE_READINGS > 0 && COLOR_TIMEOUT_US <= ACTION_TIMEOUT_US,
              "Revisar limites de deteccion de color");
static_assert(NUM_STEPS_1 > 0 && NUM_STEPS_2 > 0 && NUM_STEPS_WATER > 0,
              "Los recorridos deben ser positivos");
static_assert(NUM_STEPS_DRY == NUM_STEPS_WATER,
              "Esta secuencia requiere volver a la misma altura de traslado");
static_assert(PUMP_DUTY >= 0.0f && PUMP_DUTY <= 100.0f, "Duty invalido");
static_assert(FAN_TIMER == LEDC_TIMER_0,
              "Corregir primero el paso de argumentos de H_bridge::setup para cambiar timer");

static_assert(BUZZER_CHANNEL != FAN_CHANNEL_1 &&
              BUZZER_CHANNEL != FAN_CHANNEL_2 && BUZZER_CHANNEL != PUMP_CHANNEL,
              "El buzzer necesita un canal libre");
static_assert(BUZZER_TIMER != FAN_TIMER && BUZZER_TIMER != PUMP_TIMER,
              "El buzzer necesita su propio timer para cambiar notas");

#endif // VISCOMETER_SLAVE_DEFINITIONS_H
