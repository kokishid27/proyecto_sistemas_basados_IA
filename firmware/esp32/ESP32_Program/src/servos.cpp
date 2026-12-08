/***************************************************************************************************************************
 * FileName:     servos.cpp
 * Description:  Tarea de FreeRTOS que mueve los servos poco a poco hacia el objetivo y avisa al llegar.
 **************************************************************************************************************************/
#include "servos.h"
#include "config.h"
#include "mqtt_cliente.h"   // mqtt_responder(): manda ACK / LISTO / POS a la Raspi

// ------------------------------------------------------------------ PWM de servos (LEDC)
// Sin librería: se usa el PWM del ESP32 directamente. Mismo rango de pulso que ESP32Servo
// (544-2400 us para 0-180 grados), así la calibración del programa de prueba sigue igual.
#define SERVO_FREQ_HZ    50
#define SERVO_RES_BITS   14
#define SERVO_PULSO_MIN  544.0f
#define SERVO_PULSO_MAX  2400.0f

/**
 * @brief Conecta un servo al pin correspondiente usando el PWM del ESP32
 * @param i Índice del servo (0 a NUM_SERVOS-1)
 * @note Esta función se llama desde la tareaServos() y no debe llamarse directamente desde el programa principal
 * @note Compilación condicional según la versión de Arduino-ESP32: a partir de la 3.0 se usa ledcAttach() en lugar de ledcSetup() + ledcAttachPin()
 */
static void servo_conectar(int i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PINES_SERVOS[i], SERVO_FREQ_HZ, SERVO_RES_BITS);
#else
    ledcSetup(i, SERVO_FREQ_HZ, SERVO_RES_BITS);      // canal LEDC = número de servo (0..5)
    ledcAttachPin(PINES_SERVOS[i], i);
#endif
}

/**
 * @brief Escribe un ángulo en un servo
 * @param i Índice del servo (0 a NUM_SERVOS-1)
 * @param angulo Ángulo en grados (0 a 180)
 * @note Esta función se llama desde la tareaServos() y no debe llamarse directamente desde el programa principal
 */
static void servo_escribir(int i, float angulo) {
    angulo = constrain(angulo, 0.0f, 180.0f);
    float pulso_us = SERVO_PULSO_MIN + (SERVO_PULSO_MAX - SERVO_PULSO_MIN) * angulo / 180.0f;
    // Convierte el pulso en microsegundos a un valor de duty cycle para el PWM del ESP32
    uint32_t duty = (uint32_t)(pulso_us / (1000000.0f / SERVO_FREQ_HZ) * ((1 << SERVO_RES_BITS) - 1));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PINES_SERVOS[i], duty);
#else
    ledcWrite(i, duty);
#endif
}

/**
 * @brief Estructura para enviar ángulos objetivo a los servos
 */
typedef struct {
    float objetivos[NUM_SERVOS];
} MensajeAngulos;

// Cola para enviar comandos de ángulos a la tarea de servos
static QueueHandle_t colaServos;              // 1 elemento: siempre gana el comando más reciente

// Ángulos actuales y objetivo de los servos, paso de suavizado y estado del brazo
static float angulosActuales[NUM_SERVOS];
static float angulosObjetivo[NUM_SERVOS];
static volatile float pasoSuavizado = PASO_SUAVIZADO_INICIAL;
static volatile bool brazoEnPosicion = true;

// ---------------------------------------------------------------------------- movimiento

/**
 * @brief Mueve los servos suavemente hacia el objetivo, paso a paso
 * @note Esta función se llama desde la tareaServos() y no debe llamarse directamente desde el programa principal
 */
static void moverServosSuavemente() {
    // Mueve cada servo un paso hacia el objetivo, si no ha llegado aún
    bool posicionCompleta = true;
    for (int i = 0; i < NUM_SERVOS; i++) {
        float error = angulosObjetivo[i] - angulosActuales[i];
        if (fabsf(error) > pasoSuavizado) {
            posicionCompleta = false;
            angulosActuales[i] += (error > 0) ? pasoSuavizado : -pasoSuavizado;
        } else {
            angulosActuales[i] = angulosObjetivo[i];
        }
        servo_escribir(i, angulosActuales[i]);
    }
    brazoEnPosicion = posicionCompleta;
}

/**
 * @brief Envía un conjunto de ángulos objetivo a los servos
 * @param angulos Array con los ángulos objetivo (0 a 180)
 * @note Esta función se llama desde la tareaServos() y no debe llamarse directamente desde el programa principal
 */
static void enviarObjetivo(const float angulos[NUM_SERVOS]) {
    MensajeAngulos msj;
    for (int i = 0; i < NUM_SERVOS; i++) {
        msj.objetivos[i] = constrain(angulos[i], LIM_MIN[i], LIM_MAX[i]);
    }
    // Enviar a la cola: si ya hay un mensaje, se sobrescribe con el nuevo
    xQueueOverwrite(colaServos, &msj);
}

/**
 * @brief Tarea para controlar los servos
 * @param parameter Parámetro de la tarea
 * @note Esta función se ejecuta en segundo plano y mueve los servos hacia el objetivo paso a paso
 * @note No debe llamarse directamente desde el programa principal
 */
static void tareaServos(void *parameter) {
    MensajeAngulos msj;
    bool movimientoPendiente = false;

    while (true) {
        if (xQueueReceive(colaServos, &msj, 0) == pdTRUE) {
            for (int i = 0; i < NUM_SERVOS; i++) angulosObjetivo[i] = msj.objetivos[i];
            movimientoPendiente = true;
            brazoEnPosicion = false;
        }

        moverServosSuavemente();

        // Si había un movimiento pendiente y ya hemos llegado a la posición, avisamos con LISTO
        if (movimientoPendiente && brazoEnPosicion) {
            mqtt_responder("LISTO");
            movimientoPendiente = false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// --------------------------------------------------------------------------- API pública

void servos_iniciar() {
    for (int i = 0; i < NUM_SERVOS; i++) {
        angulosActuales[i] = constrain(POSICION_INICIAL[i], LIM_MIN[i], LIM_MAX[i]);
        angulosObjetivo[i] = angulosActuales[i];
        Serial.printf("[SERVOS] S%d en pin %d...", i + 1, PINES_SERVOS[i]);
        servo_conectar(i);
        servo_escribir(i, angulosActuales[i]);
        Serial.println(" ok");
    }
    colaServos = xQueueCreate(1, sizeof(MensajeAngulos));

    // Núcleo 1 con prioridad mayor que loop(): la voz no frena el movimiento
    xTaskCreatePinnedToCore(tareaServos, "Servos", 4096, NULL, 3, NULL, 1);
    Serial.println("[SERVOS] Listos en la posición inicial");
}

void servos_procesar_comando(const char *linea) {
    switch (linea[0]) {
        // Comando A,a1,a2,a3,a4,a5,a6: mover a esos ángulos
        case 'A': {
            float a[NUM_SERVOS];
            int leidos = sscanf(linea, "A,%f,%f,%f,%f,%f,%f", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]);
            if (leidos == NUM_SERVOS) {
                enviarObjetivo(a);
                mqtt_responder("ACK");
            } else {
                mqtt_responder("ERR,se esperaban 6 angulos");
            }
            break;
        }
        // Comando H: ir a la posición inicial
        case 'H':
            enviarObjetivo(POSICION_INICIAL);
            mqtt_responder("ACK");
            break;
        // Comando V,paso: velocidad de movimiento (grados cada 20 ms)
        case 'V': {
            float paso;
            if (sscanf(linea, "V,%f", &paso) == 1 && paso > 0.0f && paso <= 10.0f) {
                pasoSuavizado = paso;
                mqtt_responder("ACK");
            } else {
                mqtt_responder("ERR,paso debe estar entre 0 y 10");
            }
            break;
        }
        // Comando P: ángulos actuales
        case 'P': {
            char buf[72];
            snprintf(buf, sizeof(buf), "POS,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f",
                     angulosActuales[0], angulosActuales[1], angulosActuales[2],
                     angulosActuales[3], angulosActuales[4], angulosActuales[5]);
            mqtt_responder(buf);
            break;
        }
        default:
            mqtt_responder("ERR,comando desconocido");
            break;
    }
}

bool servos_en_movimiento() {
    return !brazoEnPosicion;
}
