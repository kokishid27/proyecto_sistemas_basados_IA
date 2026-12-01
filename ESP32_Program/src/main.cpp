/***************************************************************************************************************************
 * FileName:     main.cpp
 * Processor:    Tensilica Xtensa LX7 (ESP32-S3)
 * Board:        ESP32-S3 Dual USB C
 * Company:      TecNM /IT Chihuahua
 * Description:  Reconocimiento de voz (Edge Impulse) en ESP32-S3 con micrófono I2S.
 *               Publica por MQTT el comando detectado (cono, caja, bloque) hacia el broker.
 * Authors:      Jorge Hernández, Diego Sáenz, Ana Cardona
 * Created on:   20 nov. 2026
 * updated:      01/12/2026
 **************************************************************************************************************************/
/**************************************************************************************************************************
 * Copyright (C) 2026 by Jorge Hernández, Diego Sáenz, Ana Cardona - TecNM /IT Chihuahua
 *
 * Se permite la redistribucion, modificacion o uso de este software en formato fuente o binario
 * siempre que los archivos mantengan estos derechos de autor.
 * Los usuarios pueden modificar esto y usarlo para aprender sobre el campo de software embebido.
 * Jorge Hernández, Diego Sáenz, Ana Cardona y el TecNM /IT Chihuahua no son responsables del mal uso de este material.
 **************************************************************************************************************************/

// Si esta línea está ACTIVA se compila solo el modo de CAPTURA de audio (para recolectar datos).
// Si está COMENTADA se compila el modo de INFERENCIA + MQTT.
// #define MAIN_CAPTURA_H

// **************** Librerías **********************
#include <Arduino.h>
#include <ESP_I2S.h>
#include <reconocimiento_de_voz_robot_inferencing.h>
#include <WiFi.h>
#include <PubSubClient.h>   // Cliente MQTT para conectarse al broker, publicar y suscribirse
#include <ArduinoJson.h>    // Construcción de mensajes 

// *************** Definición de pines *******************
#define I2S_WS  4   // Asignación de canal (derecho/izquierdo)
#define I2S_SD  5   // Entrada de datos desde el micrófono
#define I2S_SCK 6   // Pin de reloj

// Crear el objeto I2S
I2SClass i2s;

#define NUM_SAMPLES 128

#ifdef MAIN_CAPTURA_H
// ================= MODO CAPTURA DE AUDIO =================
int16_t sBuffer[NUM_SAMPLES];

void setup() {
    Serial.begin(921600);
    delay(1000);

    // Asignar los pines (BCLK/SCK, WS/LRC, DOUT, DIN/SD, MCLK)
    i2s.setPins(I2S_SCK, I2S_WS, -1, I2S_SD);

    // Iniciar el bus I2S en modo estándar (16kHz, 16 bits, Mono, Canal Izquierdo)
    if (!i2s.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
        Serial.println("Error al iniciar el bus I2S");
        while (1);
    }
}

void loop() {
    size_t bytesRead = i2s.readBytes((char *)sBuffer, sizeof(sBuffer));
    if (bytesRead > 0) {
        // Envía los bytes crudos directamente por USB
        Serial.write((uint8_t *)sBuffer, bytesRead);
    }
}

#else
// ================= MODO INFERENCIA (EDGE IMPULSE) + MQTT =================

// ==================== CONFIGURACIÓN DE RED Y BROKER ====================
const char* ssid     = "Lab_Electronica2";                    // Nombre de la red WiFi
const char* password = "soyelectronico2026";                    // Contraseña de la red WiFi

// Para pruebas, broker público. Para el proyecto real, IP de la Raspberry Pi
const char* mqtt_server = "mqtt-dashboard.com";
const int   mqtt_port   = 1883;
const char* mqtt_user   = "brazo";                 // Sin usuario en el broker de pruebas
const char* mqtt_passwd = "Dasd234";                 // Sin contraseña en el broker de pruebas

// Tópicos a publicar
const char* mqtt_topic_cmd    = "tecnm/itchihuahua/equipo8/voz/comando";
const char* mqtt_topic_status = "tecnm/itchihuahua/equipo8/voz/estado";

WiFiClient   espClient;
PubSubClient client(espClient);

// ==================== PARÁMETROS DE DETECCIÓN ====================
#define EI_CLASSIFIER_SLICES_PER_MODEL_WINDOW 4
#define HPF_CUTOFF_HZ 70.0f                   // Elimina DC offset y ruido grave sin afectar la voz

const float  CONF_MIN    = 0.70f;  // Confianza mínima para aceptar un comando
const uint32_t WAIT_MS = 2000; // Una palabra puede llegar a disparar inferencias seguidas

// ==================== ESTRUCTURAS ====================
typedef struct {
    int16_t *buffers[2];
    uint8_t  buf_select;
    volatile uint8_t buf_ready;
    uint32_t buf_count;
    uint32_t n_samples;
    volatile uint32_t overrun_count; // Contador de veces que se llenó un buffer sin haber leído el anterior
} inference_t;

// Evento que viaja por queueMQTT desde loop() hasta TaskMQTT
typedef struct {
    char  cmd[16];   // "cono", "caja" o "bloque"
    float conf;      // 0.0 a 1.0
} VozEvento;

// ==================== VARIABLES GLOBALES ====================
static inference_t inference;
static bool record_status = true;
static bool debug_nn = false;

QueueHandle_t queueMQTT;

static uint32_t cmd_seq = 0;     // Contador de comandos publicados
static uint32_t last_pub_ms = 0; // Marca de tiempo de la última publicación

// Confirmación por eco (QoS 0 no devuelve acuse; el ESP32 se suscribe a su propio tópico)
volatile bool esperandoConfirmacion = false;
char ultimoPayloadEnviado[96];
unsigned long tiempoEnvio = 0;
const unsigned long TIMEOUT_CONFIRMACION_MS = 5000;

// Métricas
volatile uint32_t eventosDescartadosMQTT = 0;

// Variables de estado del filtro pasa-altas IIR (1er orden)
static float hpf_alpha = 0.0f;
static float hpf_prev_x = 0.0f;
static float hpf_prev_y = 0.0f;

// ==================== FILTRO PASA-ALTAS ====================
static void hpf_init(float cutoff_hz, float sample_rate_hz) {
    float dt = 1.0f / sample_rate_hz;
    float rc = 1.0f / (2.0f * PI * cutoff_hz);
    hpf_alpha = rc / (rc + dt);
    hpf_prev_x = 0.0f;
    hpf_prev_y = 0.0f;
}

static inline int16_t hpf_process(int16_t sample) {
    float x = (float)sample;
    float y = hpf_alpha * (hpf_prev_y + x - hpf_prev_x);
    hpf_prev_x = x;
    hpf_prev_y = y;

    // Saturación para mantener dentro del rango int16_t
    if (y > 32767.0f) return 32767;
    if (y < -32768.0f) return -32768;
    return (int16_t)y;
}

// ==================== CAPTURA DE AUDIO ====================
static void audio_inference_callback(uint32_t n_bytes, int16_t *sampleBuffer) {
    for (uint32_t i = 0; i < (n_bytes >> 1); i++) {
        // Filtrar cada muestra antes de guardarla en el buffer de inferencia
        int16_t filtered_sample = hpf_process(sampleBuffer[i]);
        inference.buffers[inference.buf_select][inference.buf_count++] = filtered_sample;

        if (inference.buf_count >= inference.n_samples) {
            // Si buf_ready sigue en 1 aquí, significa que el loop() aún no termina la inferencia anterior
            if (inference.buf_ready == 1) {

                inference.overrun_count = inference.overrun_count + 1;
            }

            inference.buf_select ^= 1;
            inference.buf_count = 0;
            inference.buf_ready = 1;
        }
    }
}

static void capture_samples(void *arg) {
    int16_t sampleBuffer[NUM_SAMPLES];

    while (record_status) {
        size_t bytesRead = i2s.readBytes((char *)sampleBuffer, sizeof(sampleBuffer));

        if (bytesRead > 0) {
            audio_inference_callback(bytesRead, sampleBuffer);
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    vTaskDelete(NULL);
}

static bool microphone_inference_start(void) {
    inference.buffers[0] = (int16_t *)malloc(EI_CLASSIFIER_SLICE_SIZE * sizeof(int16_t));
    if (inference.buffers[0] == NULL) {
        return false;
    }

    inference.buffers[1] = (int16_t *)malloc(EI_CLASSIFIER_SLICE_SIZE * sizeof(int16_t));
    if (inference.buffers[1] == NULL) {
        free(inference.buffers[0]);
        return false;
    }

    inference.buf_select = 0;
    inference.buf_count = 0;
    inference.n_samples = EI_CLASSIFIER_SLICE_SIZE;
    inference.buf_ready = 0;
    inference.overrun_count = 0;
    record_status = true;

    BaseType_t res = xTaskCreatePinnedToCore(
        capture_samples,
        "CaptureSamples",
        4096,
        NULL,
        10,
        NULL,
        0
    );

    return (res == pdPASS);
}

static bool microphone_inference_record(void) {
    while (inference.buf_ready == 0) {
        delay(1);
    }
    inference.buf_ready = 0;
    return true;
}

static int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr) {
    numpy::int16_to_float(&inference.buffers[inference.buf_select ^ 1][offset], out_ptr, length);
    return 0;
}

// ==================== MQTT ====================

// Se ejecuta cuando llega un mensaje al tópico suscrito (el mismo donde se publica).
// Si coincide con el último enviado, el broker sí distribuyó el mensaje.
void mqttCallback(char* topic, byte* payload, unsigned int length) {
    char mensaje[96];
    size_t len = (length < sizeof(mensaje) - 1) ? length : sizeof(mensaje) - 1;
    memcpy(mensaje, payload, len);
    mensaje[len] = '\0';

    if (esperandoConfirmacion && strcmp(mensaje, ultimoPayloadEnviado) == 0) {
        esperandoConfirmacion = false;
        Serial.println("[MQTT] Confirmacion recibida: el broker distribuyo el mensaje.");
    }
}

void reconnectMQTT() {
    static unsigned long lastAttempt = 0;
    unsigned long ahora = millis();
    if (ahora - lastAttempt < 5000) return;
    lastAttempt = ahora;

    if (client.connected()) return;

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[MQTT] Sin WiFi, omitiendo reconexion.");
        return;
    }

    // ID único por MAC (evita que dos clientes con el mismo ID se expulsen entre sí)
    String clientId = "ESP32S3-Voz-" + WiFi.macAddress();

    Serial.print("Intentando conectar a MQTT... ");
    // si el ESP32 se cae, el broker publica "offline
    if (client.connect(clientId.c_str(), mqtt_user, mqtt_passwd,
                       mqtt_topic_status, 0, true, "offline")) {
        Serial.println("Conexion exitosa.");
        client.subscribe(mqtt_topic_cmd); // Para recibir el eco de confirmación
        client.publish(mqtt_topic_status, "online", true); // Estado retenido
    } else {
        Serial.print("Error rc=");
        Serial.println(client.state());
    }
}

// ==================== TAREAS DE FREERTOS ====================

// Mantiene la conexión WiFi
void TaskWIFI(void *pvParameters) {
    while (1) {
        if (WiFi.status() != WL_CONNECTED) {
            WiFi.begin(ssid, password);
            int intentos = 0;
            while (WiFi.status() != WL_CONNECTED && intentos < 20) {
                vTaskDelay(pdMS_TO_TICKS(500));
                intentos++;
            }
            if (WiFi.status() == WL_CONNECTED) {
                Serial.printf("[WiFi] Conectado. IP: %s\n", WiFi.localIP().toString().c_str());
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

// Mantiene la conexión MQTT y publica los comandos que deja loop() en la cola
void TaskMQTT(void *pvParameters) {
    VozEvento ev;

    espClient.setTimeout(3);
    client.setServer(mqtt_server, mqtt_port);
    client.setKeepAlive(15);
    client.setSocketTimeout(3);
    client.setBufferSize(256);
    client.setCallback(mqttCallback);

    while (1) {
        if (!client.connected()) {
            reconnectMQTT();
        }
        client.loop();   // Procesa mensajes entrantes y mantiene el keep-alive

        if (xQueueReceive(queueMQTT, &ev, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (client.connected()) {
                JsonDocument doc;
                doc["cmd"]  = ev.cmd;
                doc["conf"] = (int)(ev.conf * 100.0f + 0.5f); // Porcentaje de confianza

                char payload[96];
                serializeJson(doc, payload, sizeof(payload));

                client.publish(mqtt_topic_cmd, payload);

                strncpy(ultimoPayloadEnviado, payload, sizeof(ultimoPayloadEnviado) - 1);
                ultimoPayloadEnviado[sizeof(ultimoPayloadEnviado) - 1] = '\0';
                esperandoConfirmacion = true;
                tiempoEnvio = millis();

                Serial.printf("[MQTT] Publicado: %s\n", payload);
            } else {
                // Un comando de voz viejo no sirve: se descarta, no se reencola
                eventosDescartadosMQTT++;
                Serial.println("[MQTT] Sin conexion. Comando descartado.");
            }
        }

        // Si pasó el timeout sin recibir el eco, solo se registra una advertencia
        if (esperandoConfirmacion && (millis() - tiempoEnvio > TIMEOUT_CONFIRMACION_MS)) {
            Serial.println("[MQTT] Advertencia: sin confirmacion del ultimo mensaje publicado.");
            esperandoConfirmacion = false;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ==================== SETUP ====================
void setup() {
    Serial.begin(921600);
    delay(1000);

    // 1. Asignar los pines (BCLK/SCK, WS/LRC, DOUT, DIN/SD, MCLK)
    i2s.setPins(I2S_SCK, I2S_WS, -1, I2S_SD);

    // 2. Iniciar el bus I2S con la misma configuración de captura (16kHz, 16 bits, Mono, Izquierdo)
    if (!i2s.begin(I2S_MODE_STD, EI_CLASSIFIER_FREQUENCY, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
        Serial.println("Error al iniciar el bus I2S");
        while (1);
    }

    // 3. Inicializar el filtro pasa-altas antes de arrancar la captura de audio
    hpf_init(HPF_CUTOFF_HZ, (float)EI_CLASSIFIER_FREQUENCY);

    // 4. Inicializar el clasificador continuo y la tarea de captura en segundo plano
    run_classifier_init();

    if (!microphone_inference_start()) {
        Serial.println("Error al reservar memoria para la inferencia");
        while (1);
    }

    // 5. Cola y tareas de red (la inferencia nunca espera a la red)
    queueMQTT = xQueueCreate(5, sizeof(VozEvento));

    xTaskCreatePinnedToCore(TaskWIFI, "WiFi", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(TaskMQTT, "MQTT", 4096, NULL, 2, NULL, 0);

    // Cálculo del tiempo máximo disponible antes de que se llene un búfer
    float window_ms = ((float)EI_CLASSIFIER_SLICE_SIZE / (float)EI_CLASSIFIER_FREQUENCY) * 1000.0f;
    Serial.printf("Inferencia de voz iniciada. Escuchando. Buffer: %d muestras (%.1f ms por ventana)\n",
                  EI_CLASSIFIER_SLICE_SIZE, window_ms);
}

// ==================== LOOP ====================
void loop() {
    if (!microphone_inference_record()) {
        return;
    }

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_SLICE_SIZE;
    signal.get_data = &microphone_audio_signal_get_data;
    ei_impulse_result_t result = { 0 };

    // --- INICIO DE MEDICIÓN ---
    uint32_t t_start = micros();

    EI_IMPULSE_ERROR r = run_classifier_continuous(&signal, &result, debug_nn);

    uint32_t t_total_us = micros() - t_start;
    // --- FIN DE MEDICIÓN ---

    if (r != EI_IMPULSE_OK) {
        Serial.printf("Error en el clasificador (%d)\n", r);
        return;
    }

    // Revisa si durante la ejecución de run_classifier_continuous se volvió a llenar otro búfer
    bool had_overrun = (inference.buf_ready == 1) || (inference.overrun_count > 0);

    float max_val = 0.0f;
    const char *detected_label = "";

    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
        if (result.classification[ix].value > max_val) {
            max_val = result.classification[ix].value;
            detected_label = result.classification[ix].label;
        }
    }

    // Acepta solo comandos con confianza suficiente, ignora ruido/desconocido
    // y respeta el enfriamiento para no publicar la misma palabra varias veces
    if (max_val >= CONF_MIN &&
        strcmp(detected_label, "noise") != 0 &&
        strcmp(detected_label, "unknown") != 0 &&
        (millis() - last_pub_ms) > WAIT_MS) {

        last_pub_ms = millis();
        Serial.printf("Comando detectado: %s (%.2f%%)\n", detected_label, max_val * 100.0f);

        VozEvento ev;
        strncpy(ev.cmd, detected_label, sizeof(ev.cmd) - 1);
        ev.cmd[sizeof(ev.cmd) - 1] = '\0';
        ev.conf = max_val;

        if (xQueueSend(queueMQTT, &ev, 0) != pdPASS) {
            eventosDescartadosMQTT++;
            Serial.println("[QUEUE ERROR] queueMQTT saturada. Comando descartado.");
        }
    }
}

#endif // MAIN_CAPTURA_H