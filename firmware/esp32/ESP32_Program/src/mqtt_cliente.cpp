/***************************************************************************************************************************
 * FileName:     mqtt_cliente.cpp
 * Description:  Conexión WiFi/MQTT, publicación de comandos de voz y respuestas del brazo,
 *               y recepción de comandos para los servos.
 **************************************************************************************************************************/
#include "mqtt_cliente.h"
#include "config.h"
#include "servos.h"
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#define LARGO_RESPUESTA 72

typedef struct {
    char  cmd[16];   // "cono", "caja" o "bloque"
    float conf;      // 0.0 a 1.0
} VozEvento;

static WiFiClient   espClient;
static PubSubClient client(espClient);

static QueueHandle_t colaVoz;         // VozEvento   -> publicar en TOPIC_VOZ_CMD
static QueueHandle_t colaRespuestas;  // char[72]    -> publicar en TOPIC_BRAZO_ESTADO

// Confirmación por eco: la ESP32 también escucha su propio tópico de voz
static volatile bool esperandoEco = false;
// Carga útil del último comando de voz publicado, para comparar con el eco recibido
static char ultimoPayload[96];
static unsigned long tiempoEnvio = 0;
static const unsigned long TIMEOUT_ECO_MS = 5000;

static volatile uint32_t eventosDescartados = 0;

// ------------------------------------------------------------------------ mensajes entrantes
// Se ejecuta dentro de client.loop() (tarea MQTT)
static void alRecibirMensaje(char *topic, byte *payload, unsigned int length) {
    char mensaje[128];
    size_t len = (length < sizeof(mensaje) - 1) ? length : sizeof(mensaje) - 1;
    memcpy(mensaje, payload, len);
    mensaje[len] = '\0';

    if (strcmp(topic, TOPIC_BRAZO_CMD) == 0) {
        servos_procesar_comando(mensaje);
    } else if (strcmp(topic, TOPIC_VOZ_CMD) == 0) {
        if (esperandoEco && strcmp(mensaje, ultimoPayload) == 0) {
            esperandoEco = false;
            Serial.println("[MQTT] Eco recibido: el broker distribuyo el comando de voz");
        }
    }
}

// ------------------------------------------------------------------------------ conexión

/**
 * @brief Reconecta al broker MQTT si no está conectado
 * @note Esta función se llama desde la tareaMQTT() y no debe llamarse directamente desde el programa principal
 */
static void reconectarMQTT() {
    static unsigned long ultimoIntento = 0;
    if (millis() - ultimoIntento < 3000) return;
    ultimoIntento = millis();

    if (client.connected() || WiFi.status() != WL_CONNECTED) return;

    String clientId = "ESP32S3-Robot-" + WiFi.macAddress();   // ID único por MAC
    Serial.print("[MQTT] Conectando al broker... ");

    // "Last Will": si la ESP32 se desconecta, el broker publica OFFLINE por ella
    if (client.connect(clientId.c_str(), MQTT_USUARIO, MQTT_CLAVE,
                       TOPIC_BRAZO_CONEXION, 1, true, "OFFLINE")) {
        client.subscribe(TOPIC_BRAZO_CMD, 1);
        client.subscribe(TOPIC_VOZ_CMD, 0);                   // para el eco
        client.publish(TOPIC_BRAZO_CONEXION, "ONLINE", true);
        Serial.println("conectado.");
    } else {
        // rc=5 -> usuario/contraseña incorrectos ; rc=-2 -> no encuentra el broker (IP o red)
        Serial.printf("error rc=%d\n", client.state());
    }
}

/**
 * @brief Tarea que maneja la conexión WiFi y la reconexión automática
 * @note Esta tarea se ejecuta en segundo plano y mantiene la conexión WiFi activa
 * @note No debe llamarse directamente desde el programa principal
 */
static void tareaWiFi(void *pvParameters) {
    // Configuración inicial de WiFi
    // La ESP32 se conecta como cliente (STA) a la red WiFi definida en config.h
    WiFi.mode(WIFI_STA);
    while (true) {
        if (WiFi.status() != WL_CONNECTED) {
            WiFi.begin(WIFI_SSID, WIFI_PASS);
            int intentos = 0;
            while (WiFi.status() != WL_CONNECTED && intentos < 20) {
                vTaskDelay(pdMS_TO_TICKS(500));
                intentos++;
            }
            if (WiFi.status() == WL_CONNECTED) {
                Serial.printf("[WiFi] Conectado. IP: %s\n", WiFi.localIP().toString().c_str());
            } else {
                Serial.println("[WiFi] Sin conexion, reintentando...");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

/**
 * @brief Tarea que maneja la conexión MQTT y la publicación de mensajes
 * @note Esta tarea se ejecuta en segundo plano y mantiene la conexión MQTT activa  
 * @note No debe llamarse directamente desde el programa principal
 */
static void tareaMQTT(void *pvParameters) {
    VozEvento ev;
    char respuesta[LARGO_RESPUESTA];

    // Configuración inicial del cliente MQTT
    espClient.setTimeout(3);
    // Configuración del cliente MQTT
    client.setServer(MQTT_HOST, MQTT_PORT);
    // Configuración de keep-alive, timeout y tamaño de buffer
    client.setKeepAlive(15);
    client.setSocketTimeout(3);
    client.setBufferSize(256);
    // Configuración de la función de callback para mensajes entrantes
    client.setCallback(alRecibirMensaje);

    while (true) {
        if (!client.connected()) reconectarMQTT();
        client.loop();

        // 1) Comandos de voz
        while (xQueueReceive(colaVoz, &ev, 0) == pdTRUE) {
            if (!client.connected()) {
                eventosDescartados++;
                Serial.println("[MQTT] Sin conexion: comando de voz descartado");
                continue;
            }
            JsonDocument doc;
            doc["cmd"]  = ev.cmd;
            doc["conf"] = (int)(ev.conf * 100.0f + 0.5f);
            serializeJson(doc, ultimoPayload, sizeof(ultimoPayload));
            client.publish(TOPIC_VOZ_CMD, ultimoPayload);
            esperandoEco = true;
            tiempoEnvio = millis();
            Serial.printf("[MQTT] Voz publicada: %s\n", ultimoPayload);
        }

        // 2) Respuestas del brazo (ACK, LISTO, POS, ERR)
        while (xQueueReceive(colaRespuestas, respuesta, 0) == pdTRUE) {
            if (client.connected()) client.publish(TOPIC_BRAZO_ESTADO, respuesta);
        }

        if (esperandoEco && (millis() - tiempoEnvio > TIMEOUT_ECO_MS)) {
            Serial.println("[MQTT] Advertencia: sin eco del ultimo comando de voz");
            esperandoEco = false;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void mqtt_iniciar() {
    // Crear colas y tareas
    colaVoz = xQueueCreate(5, sizeof(VozEvento));
    colaRespuestas = xQueueCreate(10, LARGO_RESPUESTA);
    xTaskCreatePinnedToCore(tareaWiFi, "WiFi", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(tareaMQTT, "MQTT", 6144, NULL, 2, NULL, 0);
}


void mqtt_publicar_voz(const char *comando, float conf) {
    VozEvento ev;
    strncpy(ev.cmd, comando, sizeof(ev.cmd) - 1);
    ev.cmd[sizeof(ev.cmd) - 1] = '\0';
    ev.conf = conf;
    if (xQueueSend(colaVoz, &ev, 0) != pdPASS) {
        eventosDescartados++;
        Serial.println("[MQTT] Cola de voz llena: comando descartado");
    }
}

void mqtt_responder(const char *texto) {
    char buf[LARGO_RESPUESTA];
    strncpy(buf, texto, LARGO_RESPUESTA - 1);
    buf[LARGO_RESPUESTA - 1] = '\0';
    if (colaRespuestas != NULL) xQueueSend(colaRespuestas, buf, 0);
    Serial.printf("[BRAZO] %s\n", buf);
}

bool mqtt_conectado() {
    return client.connected();
}
