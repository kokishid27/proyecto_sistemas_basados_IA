/***************************************************************************************************************************
 * FileName:     main.cpp
 * Processor:    Tensilica Xtensa LX7 (ESP32-S3)
 * Board:        ESP32-S3 Dual USB C
 * Company:      TecNM /IT Chihuahua
 * Description:  Robot con reconocimiento de voz (Edge Impulse) + MQTT + brazo de 6 servos.
 *               - La voz detecta "cono", "caja" o "bloque" y lo publica por MQTT.
 *               - La Raspberry Pi (YOLO + cinemática inversa) responde con los ángulos.
 *               - Esta misma ESP32 mueve los servos.
 *
 *               Archivos:
 *                 include/config.h          red, broker, tópicos, pines, límites, posición inicial
 *                 src/voz.cpp               micrófono I2S + filtro + Edge Impulse
 *                 src/mqtt_cliente.cpp      WiFi + MQTT (publica voz, recibe comandos del brazo)
 *                 src/servos.cpp            movimiento de los servos
 *
 * Authors:      Jorge Hernández, Diego Sáenz, Ana Cardona
 * Created on:   20 nov. 2026
 * updated:      02/12/2026
 **************************************************************************************************************************/
/**************************************************************************************************************************
 * Copyright (C) 2026 by Jorge Hernández, Diego Sáenz, Ana Cardona - TecNM /IT Chihuahua
 *
 * Se permite la redistribucion, modificacion o uso de este software en formato fuente o binario
 * siempre que los archivos mantengan estos derechos de autor.
 * Los usuarios pueden modificar esto y usarlo para aprender sobre el campo de software embebido.
 * Jorge Hernández, Diego Sáenz, Ana Cardona y el TecNM /IT Chihuahua no son responsables del mal uso de este material.
 **************************************************************************************************************************/

#include <Arduino.h>
#include "config.h"
#include "voz.h"
#include <Network.h>
#include <WiFi.h>

#ifdef MODO_CAPTURA
// ======================= MODO CAPTURA DE AUDIO (dataset) =======================
void setup() {
    Serial.begin(921600);
    delay(1000);
    voz_captura_iniciar();
}

void loop() {
    voz_captura_loop();
}

#else
// ====================== MODO NORMAL (voz + MQTT + servos) =======================
#include "mqtt_cliente.h"
#include "servos.h"

// Comandos del brazo también por el monitor serial (para probar sin la Raspi): A,..  H  V,..  P
static void tareaSerial(void *parameter) {
    char buffer[96];
    int idx = 0;
    while (true) {
        while (Serial.available()) {
            char c = Serial.read();
            if (c == '\n' || c == '\r') {
                if (idx > 0) {
                    buffer[idx] = '\0';
                    servos_procesar_comando(buffer);
                    idx = 0;
                }
            } else if (idx < (int)sizeof(buffer) - 1) {
                buffer[idx++] = c;
            } else {
                idx = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void setup() {
    Serial.begin(921600);
    delay(1000);
    Serial.println("\n[INICIO] Programa del robot arrancando...");

    servos_iniciar();            // 1. Brazo a la posición inicial (antes que nada)
    Serial.println("[INICIO] Servos OK, iniciando voz...");

#ifdef USAR_VOZ
    if (!voz_iniciar()) {        // 2. Micrófono + Edge Impulse
        Serial.println("[ERROR] No se pudo iniciar la voz. Revisa el micrófono.");
        while (1) delay(1000);
    }
    Serial.println("[INICIO] Voz OK, iniciando WiFi/MQTT...");
#else
    Serial.println("[INICIO] Modo SIN voz (USAR_VOZ desactivado). Iniciando WiFi/MQTT...");
#endif
    mqtt_iniciar();              // 3. WiFi + broker (en segundo plano)
    xTaskCreatePinnedToCore(tareaSerial, "Serial", 4096, NULL, 1, NULL, 0);
}

void loop() {
#ifdef USAR_VOZ
    // La inferencia de voz corre aquí (núcleo 1). Cuando detecta un comando, solo lo deja
    // en la cola de MQTT: nunca espera a la red ni a los servos.
    char comando[16];
    float confianza;
    if (voz_escuchar(comando, sizeof(comando), &confianza)) {
        Serial.printf(">>> Comando detectado: %s (%.1f%%)\n", comando, confianza * 100.0f);
        mqtt_publicar_voz(comando, confianza);
    }
#else
    // Sin voz: todo lo hacen las tareas de MQTT y servos en segundo plano
    vTaskDelay(pdMS_TO_TICKS(1000));
#endif
}
#endif // MODO_CAPTURA
