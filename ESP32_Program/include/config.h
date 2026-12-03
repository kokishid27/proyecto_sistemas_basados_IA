/***************************************************************************************************************************
 * FileName:     config.h
 * Description:  Configuración del robot: red, broker MQTT, tópicos, pines, voz y servos.
 *               Todo lo que normalmente se ajusta está aquí; los demás archivos no se tocan.
 * Authors:      Jorge Hernández, Diego Sáenz, Ana Cardona - TecNM /IT Chihuahua
 * Created on:   01 dic. 2026
 * updated:      02/12/2026
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h> 

// ============================== MODO DE COMPILACIÓN ==============================
// Descomenta para compilar SOLO la captura de audio (para grabar el dataset de voz).
// Comentado = modo normal: voz (Edge Impulse) + MQTT + servos.
// #define MODO_CAPTURA

// Reconocimiento de voz. COMENTADO = el robot funciona SIN voz (solo MQTT + servos);
// los pedidos se hacen desde la Raspi (escribiendo el nombre, clic o teclas 1/2/3 en YOLO.py).
// Descomenta para volver a activar el micrófono y Edge Impulse.
#define USAR_VOZ
/*
// ================================== RED / BROKER ==================================
/*#define WIFI_SSID        ""       // misma red que la Raspberry Pi (2.4 GHz)
#define WIFI_PASS        ""
#define MQTT_HOST        ""           // IP de la Raspberry Pi (Mosquitto)
#define MQTT_PORT        1883
#define MQTT_USUARIO     "brazo"
#define MQTT_CLAVE       "Dasd234"     // la de crear_broker.sh
*/
// ================================== RED / BROKER ==================================

#define WIFI_SSID        "IZZI-5C96"       // misma red que la Raspberry Pi (2.4 GHz)
#define WIFI_PASS        "DCA633B25C96"
#define MQTT_HOST        "192.168.0.25"           // IP de la Raspberry Pi (Mosquitto)
#define MQTT_PORT        1883
#define MQTT_USUARIO     "brazo"
#define MQTT_CLAVE       "Dasd234"     // la de crear_broker.sh

// =================================== TÓPICOS ======================================
// Comando de voz detectado por la ESP32 y enviado a la Raspi 
#define TOPIC_VOZ_CMD         "tecnm/itchihuahua/equipo8/voz/comando"  // ESP32 -> Raspi  {"cmd":"caja","conf":87}
#define TOPIC_BRAZO_CMD       "brazo/cmd"        // Raspi -> ESP32   A,..  H  V,..  P
#define TOPIC_BRAZO_ESTADO    "brazo/estado"     // ESP32 -> Raspi   ACK  LISTO  POS,..  ERR,..
#define TOPIC_BRAZO_CONEXION  "brazo/conexion"   // ESP32 -> todos   ONLINE / OFFLINE

// ================================== MICRÓFONO =====================================
// Para la configuración de los pines del micrófono I2S, tanto para la ESP32 normal como para la ESP32-S3
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#define I2S_WS   4      // Selección de canal (L/R)
#define I2S_SD   5      // Datos del micrófono
#define I2S_SCK  6      // Reloj
#else   // ESP32 normal: el GPIO6 es de la memoria flash, así que el micrófono va en otros pines
#define I2S_WS   25
#define I2S_SD   33
#define I2S_SCK  32
#endif

// =============================== RECONOCIMIENTO DE VOZ =============================
#define VOZ_CONF_MIN      0.85f    // confianza mínima para aceptar un comando (0..1)
#define VOZ_ESPERA_MS     2000     // tiempo mínimo entre dos comandos (evita repetir la misma palabra)
#define VOZ_HPF_HZ        60.0f    // filtro pasa-altas, quita offset DC y ruido grave
// OJO: EI_CLASSIFIER_SLICES_PER_MODEL_WINDOW se define en platformio.ini (build_flags),
// porque debe valer lo mismo para TODA la librería de Edge Impulse, no solo para un archivo.

// ==================================== SERVOS ======================================
#define NUM_SERVOS 6
//   S1   S2   S3   S4   S5   S6
//  base hom. codo muñ. giro pinza
#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ESP32-S3: los pines 4, 5 y 6 son del micrófono
static const int   PINES_SERVOS[NUM_SERVOS]     = { 15,   7,  16,  17,  18,   8 };
#else
// Pines de la ESP32 normal 4, 5 y 6 son del micrófono, así que los servos van en otros pines
static const int   PINES_SERVOS[NUM_SERVOS]     = {  4,   5,  16,  23,  18,  19 };
#endif
static const float LIM_MIN[NUM_SERVOS]          = {  0,   0,   0,  70,   0,  35 };
static const float LIM_MAX[NUM_SERVOS]          = {180, 115, 180, 180, 180, 105 };
static const float POSICION_INICIAL[NUM_SERVOS] = { 90,  90,   90,  90,  90, 105 };
#define PASO_SUAVIZADO_INICIAL  0.5f   // grados por ciclo de 20 ms (0.5 = lento y seguro)