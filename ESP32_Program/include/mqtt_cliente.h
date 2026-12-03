/***************************************************************************************************************************
 * FileName:     mqtt_cliente.h
 * Description:  WiFi + MQTT. Una sola tarea habla con el broker
 *               las demás partes del programa solo dejan mensajes en colas
 *
 *   Publica:   TOPIC_VOZ_CMD         {"cmd":"caja","conf":87}     (comando de voz detectado)
 *              TOPIC_BRAZO_ESTADO    ACK / LISTO / POS,.. / ERR,..
 *              TOPIC_BRAZO_CONEXION  ONLINE (y el broker publica OFFLINE si la ESP32 se cae)
 *   Escucha:   TOPIC_BRAZO_CMD       comandos para los servos (los pasa a servos_procesar_comando)
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h>

/**
 * @brief Inicia la conexión WiFi y el cliente MQTT
 * @note Esta función debe llamarse en el setup() del programa principal
 *       Crea tareas en segundo plano para manejar la conexión y la comunicación con el broker
*/
void mqtt_iniciar();

/**
 * @brief Publica un comando de voz detectado en el broker MQTT
 * @param comando El comando de voz detectado (cadena de caracteres)
 * @param conf La confianza del comando detectado, un valor entre 0 y 1
 * @note Esta función coloca el comando en una cola para ser publicado por la tarea de MQTT 
 */
void mqtt_publicar_voz(const char *comando, float conf);

/**
 * @brief Envía una respuesta al broker MQTT para la Raspberry Pi
 * @param texto La respuesta a enviar (por ejemplo, "ACK", "LISTO", "POS,...", "ERR,...")
 * @note Esta función coloca la respuesta en una cola para ser publicada por la tarea de MQTT   
 */
void mqtt_responder(const char *texto);

/**
 * @brief Verifica si la conexión MQTT está activa
 * @return true si la conexión MQTT está activa, false en caso contrario
 */
bool mqtt_conectado();

// --------------------------------------------------------------------------- Tareas internas

/**
    * @brief Tarea que maneja la conexión MQTT y la publicación de mensajes
    * @note Esta tarea se ejecuta en segundo plano y mantiene la conexión MQTT activa
    * @note No debe llamarse directamente desde el programa principal
 */
static void tareaMQTT(void *pvParameters);

/**
 * @brief Tarea que maneja la conexión WiFi y la reconexión automática
 * @note Esta tarea se ejecuta en segundo plano y mantiene la conexión WiFi activa
 * @note No debe llamarse directamente desde el programa principal
 */
static void tareaWiFi(void *pvParameters);
