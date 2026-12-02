/***************************************************************************************************************************
 * FileName:     mqtt_cliente.h
 * Description:  WiFi + MQTT. Una sola tarea habla con el broker (PubSubClient no es seguro entre tareas);
 *               las demás partes del programa solo dejan mensajes en colas.
 *
 *   Publica:   TOPIC_VOZ_CMD         {"cmd":"caja","conf":87}     (comando de voz detectado)
 *              TOPIC_BRAZO_ESTADO    ACK / LISTO / POS,.. / ERR,..
 *              TOPIC_BRAZO_CONEXION  ONLINE (y el broker publica OFFLINE si la ESP32 se cae)
 *   Escucha:   TOPIC_BRAZO_CMD       comandos para los servos (los pasa a servos_procesar_comando)
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h>

// Crea las tareas de WiFi y MQTT (núcleo 0).
void mqtt_iniciar();

// Deja un comando de voz en la cola para publicarlo. conf va de 0 a 1.
void mqtt_publicar_voz(const char *comando, float conf);

// Deja una respuesta para la Raspi (ACK, LISTO, POS...). También la imprime por serial.
void mqtt_responder(const char *texto);

bool mqtt_conectado();
