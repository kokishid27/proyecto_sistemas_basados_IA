/***************************************************************************************************************************
 * FileName:     servos.h
 * Description:  Movimiento suave de los 6 servos del brazo. Recibe comandos de texto (por MQTT o serial):
 *                 A,a1,a2,a3,a4,a5,a6  -> mover a esos ángulos   (responde ACK y al llegar LISTO)
 *                 H                    -> ir a POSICION_INICIAL   (responde ACK y al llegar LISTO)
 *                 V,paso               -> velocidad (grados cada 20 ms)  (responde ACK)
 *                 P                    -> ángulos actuales               (responde POS,a1,...,a6)
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h>

// Conecta los servos, los manda a POSICION_INICIAL y crea la tarea que los mueve.
void servos_iniciar();

// Interpreta un comando de texto. Se puede llamar desde la tarea MQTT o desde el serial.
void servos_procesar_comando(const char *linea);

// true mientras el brazo va hacia un objetivo.
bool servos_en_movimiento();
