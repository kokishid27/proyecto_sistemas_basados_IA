/***************************************************************************************************************************
 * FileName:     servos.h
 * Description:  Movimiento de los 6 servos del brazo. Recibe comandos de texto (por MQTT o serial):
 *                 A,a1,a2,a3,a4,a5,a6  -> mover a esos ángulos (responde ACK y al llegar LISTO)
 *                 H  -> ir a POSICION_INICIAL (responde ACK y al llegar LISTO)
 *                 V,paso -> velocidad (grados cada 20 ms)  (responde ACK)
 *                 P  -> ángulos actuales  (responde POS,a1,...,a6)
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h>

/**
 * @brief Inicializa los servos del brazo robótico
 * @note Esta función debe llamarse en el setup() del programa principal
 *       Conecta los servos, los mueve a la posición inicial y crea la tarea que los controla
 */
void servos_iniciar();

/**
 * @brief Interpreta un comando de texto para controlar los servos del brazo
 * @param linea Comando de texto (por ejemplo, "A,90,45,30,0,0,0" para mover a esos ángulos)
 * @note Esta función puede ser llamada desde la tarea MQTT o desde el monitor serial
 */
void servos_procesar_comando(const char *linea);

// true mientras el brazo va hacia un objetivo.
/**
 * @brief Verifica si los servos del brazo están en movimiento hacia un objetivo
 * @return true si los servos están en movimiento, false si han llegado a la posición objetivo
 * @note Esta función puede ser útil para evitar enviar nuevos comandos mientras el brazo aún se está moviendo
 */
bool servos_en_movimiento();
