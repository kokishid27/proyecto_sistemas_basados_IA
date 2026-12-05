/***************************************************************************************************************************
 * FileName:     voz.h
 * Description:  Reconocimiento de voz con micrófono I2S + Edge Impulse (inferencia continua).
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h>

// ============================== RECONOCIMIENTO DE VOZ =============================
/**
 * @brief Inicializa el sistema de reconocimiento de voz
 * @return true si la inicialización fue exitosa, false si hubo un error
 * @note Esta función debe llamarse en el setup() del programa principal
 *       Configura el micrófono I2S, el filtro pasa-altas, el clasificador de Edge Impulse 
 *       y crea la tarea de captura de audio
 */
bool voz_iniciar();

/**
 * @brief Escucha el micrófono y realiza la inferencia de voz
 * @param comando Buffer donde se almacenará el comando detectado (cadena de caracteres)
 * @param largo Largo del buffer de comando
 * @param confianza Puntero a la variable donde se almacenará la confianza de la detección
 * @return true si se detectó un comando válido, false en caso contrario
 * @note Esta función debe llamarse en el loop() del programa principal
 *       Bloquea unos milisegundos mientras llega el audio y realiza la inferencia 
 */
bool voz_escuchar(char *comando, size_t largo, float *confianza);


/**
 * @brief Obtiene el número de veces que se llenó un búfer de audio antes de procesar el anterior
 * @return Número de overruns de búfer de audio
 * @note Esta función puede ser útil para diagnosticar problemas de rendimiento en la inferencia de voz
 */
uint32_t voz_overruns();

// ============================== MODO CAPTURA DE AUDIO =================================
/**
 * @brief Inicia el modo de captura de audio
 * @note Esta función debe llamarse para comenzar a grabar audio crudo por USB
 *      Configura el micrófono I2S y crea la tarea de captura de audio
 */
void voz_captura_iniciar();

/**
 * @brief Bucle principal del modo de captura de audio
 * @note Esta función debe llamarse en el loop() del programa principal cuando se está en modo captura
 *       Captura el audio del micrófono y lo envía por USB para grabar el dataset de voz
 */
void voz_captura_loop();
