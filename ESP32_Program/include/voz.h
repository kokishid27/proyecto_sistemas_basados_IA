/***************************************************************************************************************************
 * FileName:     voz.h
 * Description:  Reconocimiento de voz con micrófono I2S + Edge Impulse (inferencia continua).
 **************************************************************************************************************************/
#pragma once
#include <Arduino.h>

// Inicia el micrófono, el filtro pasa-altas, el clasificador y la tarea de captura.
// Devuelve false si algo falla (I2S o memoria).
bool voz_iniciar();

// Espera el siguiente bloque de audio y corre una inferencia.
// Devuelve true SOLO cuando detecta un comando válido (confianza >= VOZ_CONF_MIN, que no sea
// ruido/desconocido y que ya pasó VOZ_ESPERA_MS desde el anterior).
// Se llama en loop(): bloquea unos milisegundos mientras llega el audio.
bool voz_escuchar(char *comando, size_t largo, float *confianza);

// Veces que se llenó un búfer antes de procesar el anterior (si crece, la inferencia es muy lenta).
uint32_t voz_overruns();

// Modo captura (dataset): manda el audio crudo por USB.
void voz_captura_iniciar();
void voz_captura_loop();
