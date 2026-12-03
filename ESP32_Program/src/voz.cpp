/***************************************************************************************************************************
 * FileName:     voz.cpp
 * Description:  Micrófono I2S, filtro pasa-altas y clasificación continua con Edge Impulse.
 **************************************************************************************************************************/
#include "voz.h"
#include "config.h"

// Sin USAR_VOZ ni MODO_CAPTURA, este archivo queda vacío (no se compila Edge Impulse ni el I2S)
#if defined(USAR_VOZ) || defined(MODO_CAPTURA)
#include <driver/i2s.h>   // driver I2S de ESP-IDF (incluido en el núcleo Arduino-ESP32 2.x)
#include <reconocimiento_de_voz_robot_inferencing.h>

#define NUM_SAMPLES 128   // tamaño del bloque que se lee del micrófono
#define I2S_PUERTO  I2S_NUM_0

// ---------------------------------------------------------------- micrófono I2S (driver IDF)

/**
 * @brief Inicializa el bus I2S para leer del micrófono
 * @param frecuencia Frecuencia de muestreo (Hz)
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static bool i2s_iniciar(uint32_t frecuencia) {
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
    cfg.sample_rate = frecuencia;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;     // si solo llega silencio, prueba ONLY_RIGHT
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count = 8;
    cfg.dma_buf_len = 256;
    cfg.use_apll = false;
    cfg.tx_desc_auto_clear = false;
    cfg.fixed_mclk = 0;

    i2s_pin_config_t pines = {};
    pines.mck_io_num = I2S_PIN_NO_CHANGE;                // sin MCLK (si no, usaría el GPIO0)
    pines.bck_io_num = I2S_SCK;
    pines.ws_io_num = I2S_WS;
    pines.data_out_num = I2S_PIN_NO_CHANGE;
    pines.data_in_num = I2S_SD;

    if (i2s_driver_install(I2S_PUERTO, &cfg, 0, NULL) != ESP_OK) return false;
    if (i2s_set_pin(I2S_PUERTO, &pines) != ESP_OK) return false;
    i2s_zero_dma_buffer(I2S_PUERTO);
    return true;
}

/**
 * @brief Lee datos del bus I2S
 * @param destino Puntero al buffer donde se almacenarán los datos leídos
 * @param bytes Número de bytes a leer
 * @return Número de bytes leídos
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static size_t i2s_leer(void *destino, size_t bytes) {
    size_t leidos = 0;
    i2s_read(I2S_PUERTO, destino, bytes, &leidos, portMAX_DELAY);
    return leidos;
}

// ---------------------------------------------------------------------------------- estado

/**
 * @brief Estructura para manejar la inferencia de voz con doble búfer
 * @note Se llena un búfer mientras el otro se clasifica, para no perder muestras
 */
typedef struct {
    int16_t *buffers[2];              // doble búfer: uno se llena mientras el otro se clasifica
    uint8_t  buf_select;              // cuál se está llenando
    volatile uint8_t buf_ready;       // 1 = hay un búfer listo para clasificar
    uint32_t buf_count;
    uint32_t n_samples;
    volatile uint32_t overrun_count;  // se llenó otro búfer antes de terminar la inferencia
} inference_t;

static inference_t inference;
static bool record_status = true;
static bool debug_nn = false;
static uint32_t ultimo_comando_ms = 0;

// ------------------------------------------------------------------- filtro pasa-altas IIR

/**
 * @brief Variables del filtro pasa-altas IIR
 * @note Se usan para filtrar el ruido de baja frecuencia del micrófono I2S, como el ruido de ventiladores o del propio brazo robótico
 * @note Se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static float hpf_alpha = 0.0f, hpf_prev_x = 0.0f, hpf_prev_y = 0.0f;

/**
 * @brief Inicializa el filtro pasa-altas IIR
 * @param cutoff_hz Frecuencia de corte del filtro (Hz)
 * @param sample_rate_hz Frecuencia de muestreo (Hz)
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static void hpf_init(float cutoff_hz, float sample_rate_hz) {
    float dt = 1.0f / sample_rate_hz;
    float rc = 1.0f / (2.0f * PI * cutoff_hz);
    hpf_alpha = rc / (rc + dt);
    hpf_prev_x = 0.0f;
    hpf_prev_y = 0.0f;
}

/**
 * @brief Procesa una muestra de audio con el filtro pasa-altas IIR
 * @param sample Muestra de audio (int16_t)
 * @return Muestra filtrada (int16_t)
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static inline int16_t hpf_process(int16_t sample) {
    float x = (float)sample;
    float y = hpf_alpha * (hpf_prev_y + x - hpf_prev_x);
    hpf_prev_x = x;
    hpf_prev_y = y;
    if (y > 32767.0f) return 32767;          // saturación a int16
    if (y < -32768.0f) return -32768;
    return (int16_t)y;
}

// ------------------------------------------------------------------------- captura de audio

/**
 * @brief Callback que recibe muestras de audio del micrófono I2S y las procesa con el filtro pasa-altas
 * @param n_bytes Número de bytes leídos del micrófono
 * @param sampleBuffer Puntero al buffer de muestras de audio (int16_t)
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static void audio_inference_callback(uint32_t n_bytes, int16_t *sampleBuffer) {
    for (uint32_t i = 0; i < (n_bytes >> 1); i++) {
        inference.buffers[inference.buf_select][inference.buf_count++] = hpf_process(sampleBuffer[i]);

        if (inference.buf_count >= inference.n_samples) {
            if (inference.buf_ready == 1) {
                inference.overrun_count = inference.overrun_count + 1;
            }
            inference.buf_select ^= 1;
            inference.buf_count = 0;
            inference.buf_ready = 1;
        }
    }
}

/**
 * @brief Tarea que captura muestras de audio del micrófono I2S y las envía al callback de inferencia
 * @param arg Parámetro de la tarea (no se usa)
 * @note Esta función se ejecuta en segundo plano y no debe llamarse directamente desde el programa principal
 */
static void capture_samples(void *arg) {
    int16_t sampleBuffer[NUM_SAMPLES];
    while (record_status) {
        size_t bytesRead = i2s_leer(sampleBuffer, sizeof(sampleBuffer));
        if (bytesRead > 0) {
            audio_inference_callback(bytesRead, sampleBuffer);
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    vTaskDelete(NULL);
}

/**
 * @brief Inicia la captura de audio y la inferencia de voz
 * @return true si se pudo iniciar correctamente, false si hubo un error
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static bool microphone_inference_start(void) {
    inference.buffers[0] = (int16_t *)malloc(EI_CLASSIFIER_SLICE_SIZE * sizeof(int16_t));
    if (inference.buffers[0] == NULL) return false;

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

    // Núcleo 0, prioridad alta: el audio no debe perder muestras
    BaseType_t res = xTaskCreatePinnedToCore(capture_samples, "CaptureSamples", 4096, NULL, 10, NULL, 0);
    return (res == pdPASS);
}

/**
 * @brief Espera a que haya un búfer de audio listo para la inferencia
 * @return true si hay un búfer listo, false si hubo un error
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static bool microphone_inference_record(void) {
    while (inference.buf_ready == 0) {
        delay(1);
    }
    inference.buf_ready = 0;
    return true;
}

/**
 * @brief Callback que obtiene los datos de audio para la inferencia de voz
 * @param offset Desplazamiento en el búfer de audio
 * @param length Número de muestras a obtener
 * @param out_ptr Puntero al buffer donde se almacenarán las muestras de audio (float)
 * @return 0 si se pudo obtener los datos correctamente, -1 si hubo un error
 * @note Esta función se llama desde la tarea capture_samples() y no debe llamarse directamente desde el programa principal
 */
static int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr) {
    numpy::int16_to_float(&inference.buffers[inference.buf_select ^ 1][offset], out_ptr, length);
    return 0;
}

// --------------------------------------------------------------------------- API pública

bool voz_iniciar() {
    if (!i2s_iniciar(EI_CLASSIFIER_FREQUENCY)) {
        Serial.println("[VOZ] Error al iniciar el bus I2S");
        return false;
    }

    hpf_init(VOZ_HPF_HZ, (float)EI_CLASSIFIER_FREQUENCY);
    run_classifier_init();

    if (!microphone_inference_start()) {
        Serial.println("[VOZ] Error al reservar memoria para la inferencia");
        return false;
    }

    float window_ms = ((float)EI_CLASSIFIER_SLICE_SIZE / (float)EI_CLASSIFIER_FREQUENCY) * 1000.0f;
    Serial.printf("[VOZ] Escuchando. Ventana: %d muestras (%.1f ms)\n", EI_CLASSIFIER_SLICE_SIZE, window_ms);
    return true;
}

bool voz_escuchar(char *comando, size_t largo, float *confianza) {
    if (!microphone_inference_record()) return false;

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_SLICE_SIZE;
    signal.get_data = &microphone_audio_signal_get_data;
    ei_impulse_result_t result = { 0 };

    EI_IMPULSE_ERROR r = run_classifier_continuous(&signal, &result, debug_nn);
    if (r != EI_IMPULSE_OK) {
        Serial.printf("[VOZ] Error en el clasificador (%d)\n", r);
        return false;
    }

    float max_val = 0.0f;
    const char *etiqueta = "";
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
        if (result.classification[ix].value > max_val) {
            max_val = result.classification[ix].value;
            etiqueta = result.classification[ix].label;
        }
    }

    bool es_ruido = strcmp(etiqueta, "ruido") == 0 ||
                    strcmp(etiqueta, "noise") == 0 ||
                    strcmp(etiqueta, "unknown") == 0;
    bool valido = max_val >= VOZ_CONF_MIN && !es_ruido &&
                  (millis() - ultimo_comando_ms) > VOZ_ESPERA_MS;
    if (!valido) return false;

    ultimo_comando_ms = millis();
    strncpy(comando, etiqueta, largo - 1);
    comando[largo - 1] = '\0';
    *confianza = max_val;
    return true;
}

uint32_t voz_overruns() {
    return inference.overrun_count;
}

// ------------------------------------------------------------------- modo captura (dataset)
void voz_captura_iniciar() {
    if (!i2s_iniciar(16000)) {
        Serial.println("Error al iniciar el bus I2S");
        while (1);
    }
}

void voz_captura_loop() {
    static int16_t sBuffer[NUM_SAMPLES];
    size_t bytesRead = i2s_leer(sBuffer, sizeof(sBuffer));
    if (bytesRead > 0) {
        Serial.write((uint8_t *)sBuffer, bytesRead);   // audio crudo por USB
    }
}

#endif // USAR_VOZ || MODO_CAPTURA
