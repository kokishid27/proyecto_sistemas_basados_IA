# Brazo robótico con voz y visión · ESP32-S3 + Raspberry Pi

**Brazo de 6 servos que recibe pedidos por voz, localiza el objeto con una cámara (YOLO) y lo toma usando cinemática inversa**
Proyecto de Sistemas Basados en IA · TecNM / IT Chihuahua · Semestre TODO

![Plataforma](https://img.shields.io/badge/MCU-ESP32--S3-blue?logo=espressif)
![Framework](https://img.shields.io/badge/Firmware-PlatformIO%20%2B%20Arduino-orange?logo=platformio)
![Lenguaje](https://img.shields.io/badge/Raspi-Python-yellow?logo=python)
![Estado](https://img.shields.io/badge/Estado-En%20desarrollo-lightgrey)

<!-- TODO: GIF corto de la demo (pocos MB) en media/demo.gif -->
<!-- ![Demo](media/demo.gif) -->

---

## Descripción

El usuario pide un objeto (**cono**, **caja** o **bloque**), ya sea hablando o desde la Raspberry Pi 4. El sistema lo localiza en la imagen de una cámara, convierte su posición a centímetros sobre la mesa, calcula los ángulos de las articulaciones y mueve el brazo para tomarlo.

El trabajo está repartido entre dos dispositivos que se comunican por **MQTT**:

| Dispositivo | Qué hace |
|---|---|
| **ESP32-S3** | Reconoce la voz (Edge Impulse), publica el comando y mueve los 6 servos |
| **Raspberry Pi** | Corre el broker MQTT (Mosquitto), detecta objetos con YOLO y calcula la cinemática inversa |

---

## Arquitectura

```mermaid
flowchart LR
    MIC[Micrófono I2S] --> VOZ[ESP32-S3<br>Edge Impulse]
    VOZ -->|voz/comando| BRK[(Broker MQTT<br>Raspberry Pi)]
    CAM[Cámara] --> YOLO[YOLO + homografía<br>+ cinemática inversa]
    BRK --> YOLO
    YOLO -->|brazo/cmd| BRK
    BRK -->|brazo/cmd| SRV[ESP32-S3<br>6 servos]
    SRV -->|brazo/estado| BRK
    BRK --> YOLO
```

Flujo de un pedido:

1. La ESP32 detecta la palabra y publica `{"cmd":"caja","conf":87}`.
2. La Raspberry Pi busca ese objeto con YOLO y convierte píxeles a centímetros.
3. La cinemática inversa calcula los ángulos y se envía el comando `A,...` por MQTT.
4. La ESP32 responde `ACK`, mueve los servos poco a poco y avisa `LISTO` al llegar.

> La voz es opcional: con `USAR_VOZ` desactivado en `config.h`, los pedidos se hacen desde la Raspberry Pi.

---

## Módulos

### Firmware de la ESP32 (`firmware/`)

| Archivo | Función |
|---|---|
| `main.cpp` | Arranca los módulos y ejecuta el ciclo de voz. Incluye el modo captura de audio para el dataset |
| `voz.cpp` | Micrófono I2S, filtro pasa-altas y clasificación continua con Edge Impulse (doble búfer) |
| `mqtt_cliente.cpp` | WiFi + MQTT. **Una sola tarea** habla con el broker; las demás dejan mensajes en colas |
| `servos.cpp` | Movimiento suave de los 6 servos (PWM por LEDC) y procesamiento de comandos |
| `config.h` | Red, tópicos, pines, límites de servos y parámetros de voz |

### Código de la Raspberry Pi (`raspi/`)

| Archivo | Función |
|---|---|
| `brazo_mqtt.py` | Cliente MQTT: envía comandos al brazo y espera `ACK` y `LISTO` |
| `YOLO.py` | Detección de objetos con el modelo exportado a NCNN |
| `cinematica.py` | Cinemática inversa y conversión a ángulos de servo (tabla `CAL`) |
| `pixel_a_cm.py` | Conversión de píxeles a centímetros con la homografía |
| `calibrar_homografia.py`, `Zoom_Calibracion.py` | Calibración de la cámara y del área de trabajo |
| `captura_dataset.py` | Captura de imágenes para entrenar el modelo |

---

## Protocolo MQTT

| Tópico | Dirección | Contenido |
|---|---|---|
| `tecnm/itchihuahua/equipo8/voz/comando` | ESP32 → Raspi | `{"cmd":"caja","conf":87}` |
| `brazo/cmd` | Raspi → ESP32 | Comandos del brazo |
| `brazo/estado` | ESP32 → Raspi | `ACK`, `LISTO`, `POS,...`, `ERR,...` |
| `brazo/conexion` | ESP32 → todos | `ONLINE` / `OFFLINE` (Last Will, retenido) |

Comandos del brazo:

| Comando | Qué hace | Respuesta |
|---|---|---|
| `A,a1,a2,a3,a4,a5,a6` | Mueve los 6 servos a esos ángulos | `ACK` y, al llegar, `LISTO` |
| `H` | Va a la posición inicial | `ACK` y, al llegar, `LISTO` |
| `V,paso` | Cambia la velocidad (grados cada 20 ms) | `ACK` |
| `P` | Consulta los ángulos actuales | `POS,a1,...,a6` |

`ACK` significa "recibí la orden"; `LISTO` significa "el brazo ya llegó". Son momentos distintos.

> **Precaución:** `H` mueve también la pinza a la posición inicial (cerrada). Con un objeto agarrado, hay que soltarlo antes de volver a casa para no forzar el servo.


---

## Hardware (ESP32-S3)

### Micrófono I2S

| Señal | GPIO |
|---|---|
| WS (selección de canal) | 4 |
| SD (datos) | 5 |
| SCK (reloj) | 6 |

### Servos

| Servo | Articulación | GPIO | Límites (°) | Inicial (°) |
|---|---|---|---|---|
| S1 | Base | 15 | 0 – 180 | 90 |
| S2 | Hombro | 7 | 0 – 115 | 90 |
| S3 | Codo | 16 | 0 – 180 | 90 |
| S4 | Muñeca | 17 | 70 – 180 | 90 |
| S5 | Giro | 18 | 0 – 180 | 90 |
| S6 | Pinza | 8 | 40 – 105 | 105 |


---

## Reconocimiento de voz

- Modelo entrenado en **Edge Impulse** con las palabras `cono`, `caja` y `bloque`.
- Micrófono I2S a la frecuencia del modelo, con filtro pasa-altas de 60 Hz.
- Un comando se acepta solo si la confianza es ≥ **85 %**, no es una clase de ruido y pasaron más de **2 s** desde el anterior.


---

## Visión y cinemática

- **Detección:** YOLO11n entrenado con las tres clases de objetos y exportado a NCNN para correr en la Raspberry Pi. Entrada de 416×416.
- **Calibración:** homografía para pasar de píxeles a centímetros sobre la mesa.
- **Cinemática inversa:** calcula los ángulos de base, hombro, codo y muñeca; la tabla de calibración `CAL` (offset, signo y límites) los traduce a ángulos reales de servo.


---

## Estructura del repositorio

```
proyecto_sistemas_basados_IA/
├── firmware/
│   └── esp32/              # Proyecto PlatformIO de la ESP32-S3
├── raspi/ 
│   ├── broker/         # Para la creación del broker de mensajería
│   └── calibración/    # Para calibrar la zona de detección de objetos
│   └── entrenamiento/  # Programa para el entrenamiento del modelo de visión
│   ├── herramientas/   # Para hacer la captura del dataset
│   └── modelos/        # Los mejores modelos generados para el sistema de visión
│   └── src/            # Código Python de la Raspberry Pi
├── docs/
│   ├── cinematica/
|      ├── imagenes/    # Imagenes con articulaciones codo arriba/abajo
|      ├── programa/    # Programa de ejemplo para la aplicación de cinemática con imágenes fijas
│   └── funcionamiento/ # Video de funcionamiento del brazo robótico
├── dataset/            
└── .gitignore
```


---

## Cómo ejecutarlo

### 1. Credenciales

Las claves **no** se guardan en el repositorio.

1. Introduce las claves correspondientes a tu red WIFI.
2. En la Raspberry Pi, configura la clave de MQTT con una variable de entorno o un archivo `.env`. 

### 2. Raspberry Pi

```bash
# Broker Mosquitto (con usuario y contraseña)
bash crear_broker.sh        # TODO: confirmar ubicación del script

pip install paho-mqtt       # TODO: requirements.txt con todas las dependencias
python YOLO.py              # TODO: confirmar comando de arranque
```

### 3. ESP32-S3

1. Abre `firmware/esp32/` con PlatformIO.
2. En `config.h`, activa `USAR_VOZ` si quieres el micrófono (por defecto está comentado).
3. Compila y sube a la placa.

---

## Equipo

| Integrante | Responsabilidad |
|---|---|
| Jorge Hernández | MODELO DE VOZ, CINEMÁTICA |
| Diego Sáenz | MODELO DE VISIÓN, CINEMÁTICA |
| Ana Cardona | MQTT, CINEMÁTICA |

**Docente:** SERGIO ARMANDO MEDINA GONZÁLEZ
**Materia:** Sistemas Basados en IA · TecNM / IT Chihuahua

---

## Referencias

- Documentación de [Edge Impulse](https://docs.edgeimpulse.com)
- Documentación de [Ultralytics YOLO](https://docs.ultralytics.com)
- [NCNN](https://github.com/Tencent/ncnn)
- [Eclipse Mosquitto](https://mosquitto.org)
- TODO: material de la materia

---

<p align="center">
  Instituto Tecnológico de Chihuahua · Chihuahua, México · 2026
</p>