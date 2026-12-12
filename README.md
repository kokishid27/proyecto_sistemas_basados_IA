# Brazo robótico con voz y visión · ESP32-S3 + Raspberry Pi

**Brazo de 6 servos que recibe pedidos por voz, localiza el objeto con una cámara (YOLO) y lo toma usando cinemática inversa**
Proyecto de Sistemas Basados en IA · TecNM / IT Chihuahua · Semestre TODO

![Plataforma](https://img.shields.io/badge/MCU-ESP32--S3-blue?logo=espressif)
![Framework](https://img.shields.io/badge/Firmware-PlatformIO%20%2B%20Arduino-orange?logo=platformio)
![Lenguaje](https://img.shields.io/badge/Raspi-Python-yellow?logo=python)
![Estado](https://img.shields.io/badge/Estado-Finalizado-Green)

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

**Tecnologías utilizadas:** `ESP32-S3` · `INMP441` · `Python` · `Edge Impulse` · `DSP` · `MFCC` · `CNN` · `TinyML` · `C++`

### 1. Objetivo

El objetivo de este subsistema es reconocer palabras clave asociadas a los objetos de interés del proyecto: **`cono`**, **`caja`** y **`bloque`**, mediante la implementación de un modelo de inteligencia artificial en un microcontrolador con capacidad de procesamiento en tiempo real.

---

### 2. Adquisición y estructuración de los datos

Para el desarrollo del modelo, inicialmente se definió una estructura de datos basada en muestras de audio de **1 segundo**, dentro de las cuales se encuentran las palabras clave de interés.

#### 2.1. Especificaciones de adquisición

| Parámetro                                   | Especificación |
| ------------------------------------------- | -------------- |
| Microcontrolador                            | ESP32-S3       |
| Micrófono                                   | INMP441        |
| Interfaz del micrófono                      | I2S            |
| Frecuencia de muestreo                      | 16 kHz         |
| Duración de las grabaciones originales      | 30 segundos    |
| Duración de las muestras de entrada         | 1 segundo      |
| Comunicación con la computadora             | Serial         |
| Software de recepción y almacenamiento      | Python         |
| Plataforma de procesamiento y entrenamiento | Edge Impulse   |

#### 2.2. Proceso de adquisición

El proceso de adquisición consistió en realizar grabaciones de 30 segundos por persona para cada una de las clases, durante las cuales se pronunciaba repetidamente la palabra clave correspondiente.

Los datos adquiridos por el microcontrolador fueron transmitidos mediante comunicación serial hacia una computadora, donde su recepción y almacenamiento se gestionaron mediante un programa desarrollado en Python.

Posteriormente, las grabaciones fueron segmentadas en muestras de un segundo utilizando las herramientas proporcionadas por Edge Impulse.

```mermaid
flowchart LR
    A["Micrófono INMP441"] -->|I2S| B["ESP32-S3"]
    B -->|Serial| C["Python"]
    C --> D["Grabaciones de 30 s"]
    D --> E["Edge Impulse"]
    E --> F["Muestras de 1 s"]
```

---

### 3. Metodología inicial

Inicialmente, se optó por adquirir datos en entornos controlados con el objetivo de evaluar la capacidad de una arquitectura de baja complejidad computacional para reconocer las palabras clave en condiciones favorables.

Esta decisión estuvo motivada por la necesidad de mantener una arquitectura de red neuronal con una complejidad computacional que permitiera ejecutar el modelo en tiempo real sobre el microcontrolador.

#### 3.1. Criterios de diseño iniciales

La metodología inicial se fundamentó en los siguientes puntos:

- Adquisición de grabaciones de 30 segundos por persona y por clase.
- Segmentación de las grabaciones en muestras de un segundo.
- Utilización de tres clases correspondientes a las palabras clave.
- Implementación de una arquitectura de red neuronal personalizada.
- Incorporación de bloques de procesamiento digital de señales (DSP).
- Obtención de tiempos de inferencia inferiores a un segundo.

La plataforma **Edge Impulse** se utilizó durante todo el proceso de desarrollo y entrenamiento del modelo, aprovechando sus herramientas de procesamiento de datos, extracción de características, diseño de arquitecturas y exportación del modelo.

La incorporación de bloques DSP permitió utilizar las características extraídas de las señales de audio como entradas de la red neuronal, en lugar de introducir directamente las muestras originales, reduciendo así la complejidad requerida por la arquitectura.

#### 3.2. Limitaciones de la metodología inicial

Aunque el modelo inicial presentó un tiempo de inferencia considerablemente inferior a un segundo, su funcionamiento estuvo limitado principalmente a entornos controlados.

Los datos adquiridos inicialmente no representaban adecuadamente la complejidad de un entorno real, donde existe presencia constante de ruido, conversaciones y otras señales externas.

Como consecuencia, se identificaron las siguientes limitaciones:

- Dificultad para reconocer las palabras clave en presencia de ruido.
- Dificultad para identificar señales que no pertenecían a las clases de interés.
- Funcionamiento limitado principalmente a condiciones controladas.

---

### 4. Evaluación de Transfer Learning

Como alternativa a la metodología inicial, se evaluó el uso de **Transfer Learning**, con el objetivo de reducir la necesidad de adquirir una cantidad extensa de datos.

La idea consistía en aprovechar un modelo previamente entrenado, capaz de reconocer características generales de las señales de audio, y adaptarlo mediante el dataset de las palabras clave del proyecto.

Aunque los resultados obtenidos durante la evaluación del modelo presentaron métricas favorables, su implementación práctica estuvo limitada por la complejidad computacional de la arquitectura.

| Criterio                  | Resultado                                   |
| ------------------------- | ------------------------------------------- |
| Métricas de clasificación | Favorables                                  |
| Complejidad computacional | Elevada para los requerimientos del sistema |
| Tiempo de inferencia      | Superior a 1 segundo                        |
| Decisión de diseño        | Modelo descartado                           |

> **Decisión de diseño:** el modelo evaluado mediante Transfer Learning fue descartado al no satisfacer los requerimientos temporales establecidos para el sistema.

---

### 5. Incorporación de nuevas clases

Otra de las limitaciones identificadas fue el uso exclusivo de las tres clases correspondientes a las palabras clave.

Debido al funcionamiento de la función de activación **Softmax**, las probabilidades de clasificación se distribuían únicamente entre las tres clases disponibles, cuya suma era igual a uno.

Ante la presencia de señales externas no relacionadas con las palabras clave, el modelo continuaba asignando probabilidades a las clases de interés, lo que daba lugar a falsos positivos.

Para reducir este problema, se incorporaron dos clases adicionales: `noise` y `unknown`.

#### 5.1. Clases del modelo final

| Clase     | Tipo                | Descripción                                                 |
| --------- | ------------------- | ----------------------------------------------------------- |
| `cono`    | Palabra clave       | Palabra asociada al objeto cono.                            |
| `caja`    | Palabra clave       | Palabra asociada al objeto caja.                            |
| `bloque`  | Palabra clave       | Palabra asociada al objeto bloque.                          |
| `noise`   | Ruido               | Ruido ambiental y señales externas no asociadas a palabras. |
| `unknown` | Palabra desconocida | Palabras distintas a las palabras clave de interés.         |

La incorporación de estas clases permitió representar una mayor variedad de señales presentes en entornos reales, proporcionando al modelo alternativas de clasificación para aquellas entradas que no correspondían a las palabras clave.

---

### 6. Mejora del dataset y de la arquitectura

Debido a las limitaciones observadas, se incrementó tanto la diversidad de los datos como la complejidad de la arquitectura de la red neuronal.

Las nuevas grabaciones de las palabras clave se realizaron en entornos más representativos de las condiciones reales de operación, incorporando:

- Ruido ambiental.
- Conversaciones de fondo.

Para las clases `noise` y `unknown`, se utilizaron adicionalmente datos provenientes de datasets disponibles en Internet.

Debido a la cantidad limitada de datos disponibles, se priorizó la utilización de una mayor proporción de muestras para el entrenamiento del modelo, en lugar de utilizar las proporciones convencionales de división de datos, como 80/20 o 70/30.

#### 6.1. Características del dataset final

| Parámetro | Valor |
|---|---|
| Duración total del dataset | 26 min 10 s |
| Número de clases | 5 |
| Duración de cada muestra | 1 segundo |
| Frecuencia de muestreo | 16 kHz |
| Conjunto de entrenamiento | 90 % |
| Conjunto de prueba | 10 % |

---

### 7. Procesamiento digital de señales y arquitectura del modelo

#### 7.1. Extracción de características

La metodología final implementada en Edge Impulse se basó en la utilización de un bloque de procesamiento digital de señales **MFCC (Mel-Frequency Cepstral Coefficients)**, encargado de extraer características de las señales de audio.

Las características obtenidas mediante este bloque se utilizaron como entradas de una red neuronal convolucional (CNN) con una arquitectura personalizada.

#### 7.2. Arquitectura de la red neuronal

La elección de una arquitectura CNN estuvo relacionada con el planteamiento del problema, en el cual se busca clasificar una ventana completa de audio de un segundo que contiene las características de interés, sin necesidad de implementar una arquitectura neuronal recurrente.

**Especificaciones del modelo**

| Parámetro | Especificación |
|---|---|
| Tipo de red neuronal | CNN 1D |
| Arquitectura | Personalizada |
| Entrada | Características extraídas mediante MFCC |
| Características de entrada | 637 |
| Dimensiones después de Reshape | 49 × 13 |
| Duración de la ventana de audio | 1 segundo |
| Número de clases de salida | 5 |
| Activación de salida | Softmax |

**Estructura de la red neuronal**

```mermaid
flowchart TD
    A["Input<br/>637 características"]
    B["Reshape<br/>49 × 13"]
    C["Conv1D + Pooling<br/>16 filtros · Kernel 3"]
    D["Dropout<br/>Rate: 0.4"]
    E["Conv1D + Pooling<br/>32 filtros · Kernel 3"]
    F["Dropout<br/>Rate: 0.4"]
    G["Flatten"]
    H["Dense<br/>32 neuronas"]
    I["Output · Softmax<br/>5 clases"]

    A --> B --> C --> D --> E --> F --> G --> H --> I

    classDef input fill:#1d4ed8,color:#ffffff,stroke:#1e40af
    classDef conv fill:#0f766e,color:#ffffff,stroke:#115e59
    classDef regularization fill:#b45309,color:#ffffff,stroke:#92400e
    classDef processing fill:#475569,color:#ffffff,stroke:#334155
    classDef output fill:#7c3aed,color:#ffffff,stroke:#6d28d9

    class A input
    class B,G processing
    class C,E conv
    class D,F regularization
    class H,I output
```

**Configuración de las capas**

| N.º | Capa | Configuración |
|---:|---|---|
| 1 | Input | 637 características |
| 2 | Reshape | 49 × 13 |
| 3 | Conv1D + Pooling | 16 filtros, kernel = 3 |
| 4 | Dropout | Rate = 0.4 |
| 5 | Conv1D + Pooling | 32 filtros, kernel = 3 |
| 6 | Dropout | Rate = 0.4 |
| 7 | Flatten | — |
| 8 | Dense | 32 neuronas |
| 9 | Output | 5 clases, Softmax |

#### 7.3. Configuración del entrenamiento

El entrenamiento del modelo se realizó mediante las herramientas proporcionadas por Edge Impulse, utilizando la siguiente configuración:

| Parámetro | Configuración |
|---|---|
| Ciclos de entrenamiento | 36 |
| Batch size (valor mostrado en la interfaz) | 32 |
| Optimizador aprendido (*Learned optimizer*) | Habilitado |
| Procesador de entrenamiento | CPU |
| Tamaño del conjunto de validación | 5 % |
| Evaluación del modelo INT8 (*Profile int8 model*) | Habilitada |
| Aumento de datos (*Data augmentation*) | Habilitado |

**Configuración de Data Augmentation**

| Técnica | Configuración |
|---|---|
| Adición de ruido (*Add noise*) | Low |
| Enmascaramiento temporal (*Mask time bands*) | Low |
| Enmascaramiento frecuencial (*Mask frequency bands*) | Low |
| Deformación del eje temporal (*Warp time axis*) | Deshabilitado |

#### 7.4. Flujo de procesamiento

El flujo general de procesamiento implementado fue el siguiente:

```mermaid
flowchart TD
    A["Adquisición de audio"]
    B["Segmentación de muestras"]
    C["Extracción de características MFCC"]
    D["Red neuronal convolucional CNN"]
    E["Clasificación"]

    A --> B --> C --> D --> E

    E --> F["cono"]
    E --> G["caja"]
    E --> H["bloque"]
    E --> I["noise"]
    E --> J["unknown"]
```

---

### 8. Implementación en tiempo real

Para la implementación del modelo en el ESP32-S3, se aprovechó la capacidad de Edge Impulse para exportar el modelo y sus herramientas de procesamiento como una biblioteca de C++.

#### 8.1. Inferencia continua

Se utilizaron las interfaces de inferencia continua proporcionadas por la biblioteca, las cuales permiten procesar segmentos de audio de menor duración y acumular progresivamente las características extraídas mediante el bloque DSP.

De esta manera, al disponer de las características correspondientes a la ventana de entrada requerida por el modelo, es posible realizar la inferencia sin tener que procesar nuevamente toda la señal de audio desde el inicio.

#### 8.2. Parámetros de implementación

| Parámetro               | Configuración     |
| ----------------------- | ----------------- |
| Microcontrolador        | ESP32-S3          |
| Micrófono               | INMP441           |
| Interfaz de adquisición | I2S               |
| Frecuencia de muestreo  | 16 kHz            |
| Filtro digital          | Pasa-altas        |
| Frecuencia de corte     | 60 Hz             |
| Umbral de confianza     | ≥ 85 %            |
| Formato de exportación  | Biblioteca de C++ |

#### 8.3. Validación de comandos

Para aceptar una predicción como un comando válido, se deben cumplir las siguientes condiciones:

- [x] La confianza de la predicción es mayor o igual al 85 %.
- [x] La clase identificada corresponde a una palabra clave de interés.

---

### 9. Implementación mediante TinyML

La incorporación del modelo de inteligencia artificial dentro del ESP32-S3 se realizó mediante el enfoque conocido como **TinyML**, el cual consiste en implementar modelos de aprendizaje automático en dispositivos con recursos computacionales limitados, como los microcontroladores.

La exportación del modelo como una biblioteca de C++ permitió integrar las etapas de procesamiento digital de señales e inferencia directamente en el sistema embebido.

---

### 10. Resultados y mejoras futuras

#### 10.1. Resultados obtenidos

Como resultado del proceso de desarrollo, se obtuvo un modelo con mayor robustez frente a señales externas y condiciones de operación más cercanas a un entorno real.

La incorporación de nuevas clases, el incremento de la diversidad del dataset y las modificaciones realizadas en la arquitectura permitieron reducir la aparición de falsos positivos.

En las pruebas realizadas, el modelo fue capaz, en la mayoría de los casos, de reconocer señales externas no asociadas a las palabras clave sin generar comandos incorrectos.

#### 10.2. Limitaciones y mejoras futuras

La cantidad limitada de datos continúa siendo una de las principales limitaciones del sistema.

Por lo tanto, se considera que la adquisición de un dataset más extenso y representativo permitiría mejorar considerablemente el rendimiento y la robustez del modelo.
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
