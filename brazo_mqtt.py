#!/usr/bin/env python3
"""
@file    brazo_mqtt.py
@Authors:  Diego Saenz, Jorge Hernández, Ana Cardona
@brief   Cliente MQTT de la Raspberry Pi para controlar el brazo robótico (ESP32).

Instalar:   pip install paho-mqtt
Broker:     Mosquitto en esta misma Raspi (instálalo con: bash crear_broker.sh)
Antes de correr: cambia MQTT_CLAVE abajo por la contraseña que corresponda a tu broker

Flujo general:
    Raspi (este programa) --brazo/cmd--> ESP32 --> servos
    Raspi <--brazo/estado-- ESP32   (ACK = "recibí", LISTO = "ya llegué")

Tópicos:
    brazo/cmd       Raspi -> ESP32 brazo   (comandos A,..., H, S, V, P)
    brazo/estado    ESP32 brazo -> Raspi   (ACK, LISTO, POS,..., ERR,...)
    brazo/conexion  ESP32 brazo -> todos   (ONLINE / OFFLINE)
    tecnm/itchihuahua/equipo8/voz/comando
                    ESP32 voz   -> Raspi   JSON {"cmd": "caja", "conf": 87}  (también acepta texto "caja")
    tecnm/itchihuahua/equipo8/robot/estado
                    Raspi -> todos         qué está haciendo el robot (para monitorear / dashboard)


"""

import json        # Para interpretar los mensajes de voz en formato JSON
import queue       # Cola segura entre hilos: aquí caen las respuestas de la ESP32
import threading   # Hilos: lock para un comando a la vez y callbacks de voz sin bloquear
import time        # Esperas y límites de tiempo (timeouts)

import paho.mqtt.client as mqtt   # Biblioteca cliente de MQTT

# ---------------------------------------------------------------- tópicos
# Deben ser IDÉNTICOS a los de config.h en la ESP32; si uno cambia y el otro no,
# la comunicación falla sin mostrar ningún error.
TOPIC_CMD = "brazo/cmd"                                  # Raspi -> ESP32: órdenes al brazo
TOPIC_ESTADO = "brazo/estado"                            # ESP32 -> Raspi: ACK, LISTO, POS, ERR
TOPIC_CONEXION = "brazo/conexion"                        # ONLINE / OFFLINE
TOPIC_VOZ = "tecnm/itchihuahua/equipo8/voz/comando"      # el mismo que publica tu ESP32 de voz
TOPIC_ROBOT_ESTADO = "tecnm/itchihuahua/equipo8/robot/estado"   # lo que hace el robot (monitoreo)


def interpretar_voz(texto):
    """
    @brief  Extrae el comando y la confianza de un mensaje de voz
    @param  texto Mensaje recibido: JSON {"cmd": "caja", "conf": 87} o texto simple "caja"
    @return Tupla (comando, confianza_en_%). La confianza es None si el mensaje no la trae
    @note   El comando se devuelve en minúsculas y sin espacios, para comparar
    """
    try:
        datos = json.loads(texto)
        if isinstance(datos, dict):
            # .get evita errores si falta alguna clave
            return str(datos.get("cmd", "")).strip().lower(), datos.get("conf")
    except (json.JSONDecodeError, ValueError):
        pass   # No era JSON válido: se trata como texto simple, abajo
    # Texto simple: se quitan espacios y comillas por si llegó como "caja"
    return texto.strip().strip('"').lower(), None


class BrazoMQTT:
    """
    @brief  Controla el brazo por MQTT 
    @note   Cada comando que mueve el brazo espera el ACK y el LISTO de la ESP32,
            así los movimientos se ejecutan en orden y sin pisarse
    """

    def __init__(self, broker="localhost", puerto=1883, usuario="brazo",
                 clave="Dasd234", al_recibir_voz=None,
                 topic_voz=TOPIC_VOZ, conf_min_voz=0):
        """
        @brief  Crea el cliente, se conecta al broker y arranca el hilo de red.
        @param  broker         IP o nombre del broker ("localhost" si Mosquitto está en esta Raspi).
        @param  puerto         Puerto del broker (1883 por defecto).
        @param  usuario        Usuario MQTT.
        @param  clave          Contraseña MQTT.
        @param  al_recibir_voz Función f(comando) que se llama cuando llega un comando de voz válido.
        @param  topic_voz      Tópico donde la ESP32 de voz publica.
        @param  conf_min_voz   Confianza mínima (en %) para aceptar un comando de voz.
        @note   La contraseña no debería quedar escrita en el código si el repo es público.
        """
        self._respuestas = queue.Queue()        # Bandeja donde caen ACK, LISTO, POS, ERR
        self._lock = threading.Lock()           # un comando a la vez
        self.en_linea = False                   # True cuando el brazo publicó ONLINE
        self.al_recibir_voz = al_recibir_voz    # función(comando) para comandos de voz
        self.topic_voz = topic_voz
        self.conf_min_voz = conf_min_voz        # % mínimo de confianza para aceptar la voz

        # client_id fijo: si otro programa usa el mismo ID, el broker expulsa a uno de los dos
        self.cliente = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="raspi-brazo")
        self.cliente.on_connect = self._on_connect      # se llama al conectar (y al reconectar)
        self.cliente.on_message = self._on_message      # se llama cada vez que llega un mensaje
        self.cliente.username_pw_set(usuario, clave)
        # keepalive=30: si pasan ~30 s sin tráfico, el cliente manda un ping al broker
        self.cliente.connect(broker, puerto, keepalive=30)
        self.cliente.loop_start() # hilo en segundo plano que atiende MQTT

    # ------------------------------------------------------------- callbacks

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        """
        @brief  Se ejecuta al conectar con el broker (también tras una reconexión).
        @note   Las suscripciones se hacen aquí para que se restablezcan solas si la conexión se cae.
        """
        print(f"[MQTT] Conectado al broker ({reason_code})")
        # Lista de (tópico, QoS). QoS 1 en estado y conexión: no se deben perder ACK/LISTO.
        client.subscribe([(TOPIC_ESTADO, 1), (TOPIC_CONEXION, 1), (self.topic_voz, 0)])
        print(f"[MQTT] Escuchando voz en '{self.topic_voz}'")


    def _on_message(self, client, userdata, msg):
        """
        @brief  Se ejecuta en el hilo de MQTT cada vez que llega un mensaje; lo reparte según el tópico
        @note   Debe ser rápida: si tarda, se bloquea la recepción de todos los demás mensajes.
        """
        texto = msg.payload.decode(errors="ignore").strip()   # bytes -> texto, ignorando caracteres inválidos
        if msg.topic == TOPIC_ESTADO:
            # Respuesta de la ESP32: se deja en la cola para que _esperar() la recoja
            self._respuestas.put(texto)
        elif msg.topic == TOPIC_CONEXION:
            self.en_linea = (texto == "ONLINE")
            print(f"[MQTT] Brazo {texto}")
        elif msg.topic == self.topic_voz and self.al_recibir_voz:
            comando, conf = interpretar_voz(texto)
            if not comando:
                return   # Mensaje vacío: se ignora
            if conf is not None and conf < self.conf_min_voz:
                print(f"[VOZ] '{comando}' ignorado: confianza {conf}% < {self.conf_min_voz}%")
                return
            print(f"[VOZ] Comando recibido: {comando}" + (f" ({conf}%)" if conf is not None else ""))
            # Se lanza en otro hilo para no bloquear el hilo de MQTT: mover el brazo tarda
            # varios segundos y, mientras tanto, no se recibiría ningún mensaje más.
            threading.Thread(target=self.al_recibir_voz, args=(comando,), daemon=True).start()

    def publicar_estado(self, texto):
        """
        @brief  Publica qué está haciendo el robot (se puede ver con mosquitto_sub o un dashboard).
        @param  texto Descripción del estado, por ejemplo "buscando caja".
        @note   Es retenido (retain=True): quien se suscriba después ve el último estado.
                Si falla, se ignora: el monitoreo no debe detener al robot.
        """
        try:
            self.cliente.publish(TOPIC_ROBOT_ESTADO, texto, qos=0, retain=True)
        except Exception:
            pass

    # ------------------------------------------------------------- utilidades
    
    def esperar_conexion(self, timeout=15):
        """
        @brief  Bloquea hasta que la ESP32 del brazo publique ONLINE.
        @param  timeout Segundos máximos de espera.
        @raises TimeoutError si el brazo no aparece en línea a tiempo.
        """
        limite = time.time() + timeout
        while not self.en_linea and time.time() < limite:
            time.sleep(0.1)   # Pausa corta para no consumir CPU
        if not self.en_linea:
            raise TimeoutError("La ESP32 del brazo no está en línea")

    def _enviar(self, comando):
        """
        @brief  Publica un comando en brazo/cmd.
        @param  comando Texto del comando (por ejemplo "H" o "A,90,60,...").
        @note   Antes de enviar vacía la cola, así un LISTO viejo no se confunde con el del comando nuevo.
        """
        while not self._respuestas.empty():
            self._respuestas.get_nowait()   # Descarta respuestas anteriores
        self.cliente.publish(TOPIC_CMD, comando, qos=1)   # QoS 1: se asegura la entrega

    def _esperar(self, esperado, timeout=10.0):
        """
        @brief  Espera una respuesta de la ESP32 que empiece con el texto esperado.
        @param  esperado Prefijo de la respuesta ("ACK", "LISTO" o "POS").
        @param  timeout  Segundos máximos de espera.
        @return El texto completo de la respuesta (por ejemplo "POS,90.0,60.0,...").
        @raises TimeoutError si no llega a tiempo, RuntimeError si la ESP32 responde ERR.
        @note   Las respuestas que no coinciden se descartan y se sigue esperando.
        """
        limite = time.time() + timeout
        while True:
            restante = limite - time.time()
            if restante <= 0:
                raise TimeoutError(f"No llegó '{esperado}'")
            try:
                texto = self._respuestas.get(timeout=restante)   # Espera hasta que llegue algo
            except queue.Empty:
                continue   # Se acabó el tiempo de esta espera: el while decide si lanza el error
            if texto.startswith("ERR"):
                raise RuntimeError(texto)   # La ESP32 rechazó el comando
            if texto.startswith(esperado):
                return texto

    # ------------------------------------------------------------- comandos
    def mover(self, angulos, esperar=True, timeout=20):
        """
        @brief  Mueve el brazo a los ángulos indicados.
        @param  angulos Lista de 6 valores en grados (salida de la cinemática inversa).
        @param  esperar Si es True, espera el LISTO (el brazo ya llegó); si es False, solo el ACK.
        @param  timeout Segundos máximos para esperar el LISTO.
        @raises ValueError si no son exactamente 6 ángulos.
        @note   Se valida aquí para no mandar comandos incompletos a la ESP32.
                La ESP32 también limita cada ángulo a su rango (LIM_MIN / LIM_MAX).
        """
        if len(angulos) != 6:
            raise ValueError("Se necesitan 6 ángulos")
        with self._lock:   # Un comando a la vez: evita que dos hilos se pisen
            self._enviar("A," + ",".join(f"{a:.1f}" for a in angulos))
            self._esperar("ACK")   # "recibí la orden"
            if esperar:
                self._esperar("LISTO", timeout)   # "ya llegué"

    def inicio(self, timeout=20):
        """
        @brief  Lleva el brazo a la posición inicial (comando H).
        @param  timeout Segundos máximos para esperar el LISTO.
        @warning Mueve los 6 servos a POSICION_INICIAL, incluida la pinza (cerrada). Con un objeto
                 agarrado, el servo de la pinza se fuerza. Abrir la pinza antes de llamarla.
        """
        with self._lock:
            self._enviar("H")
            self._esperar("ACK")
            self._esperar("LISTO", timeout)

    def velocidad(self, paso):
        """
        @brief  Cambia la velocidad de los servos (comando V).
        @param  paso Grados que avanza cada servo por ciclo de 20 ms (más alto = más rápido).
        @note   Solo espera el ACK: cambiar la velocidad no mueve el brazo.
        """
        with self._lock:
            self._enviar(f"V,{paso}")
            self._esperar("ACK")

    def posicion(self):
        """
        @brief  Consulta los ángulos actuales del brazo (comando P).
        @return Lista de 6 floats con los ángulos actuales.
        """
        with self._lock:
            self._enviar("P")
            texto = self._esperar("POS")   # Respuesta: "POS,a1,a2,a3,a4,a5,a6"
            return [float(x) for x in texto.split(",")[1:]]   # Se omite "POS" y se convierte a número

    def cerrar(self):
        """
        @brief  Detiene el hilo de red y se desconecta del broker.
        """
        self.cliente.loop_stop()
        self.cliente.disconnect()


# ----------------------------------------------------------------- ejemplo
MQTT_CLAVE = "Dasd234"   # Contraseña del broker (no debería ir escrita en un repo público)

if __name__ == "__main__":
    # Este bloque solo corre al ejecutar el archivo directamente, no al importarlo.

    def comando_de_voz(objeto):
        """
        @brief  Función que se llama al recibir un comando de voz válido.
        @param  objeto Nombre del objeto pedido ("cono", "caja" o "bloque").
        """
        print(f"[VOZ] Pidieron: {objeto}")
        # Aquí iría: buscar 'objeto' con YOLO -> píxel a (x, y) -> cinemática -> brazo.mover(...)

    brazo = BrazoMQTT("localhost", usuario="brazo", clave=MQTT_CLAVE,
                      al_recibir_voz=comando_de_voz)
    brazo.esperar_conexion()   # Si la ESP32 no está en línea, lanza TimeoutError

    print("Posición actual:", brazo.posicion())
    brazo.velocidad(1.5)
    # Ejemplo de prueba. Ojo: la pinza (último valor) en 150 supera LIM_MAX = 105 de config.h,
    # así que la ESP32 lo recortaría. Ajustar a los valores reales de abierta / cerrada.
    brazo.mover([90, 60, 120, 90, 90, 150])   # ejemplo: abrir pinza
    brazo.mover([90, 60, 120, 90, 90, 80])    # cerrar pinza
    brazo.inicio()
    print("Prueba terminada. Esperando comandos de voz (Ctrl+C para salir)...")

    try:
        while True:
            time.sleep(1)   # El programa solo espera; los comandos de voz llegan por el hilo de MQTT
    except KeyboardInterrupt:
        brazo.cerrar()