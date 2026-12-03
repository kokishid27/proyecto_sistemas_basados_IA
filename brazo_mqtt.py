#!/usr/bin/env python3
"""
Cliente MQTT de la Raspberry Pi para el brazo (brazo_servos_mqtt.ino).

Instalar:   pip install paho-mqtt
Broker:     Mosquitto en esta misma Raspi (instálalo con: bash crear_broker.sh)
Antes de correr: cambia MQTT_CLAVE abajo por la contraseña que pusiste en el broker.

Tópicos:
    brazo/cmd       Raspi -> ESP32 brazo   (comandos A,..., H, S, V, P)
    brazo/estado    ESP32 brazo -> Raspi   (ACK, LISTO, POS,..., ERR,...)
    brazo/conexion  ESP32 brazo -> todos   (ONLINE / OFFLINE)
    tecnm/itchihuahua/equipo8/voz/comando
                    ESP32 voz   -> Raspi   JSON {"cmd": "caja", "conf": 87}  (también acepta texto "caja")
    tecnm/itchihuahua/equipo8/robot/estado
                    Raspi -> todos         qué está haciendo el robot (para monitorear / dashboard)
"""

import json
import queue
import threading
import time

import paho.mqtt.client as mqtt

TOPIC_CMD = "brazo/cmd"
TOPIC_ESTADO = "brazo/estado"
TOPIC_CONEXION = "brazo/conexion"
TOPIC_VOZ = "tecnm/itchihuahua/equipo8/voz/comando"     # el mismo que publica tu ESP32 de voz
TOPIC_ROBOT_ESTADO = "tecnm/itchihuahua/equipo8/robot/estado"


def interpretar_voz(texto):
    """
    Acepta el JSON de la ESP32 de voz ({"cmd": "caja", "conf": 87}) o texto simple ("caja").
    Devuelve (comando, confianza_en_%) ; confianza es None si no viene.
    """
    try:
        datos = json.loads(texto)
        if isinstance(datos, dict):
            return str(datos.get("cmd", "")).strip().lower(), datos.get("conf")
    except (json.JSONDecodeError, ValueError):
        pass
    return texto.strip().strip('"').lower(), None


class BrazoMQTT:
    def __init__(self, broker="localhost", puerto=1883, usuario="brazo",
                 clave="Dasd234", al_recibir_voz=None,
                 topic_voz=TOPIC_VOZ, conf_min_voz=0):
        self._respuestas = queue.Queue()
        self._lock = threading.Lock()           # un comando a la vez
        self.en_linea = False
        self.al_recibir_voz = al_recibir_voz    # función(comando) para comandos de voz
        self.topic_voz = topic_voz
        self.conf_min_voz = conf_min_voz        # % mínimo de confianza para aceptar la voz

        self.cliente = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="raspi-brazo")
        self.cliente.on_connect = self._on_connect
        self.cliente.on_message = self._on_message
        self.cliente.username_pw_set(usuario, clave)
        self.cliente.connect(broker, puerto, keepalive=30)
        self.cliente.loop_start()               # hilo en segundo plano que atiende MQTT

    # ------------------------------------------------------------- callbacks
    def _on_connect(self, client, userdata, flags, reason_code, properties):
        print(f"[MQTT] Conectado al broker ({reason_code})")
        client.subscribe([(TOPIC_ESTADO, 1), (TOPIC_CONEXION, 1), (self.topic_voz, 0)])
        print(f"[MQTT] Escuchando voz en '{self.topic_voz}'")

    def _on_message(self, client, userdata, msg):
        texto = msg.payload.decode(errors="ignore").strip()
        if msg.topic == TOPIC_ESTADO:
            self._respuestas.put(texto)
        elif msg.topic == TOPIC_CONEXION:
            self.en_linea = (texto == "ONLINE")
            print(f"[MQTT] Brazo {texto}")
        elif msg.topic == self.topic_voz and self.al_recibir_voz:
            comando, conf = interpretar_voz(texto)
            if not comando:
                return
            if conf is not None and conf < self.conf_min_voz:
                print(f"[VOZ] '{comando}' ignorado: confianza {conf}% < {self.conf_min_voz}%")
                return
            print(f"[VOZ] Comando recibido: {comando}" + (f" ({conf}%)" if conf is not None else ""))
            # Se lanza en otro hilo para no bloquear el hilo de MQTT
            threading.Thread(target=self.al_recibir_voz, args=(comando,), daemon=True).start()

    def publicar_estado(self, texto):
        """Publica qué está haciendo el robot (lo puedes ver con mosquitto_sub o un dashboard)."""
        try:
            self.cliente.publish(TOPIC_ROBOT_ESTADO, texto, qos=0, retain=True)
        except Exception:
            pass

    # ------------------------------------------------------------- utilidades
    def esperar_conexion(self, timeout=15):
        limite = time.time() + timeout
        while not self.en_linea and time.time() < limite:
            time.sleep(0.1)
        if not self.en_linea:
            raise TimeoutError("La ESP32 del brazo no está en línea")

    def _enviar(self, comando):
        # Vaciamos respuestas viejas antes de mandar uno nuevo
        while not self._respuestas.empty():
            self._respuestas.get_nowait()
        self.cliente.publish(TOPIC_CMD, comando, qos=1)

    def _esperar(self, esperado, timeout=10.0):
        limite = time.time() + timeout
        while True:
            restante = limite - time.time()
            if restante <= 0:
                raise TimeoutError(f"No llegó '{esperado}'")
            try:
                texto = self._respuestas.get(timeout=restante)
            except queue.Empty:
                continue
            if texto.startswith("ERR"):
                raise RuntimeError(texto)
            if texto.startswith(esperado):
                return texto

    # ------------------------------------------------------------- comandos
    def mover(self, angulos, esperar=True, timeout=20):
        """angulos: lista de 6 valores en grados (salida de la cinemática inversa)."""
        if len(angulos) != 6:
            raise ValueError("Se necesitan 6 ángulos")
        with self._lock:
            self._enviar("A," + ",".join(f"{a:.1f}" for a in angulos))
            self._esperar("ACK")
            if esperar:
                self._esperar("LISTO", timeout)

    def inicio(self, timeout=20):
        with self._lock:
            self._enviar("H")
            self._esperar("ACK")
            self._esperar("LISTO", timeout)

    def velocidad(self, paso):
        with self._lock:
            self._enviar(f"V,{paso}")
            self._esperar("ACK")

    def posicion(self):
        with self._lock:
            self._enviar("P")
            texto = self._esperar("POS")
            return [float(x) for x in texto.split(",")[1:]]

    def cerrar(self):
        self.cliente.loop_stop()
        self.cliente.disconnect()


# ----------------------------------------------------------------- ejemplo
MQTT_CLAVE = "Dasd234"

if __name__ == "__main__":

    def comando_de_voz(objeto):
        print(f"[VOZ] Pidieron: {objeto}")
        # Aquí iría: buscar 'objeto' con YOLO -> píxel a (x, y) -> cinemática -> brazo.mover(...)

    brazo = BrazoMQTT("localhost", usuario="brazo", clave=MQTT_CLAVE,
                      al_recibir_voz=comando_de_voz)
    brazo.esperar_conexion()

    print("Posición actual:", brazo.posicion())
    brazo.velocidad(1.5)
    brazo.mover([90, 60, 120, 90, 90, 150])   # ejemplo: abrir pinza
    brazo.mover([90, 60, 120, 90, 90, 80])    # cerrar pinza
    brazo.inicio()
    print("Prueba terminada. Esperando comandos de voz (Ctrl+C para salir)...")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        brazo.cerrar()