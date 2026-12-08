#!/usr/bin/env python3
"""
Robot con visión: YOLO + webcam HP en Raspberry Pi 4, conversión a cm, cinemática inversa
y agarre con el brazo por MQTT (ESP32).

Uso normal (todo se configura abajo en CONFIGURACIÓN):
    python3 YOLO.py

Opciones (solo para casos especiales):
    python3 YOLO.py --simular          calcula los movimientos pero NO mueve el brazo (sin MQTT)
    python3 YOLO.py --sin-ventana      sin ventana (por SSH); imprime en la terminal
    python3 YOLO.py --grabar           guarda el video en videos/
    python3 YOLO.py --exportar best.pt convierte un modelo nuevo a NCNN y termina

Cómo pedirle un objeto:
    - Voz (ESP32 con USAR_VOZ): publica {"cmd": "caja", "conf": 87} en TOPIC_VOZ
    - Escribe en esta terminal: cono, bloque o caja + Enter
    - Clic sobre el objeto en la ventana, o teclas 1, 2, 3
Teclas en la ventana: q/ESC salir, s guardar captura.

Archivos en la misma carpeta: cinematica.py, brazo_mqtt.py, zoom_area.json, homografia.json
y el modelo (best_ncnn_model).
"""

import argparse
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

# ==================================== CONFIGURACIÓN ====================================
PESOS            = "best_ncnn_model"   # modelo entrenado (carpeta NCNN o .pt)
IMGSZ            = 416                 # el mismo tamaño con el que se entrenó
CONF             = 0.4                 # confianza mínima de YOLO
CAMARA           = 0                   # /dev/video0
RECORTE          = "zoom_area.json"    # zoom del área de trabajo (ajustar_camara.py)
HOMOGRAFIA       = "homografia.json"   # píxel -> cm (calibrar_homografia.py)

MQTT_HOST        = "localhost"         # el broker corre en esta misma Raspi
MQTT_USUARIO     = "brazo"
MQTT_CLAVE       = "Dasd234"
TOPIC_VOZ        = "tecnm/itchihuahua/equipo8/voz/comando"
CONF_VOZ         = 0                   # % mínimo para aceptar un comando de voz (la ESP32 ya filtra)

FRAMES_CONFIRMAR = 3                   # cuadros para confirmar el objeto pedido
INFERIR_CADA     = 4                   # en espera, YOLO corre 1 de cada N cuadros
# =======================================================================================


def parse_args():
    p = argparse.ArgumentParser(description="Robot con visión (YOLO + brazo por MQTT)")
    p.add_argument("--simular", action="store_true",
                   help="Calcula los movimientos pero no mueve el brazo (no usa MQTT)")
    p.add_argument("--sin-ventana", action="store_true",
                   help="Sin ventana (útil por SSH); imprime las detecciones en la terminal")
    p.add_argument("--grabar", nargs="?", const="auto", default=None,
                   help="Graba el video. Sin nombre: videos/deteccion_<hora>.mp4")
    p.add_argument("--exportar", metavar="MODELO.pt", default=None,
                   help="Convierte un modelo .pt a NCNN (con IMGSZ) y termina")
    a = p.parse_args()

    # El resto del programa usa estos nombres; vienen de CONFIGURACIÓN
    a.pesos, a.imgsz, a.conf, a.camara = PESOS, IMGSZ, CONF, CAMARA
    a.ancho, a.alto, a.clases = 640, 480, None
    a.recorte, a.homografia = RECORTE, HOMOGRAFIA
    a.brazo, a.mqtt = True, not a.simular
    a.mqtt_host, a.mqtt_usuario, a.mqtt_clave = MQTT_HOST, MQTT_USUARIO, MQTT_CLAVE
    a.topic_voz, a.conf_voz = TOPIC_VOZ, CONF_VOZ
    a.frames_confirmar, a.inferir_cada = FRAMES_CONFIRMAR, INFERIR_CADA
    a.exportar_ncnn = a.exportar is not None
    if a.exportar_ncnn:
        a.pesos = a.exportar

    # Revisar que existan los archivos antes de abrir la cámara
    if not a.exportar_ncnn:
        faltan = [f for f in (a.pesos, a.recorte, a.homografia) if not Path(f).exists()]
        if faltan:
            raise SystemExit(f"[ERROR] No encuentro: {', '.join(faltan)}  "
                             f"(revisa CONFIGURACIÓN al inicio de YOLO.py o la carpeta actual)")
    return a


# ----------------------------------------------------------------------------- utilidades
def cargar_recorte(ruta, ancho_real, alto_real):
    """Lee el zoom guardado y lo ajusta si la resolución real es distinta."""
    datos = json.loads(Path(ruta).read_text())
    sx = ancho_real / datos["ancho_captura"]
    sy = alto_real / datos["alto_captura"]
    if (sx, sy) != (1.0, 1.0):
        print("[AVISO] La resolución cambió desde que guardaste el zoom; se escala el área")
    x, y = int(datos["x"] * sx), int(datos["y"] * sy)
    w, h = int(datos["w"] * sx), int(datos["h"] * sy)
    print(f"[INFO] Usando área de trabajo {w}x{h} en ({x},{y}) desde {ruta}")
    return x, y, w, h


def cargar_homografia(ruta):
    datos = json.loads(Path(ruta).read_text())
    H = np.array(datos["H"], dtype=np.float64)
    print(f"[INFO] Conversión píxel -> cm cargada desde {ruta}")
    return H


def pixel_a_cm(H, u, v):
    p = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float64), H)
    return float(p[0, 0, 0]), float(p[0, 0, 1])


def objetos_en_cm(r, H, nombres):
    """Lista de (nombre, confianza, x_cm, y_cm, (u, v)) usando el centro de cada caja."""
    lista = []
    for caja, c, s in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist(), r.boxes.conf.tolist()):
        x1, y1, x2, y2 = caja
        u, v = (x1 + x2) / 2, (y1 + y2) / 2
        x_cm, y_cm = pixel_a_cm(H, u, v)
        lista.append((nombres[int(c)], float(s), x_cm, y_cm, (int(u), int(v))))
    return lista


def abrir_camara(indice, ancho, alto):
    cap = cv2.VideoCapture(indice, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(
            f"No se pudo abrir /dev/video{indice}. "
            "Prueba otro índice con --camara 1, o revisa: v4l2-ctl --list-devices"
        )
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # siempre el frame más reciente (menos lag)
    real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"[INFO] Cámara /dev/video{indice} abierta a {real_w}x{real_h}")
    return cap


def texto(img, t, pos, color, escala=0.5):
    cv2.putText(img, t, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), 3)
    cv2.putText(img, t, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, color, 1)


# ----------------------------------------------------------------------------- agarre
class ControladorAgarre:
    """
    Recibe un pedido ("cono", "caja"...), confirma el objeto en varios cuadros,
    calcula la cinemática inversa y ejecuta la secuencia en un hilo aparte
    (para que la cámara no se congele mientras el brazo se mueve).
    """

    def __init__(self, nombres, brazo=None, frames_confirmar=3):
        import cinematica
        self.cin = cinematica
        self.nombres = [n.lower() for n in nombres.values()]
        self.brazo = brazo                       # None = simulación
        self.frames_confirmar = frames_confirmar
        self.lock = threading.Lock()
        self.pendiente = None                    # clase pedida esperando confirmación
        self.muestras = []
        self.ocupado = False
        self._estado = ""
        self.estado = "Esperando comando"
        self._cache_alcance = {}

    # Cada cambio de estado se muestra en pantalla y, con MQTT, se publica en robot/estado
    @property
    def estado(self):
        return self._estado

    @estado.setter
    def estado(self, valor):
        if valor == self._estado:
            return
        self._estado = valor
        if self.brazo is not None and hasattr(self.brazo, "publicar_estado"):
            self.brazo.publicar_estado(valor)

    # Se puede llamar desde el hilo de MQTT (voz) o desde el teclado
    def pedir(self, clase):
        clase = clase.strip().lower()
        with self.lock:
            if self.ocupado or self.pendiente:
                print(f"[BRAZO] Ignoro '{clase}': el brazo está ocupado")
                return
            if clase not in self.nombres:
                print(f"[BRAZO] '{clase}' no es una clase del modelo {self.nombres}")
                self.estado = f"'{clase}' no es una clase conocida"
                return
            self.pendiente = clase
            self.muestras = []
            self.estado = f"Buscando {clase}..."
            print(f"[BRAZO] Pedido: {clase}")

    # Agarrar un objeto concreto (clic en la ventana): sin confirmar en varios cuadros
    def agarrar_en(self, clase, x, y):
        clase = clase.lower()
        with self.lock:
            if self.ocupado or self.pendiente:
                print("[BRAZO] Ignoro el clic: el brazo está ocupado")
                return
            try:
                plan = self.cin.planear_agarre(x, y, clase)
            except self.cin.FueraDeAlcance as e:
                self.estado = f"{clase} fuera de alcance"
                print(f"[BRAZO] {e}")
                return
            self.ocupado = True
            self.estado = f"Agarrando {clase} en ({x:.1f}, {y:.1f}) cm"
        print(f"[BRAZO] Clic: {clase} en ({x:.1f}, {y:.1f}) cm")
        threading.Thread(target=self._ejecutar, args=(plan, clase), daemon=True).start()

    def alcanza(self, clase, x, y):
        """
        Solo para pintar el punto verde/rojo. Se guarda en caché por cada cm,
        así la cinemática no se recalcula en cada cuadro para el mismo objeto.
        """
        clave = (clase, round(x), round(y))
        if clave not in self._cache_alcance:
            if len(self._cache_alcance) > 5000:
                self._cache_alcance.clear()
            z = self.cin.ALTURA_AGARRE.get(clase, 2.0)
            try:
                self.cin.resolver(x, y, z, self.cin.PINZA_ABIERTA)
                self._cache_alcance[clave] = True
            except self.cin.FueraDeAlcance:
                self._cache_alcance[clave] = False
        return self._cache_alcance[clave]

    # Se llama en cada cuadro con la lista de objetos_en_cm
    def procesar(self, objetos):
        with self.lock:
            if not self.pendiente:
                return
            clase = self.pendiente
            candidatos = [o for o in objetos if o[0].lower() == clase]
            # De este cuadro nos quedamos con el de mayor confianza
            self.muestras.append(max(candidatos, key=lambda o: o[1]) if candidatos else None)
            if len(self.muestras) < self.frames_confirmar:
                return
            vistos = [m for m in self.muestras if m is not None]
            self.pendiente = None
            if len(vistos) < (self.frames_confirmar + 1) // 2:
                self.estado = f"No encontré {clase}"
                print(f"[BRAZO] No encontré '{clase}' ({len(vistos)}/{self.frames_confirmar} cuadros)")
                return
            x = sum(m[2] for m in vistos) / len(vistos)
            y = sum(m[3] for m in vistos) / len(vistos)
            try:
                plan = self.cin.planear_agarre(x, y, clase)
            except self.cin.FueraDeAlcance as e:
                self.estado = f"{clase} fuera de alcance"
                print(f"[BRAZO] {e}")
                return
            self.ocupado = True
            self.estado = f"Agarrando {clase} en ({x:.1f}, {y:.1f}) cm"
        print(f"[BRAZO] {clase} confirmado en ({x:.1f}, {y:.1f}) cm")
        threading.Thread(target=self._ejecutar, args=(plan, clase), daemon=True).start()

    def _ejecutar(self, plan, clase):
        try:
            for paso, servos in plan:
                print(f"[BRAZO]   {paso:18s} -> {servos}")
                self.estado = f"{clase}: {paso}"
                if self.brazo:
                    self.brazo.mover(servos)
                else:
                    time.sleep(0.6)               # simulación
            self.estado = f"{clase}: regresando a inicio"
            if self.brazo:
                self.brazo.inicio()
                # Soltar en la posición de inicio (cámbialo por tu lugar de entrega)
                pos = self.brazo.posicion()
                pos[5] = self.cin.PINZA_ABIERTA
                self.brazo.mover(pos)
            self.estado = f"Listo: {clase} entregado"
            print(f"[BRAZO] Listo ({'real' if self.brazo else 'simulado'})")
        except Exception as e:                    # timeout, ERR de la ESP32, etc.
            self.estado = f"Error: {e}"
            print(f"[BRAZO] Error durante el movimiento: {e}")
        finally:
            with self.lock:
                self.ocupado = False


# ----------------------------------------------------------------------------- programa
def main():
    args = parse_args()

    if args.exportar_ncnn:
        print(f"[INFO] Exportando {args.pesos} a NCNN (imgsz={args.imgsz})...")
        ruta = YOLO(args.pesos).export(format="ncnn", imgsz=args.imgsz)
        print(f"[OK] Modelo exportado en: {ruta}")
        print(f"     Pon PESOS = \"{ruta}\" en la CONFIGURACIÓN de YOLO.py")
        return

    print(f"[INFO] Cargando modelo: {args.pesos}")
    modelo = YOLO(args.pesos, task="detect")
    nombres = modelo.names

    recorte = None
    if args.recorte:
        datos = json.loads(Path(args.recorte).read_text())
        args.ancho, args.alto = datos["ancho_captura"], datos["alto_captura"]

    H = None
    if args.homografia:
        if not args.recorte:
            raise SystemExit("--homografia necesita --recorte (el mismo zoom con el que calibraste)")
        H = cargar_homografia(args.homografia)

    # ---- Brazo
    control = None
    brazo = None
    if args.mqtt and not args.brazo:
        raise SystemExit("--mqtt se usa junto con --brazo")
    if args.brazo:
        if H is None:
            raise SystemExit("--brazo necesita --recorte y --homografia (para saber dónde está el objeto)")
        if args.mqtt:
            from brazo_mqtt import BrazoMQTT
            control_ref = {}
            brazo = BrazoMQTT(args.mqtt_host, usuario=args.mqtt_usuario, clave=args.mqtt_clave,
                              al_recibir_voz=lambda t: control_ref["c"].pedir(t) if "c" in control_ref else None,
                              topic_voz=args.topic_voz, conf_min_voz=args.conf_voz)
            print("[BRAZO] Esperando a la ESP32 (enciéndela; Ctrl+C para salir)...")
            while True:
                try:
                    brazo.esperar_conexion(timeout=15)
                    break
                except TimeoutError:
                    print("[BRAZO] La ESP32 aún no se conecta al broker. Revisa en su monitor serial "
                          "que diga 'conectado.' (rc=-2: IP/red, rc=5: contraseña). Sigo esperando...")
            control = ControladorAgarre(nombres, brazo, args.frames_confirmar)
            control_ref["c"] = control
            print(f"[BRAZO] Conectado: escuchando comandos de voz en '{args.topic_voz}'")
        else:
            control = ControladorAgarre(nombres, None, args.frames_confirmar)
            print("[BRAZO] Modo SIMULACIÓN: calcula los servos pero no mueve el brazo (quita --simular para moverlo)")
        leyenda = "  ".join(f"{i+1}={n}" for i, n in nombres.items())
        print(f"[BRAZO] Escribe aquí el objeto a tomar ({', '.join(nombres.values())}) y Enter,")
        print(f"        o haz clic sobre él en la ventana, o usa las teclas {leyenda}")

        def leer_terminal():
            while True:
                try:
                    linea = input()
                except EOFError:
                    return
                if linea.strip():
                    control.pedir(linea)
        threading.Thread(target=leer_terminal, daemon=True).start()

    cap = abrir_camara(args.camara, args.ancho, args.alto)
    carpeta_capturas = Path("capturas")

    if args.recorte:
        real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        recorte = cargar_recorte(args.recorte, real_w, real_h)

    grabador = None
    if args.grabar:
        if args.grabar == "auto":
            Path("videos").mkdir(exist_ok=True)
            ruta_video = Path("videos") / f"deteccion_{time.strftime('%Y%m%d_%H%M%S')}.mp4"
        else:
            ruta_video = Path(args.grabar)
            ruta_video.parent.mkdir(parents=True, exist_ok=True)
        print(f"[INFO] Grabando en: {ruta_video.resolve()}")

    # Clic sobre un objeto en la ventana -> agarrar ese objeto
    ultimos_objetos = []
    ventana = "YOLO - Raspberry Pi 4"
    if control is not None and not args.sin_ventana:
        def al_clic(evento, mx, my, flags, param):
            if evento != cv2.EVENT_LBUTTONDOWN or not ultimos_objetos:
                return
            cercano = min(ultimos_objetos, key=lambda o: (o[4][0] - mx) ** 2 + (o[4][1] - my) ** 2)
            dist = ((cercano[4][0] - mx) ** 2 + (cercano[4][1] - my) ** 2) ** 0.5
            if dist > 60:
                print("[BRAZO] Clic lejos de cualquier objeto")
                return
            control.agarrar_en(cercano[0], cercano[2], cercano[3])
        cv2.namedWindow(ventana)
        cv2.setMouseCallback(ventana, al_clic)

    inferir_cada = args.inferir_cada or (4 if control is not None else 1)
    inferir_cada = max(1, inferir_cada)
    contador = 0

    fps_suave = 0.0
    t_prev = time.time()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[WARN] No se recibió frame, reintentando...")
                time.sleep(0.1)
                continue

            if recorte is not None:
                rx, ry, rw, rh = recorte
                frame = frame[ry:ry + rh, rx:rx + rw]

            # ---- ¿Toca correr YOLO en este cuadro?
            #   pausa  : el brazo se está moviendo -> no detectar (el brazo tapa la mesa)
            #   buscar : hay un pedido -> detectar en cada cuadro hasta confirmarlo
            #   espera : nadie pidió nada -> detectar solo 1 de cada N cuadros
            modo = "espera"
            if control is not None:
                if control.ocupado:
                    modo = "pausa"
                elif control.pendiente:
                    modo = "buscar"
            contador += 1
            inferir = modo == "buscar" or (modo == "espera" and contador % inferir_cada == 0)

            t_now = time.time()
            fps_inst = 1.0 / max(t_now - t_prev, 1e-6)
            t_prev = t_now
            fps_suave = fps_inst if fps_suave == 0 else 0.9 * fps_suave + 0.1 * fps_inst

            dets = None
            if inferir:
                resultados = modelo.predict(
                    frame,
                    imgsz=args.imgsz,
                    conf=args.conf,
                    classes=args.clases,
                    verbose=False,
                )
                r = resultados[0]
                anotado = r.plot()
                objetos = objetos_en_cm(r, H, nombres) if H is not None else []
                ultimos_objetos = objetos
                if control is not None:
                    control.procesar(objetos)          # solo hace algo si hay un pedido
                if H is not None:
                    dets = [f"{n} {c:.2f} en ({x:.1f}, {y:.1f}) cm" for n, c, x, y, _ in objetos]
                else:
                    dets = [f"{nombres[int(c)]} {float(s):.2f}"
                            for c, s in zip(r.boxes.cls, r.boxes.conf)]
            else:
                # Sin detectar: se muestra la imagen en vivo con las últimas posiciones
                anotado = frame.copy()
                if modo == "pausa":
                    ultimos_objetos = []

            for nombre, conf, x_cm, y_cm, (u, v) in ultimos_objetos:
                if control is not None:
                    color = (0, 255, 0) if control.alcanza(nombre.lower(), x_cm, y_cm) else (0, 0, 255)
                else:
                    color = (0, 255, 255)
                cv2.circle(anotado, (u, v), 5, color, -1)
                texto(anotado, f"{nombre} ({x_cm:.1f}, {y_cm:.1f}) cm", (u + 8, v + 18), color)

            etiqueta_modo = {"espera": f"espera (YOLO 1 de cada {inferir_cada})",
                             "buscar": "buscando objeto", "pausa": "brazo moviendose (YOLO en pausa)"}[modo]
            texto(anotado, f"FPS: {fps_suave:.1f}  |  {etiqueta_modo}", (10, 25), (0, 255, 0), 0.6)
            if control is not None:
                texto(anotado, f"Brazo: {control.estado}", (10, anotado.shape[0] - 12), (255, 255, 0), 0.55)

            if args.grabar:
                if grabador is None:
                    h, w = anotado.shape[:2]
                    fps_video = max(1.0, round(fps_suave, 1))
                    grabador = cv2.VideoWriter(str(ruta_video),
                                               cv2.VideoWriter_fourcc(*"mp4v"),
                                               fps_video, (w, h))
                grabador.write(anotado)

            if args.sin_ventana:
                if dets is not None:
                    print(f"FPS {fps_suave:4.1f} | {len(dets)} objetos: {', '.join(dets)}")
                continue

            cv2.imshow(ventana, anotado)

            tecla = cv2.waitKey(1) & 0xFF
            if tecla in (ord("q"), 27):
                break
            if tecla == ord("s"):
                carpeta_capturas.mkdir(exist_ok=True)
                nombre = carpeta_capturas / f"captura_{int(time.time())}.jpg"
                cv2.imwrite(str(nombre), anotado)
                print(f"[INFO] Guardada {nombre}")
            if control is not None and ord("1") <= tecla <= ord("9"):
                indice = tecla - ord("1")
                if indice in nombres:
                    control.pedir(nombres[indice])

    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        if grabador is not None:
            grabador.release()
            print(f"[OK] Video guardado en: {ruta_video.resolve()}")
        if brazo is not None:
            brazo.cerrar()
        cv2.destroyAllWindows()
        print("[INFO] Cerrado.")


if __name__ == "__main__":
    main()