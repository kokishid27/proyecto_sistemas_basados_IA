#!/usr/bin/env python3
"""
Ajuste de la cámara y del área de trabajo (zoom digital) para el brazo robótico.

Muestra dos ventanas:
  - "Camara completa": toda la imagen, con el rectángulo verde del área elegida.
  - "Vista con zoom":  solo el área elegida, ampliada, con cuadrícula para alinear.

Controles (con el foco en cualquiera de las dos ventanas):
  Mouse      Arrastra un rectángulo en "Camara completa" para elegir el área directo
  + / -      Acercar / alejar (zoom centrado)
  W A S D    Mover el área arriba / izquierda / abajo / derecha
  G          Mostrar / ocultar cuadrícula
  R          Reiniciar (sin zoom)
  Espacio    Guardar el zoom en el archivo JSON (+ fotos de referencia)
  Q / ESC    Salir

El archivo guardado (por defecto zoom_area.json) lo usa YOLO.py con:
    python3 YOLO.py --recorte zoom_area.json

Nota: corre este programa desde una terminal dentro del escritorio (VNC o monitor).
"""

import argparse
import json
import time
from pathlib import Path

import cv2

VENTANA_COMPLETA = "Camara completa"
VENTANA_ZOOM = "Vista con zoom"
LADO_MINIMO = 40          # tamaño mínimo del área en píxeles
ANCHO_VISTA_ZOOM = 800    # ancho con el que se muestra la vista ampliada


def parse_args():
    p = argparse.ArgumentParser(description="Ajuste de cámara y zoom del área de trabajo")
    p.add_argument("--camara", type=int, default=0, help="Índice /dev/videoN")
    p.add_argument("--ancho", type=int, default=1280,
                   help="Resolución de captura. Más alta = el zoom conserva más detalle")
    p.add_argument("--alto", type=int, default=720)
    p.add_argument("--archivo", default="zoom_area.json", help="Dónde guardar el zoom")
    return p.parse_args()


class AreaTrabajo:
    """Rectángulo de recorte (zoom digital) dentro de la imagen completa."""

    def __init__(self, ancho_img, alto_img):
        self.W, self.H = ancho_img, alto_img
        self.reiniciar()

    def reiniciar(self):
        self.x, self.y, self.w, self.h = 0.0, 0.0, float(self.W), float(self.H)

    def limitar(self):
        self.w = max(LADO_MINIMO, min(self.w, self.W))
        self.h = max(LADO_MINIMO, min(self.h, self.H))
        self.x = max(0.0, min(self.x, self.W - self.w))
        self.y = max(0.0, min(self.y, self.H - self.h))

    def zoom(self, factor):
        cx, cy = self.x + self.w / 2, self.y + self.h / 2
        self.w /= factor
        self.h /= factor
        self.x, self.y = cx - self.w / 2, cy - self.h / 2
        self.limitar()

    def mover(self, dx, dy):
        paso = 0.05  # 5 % del tamaño del área por pulsación
        self.x += dx * self.w * paso
        self.y += dy * self.h * paso
        self.limitar()

    def definir(self, x1, y1, x2, y2):
        self.x, self.y = float(min(x1, x2)), float(min(y1, y2))
        self.w, self.h = float(abs(x2 - x1)), float(abs(y2 - y1))
        self.limitar()

    def entero(self):
        return int(round(self.x)), int(round(self.y)), int(round(self.w)), int(round(self.h))

    def nivel_zoom(self):
        return self.W / self.w

    def a_dict(self, camara):
        x, y, w, h = self.entero()
        return {"x": x, "y": y, "w": w, "h": h,
                "ancho_captura": self.W, "alto_captura": self.H,
                "camara": camara,
                "guardado": time.strftime("%Y-%m-%d %H:%M:%S")}

    def cargar(self, datos):
        # Si la resolución cambió, escalamos el rectángulo guardado
        sx = self.W / datos["ancho_captura"]
        sy = self.H / datos["alto_captura"]
        self.x, self.y = datos["x"] * sx, datos["y"] * sy
        self.w, self.h = datos["w"] * sx, datos["h"] * sy
        self.limitar()


def abrir_camara(indice, ancho, alto):
    cap = cv2.VideoCapture(indice, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir /dev/video{indice}. Revisa: v4l2-ctl --list-devices")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    ok, frame = cap.read()
    if not ok:
        raise RuntimeError("La cámara abrió pero no entrega imagen")
    h, w = frame.shape[:2]
    if (w, h) != (ancho, alto):
        print(f"[AVISO] Pediste {ancho}x{alto}, la cámara entregó {w}x{h}")
    print(f"[INFO] Cámara /dev/video{indice} a {w}x{h}")
    return cap, w, h


def dibujar_cuadricula(img, color=(0, 255, 255)):
    h, w = img.shape[:2]
    for i in (1, 2):                                   # tercios
        cv2.line(img, (w * i // 3, 0), (w * i // 3, h), color, 1)
        cv2.line(img, (0, h * i // 3), (w, h * i // 3), color, 1)
    cx, cy = w // 2, h // 2                            # cruz central
    cv2.line(img, (cx - 15, cy), (cx + 15, cy), (0, 0, 255), 2)
    cv2.line(img, (cx, cy - 15), (cx, cy + 15), (0, 0, 255), 2)


def texto(img, linea, pos, escala=0.55, color=(255, 255, 255)):
    cv2.putText(img, linea, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), 3)
    cv2.putText(img, linea, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, color, 1)


def main():
    args = parse_args()
    cap, W, H = abrir_camara(args.camara, args.ancho, args.alto)
    area = AreaTrabajo(W, H)
    ruta = Path(args.archivo)

    if ruta.exists():
        area.cargar(json.loads(ruta.read_text()))
        print(f"[INFO] Zoom anterior cargado desde {ruta}")

    # Estado del mouse para arrastrar un rectángulo
    raton = {"arrastrando": False, "inicio": (0, 0), "actual": (0, 0)}

    def al_usar_mouse(evento, x, y, flags, param):
        x, y = max(0, min(x, W - 1)), max(0, min(y, H - 1))
        if evento == cv2.EVENT_LBUTTONDOWN:
            raton.update(arrastrando=True, inicio=(x, y), actual=(x, y))
        elif evento == cv2.EVENT_MOUSEMOVE and raton["arrastrando"]:
            raton["actual"] = (x, y)
        elif evento == cv2.EVENT_LBUTTONUP and raton["arrastrando"]:
            raton["arrastrando"] = False
            x1, y1 = raton["inicio"]
            if abs(x - x1) >= LADO_MINIMO and abs(y - y1) >= LADO_MINIMO:
                area.definir(x1, y1, x, y)

    cv2.namedWindow(VENTANA_COMPLETA, cv2.WINDOW_NORMAL)
    cv2.namedWindow(VENTANA_ZOOM, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(VENTANA_COMPLETA, al_usar_mouse)

    mostrar_cuadricula = True
    cambios_sin_guardar = False
    msg, msg_hasta = "", 0.0

    print("[INFO] +/- zoom | WASD mover | mouse: arrastrar área | G cuadrícula | "
          "R reiniciar | Espacio guardar | Q salir")

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue

        x, y, w, h = area.entero()

        # ---------- Vista con zoom
        recorte = frame[y:y + h, x:x + w]
        alto_vista = int(ANCHO_VISTA_ZOOM * h / w)
        vista = cv2.resize(recorte, (ANCHO_VISTA_ZOOM, alto_vista), interpolation=cv2.INTER_LINEAR)
        if mostrar_cuadricula:
            dibujar_cuadricula(vista)
        texto(vista, f"Zoom x{area.nivel_zoom():.2f}  |  area {w}x{h} px", (10, 25))

        # ---------- Vista completa
        completa = frame.copy()
        cv2.rectangle(completa, (x, y), (x + w, y + h), (0, 255, 0), 2)
        if raton["arrastrando"]:
            cv2.rectangle(completa, raton["inicio"], raton["actual"], (255, 200, 0), 2)
        texto(completa, "+/- zoom  WASD mover  Mouse: arrastrar area  G grid  R reset", (10, 25))
        texto(completa, "Espacio: GUARDAR   Q: salir", (10, 50))
        if cambios_sin_guardar:
            texto(completa, "* cambios sin guardar", (10, H - 15), color=(0, 200, 255))
        if time.time() < msg_hasta:
            texto(completa, msg, (10, 80), escala=0.8, color=(0, 255, 0))
            texto(vista, msg, (10, 60), escala=0.8, color=(0, 255, 0))

        cv2.imshow(VENTANA_COMPLETA, completa)
        cv2.imshow(VENTANA_ZOOM, vista)

        antes = area.entero()
        tecla = cv2.waitKey(1) & 0xFF

        if tecla in (ord("q"), 27):
            if cambios_sin_guardar:
                print("[AVISO] Saliste sin guardar los últimos cambios")
            break
        elif tecla in (ord("+"), ord("=")):
            area.zoom(1.1)
        elif tecla in (ord("-"), ord("_")):
            area.zoom(1 / 1.1)
        elif tecla == ord("w"):
            area.mover(0, -1)
        elif tecla == ord("s"):
            area.mover(0, 1)
        elif tecla == ord("a"):
            area.mover(-1, 0)
        elif tecla == ord("d"):
            area.mover(1, 0)
        elif tecla == ord("g"):
            mostrar_cuadricula = not mostrar_cuadricula
        elif tecla == ord("r"):
            area.reiniciar()
        elif tecla == ord(" "):
            datos = area.a_dict(args.camara)
            ruta.write_text(json.dumps(datos, indent=2))
            # Fotos de referencia para detectar después si la cámara se movió
            cv2.imwrite(str(ruta.with_name(ruta.stem + "_referencia_completa.jpg")), completa)
            cv2.imwrite(str(ruta.with_name(ruta.stem + "_referencia_zoom.jpg")), recorte)
            cambios_sin_guardar = False
            msg, msg_hasta = "GUARDADO", time.time() + 2
            print(f"[OK] Zoom guardado en {ruta.resolve()}: {datos}")

        # (el mouse también se procesa dentro de waitKey, así que esto cubre ambos)
        if area.entero() != antes:
            cambios_sin_guardar = True

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()