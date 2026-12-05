#!/usr/bin/env python3
"""
Captura de fotos para el dataset de YOLO, con la misma cámara y el mismo zoom que usa el robot.

Uso (terminal del escritorio / VNC, con el entorno activado):
    python3 capturar_dataset.py --recorte zoom_area.json
    python3 capturar_dataset.py --recorte zoom_area.json --carpeta dataset/taza   # una carpeta por sesión

Teclas:
    Espacio   guardar una foto
    A         modo automático ON/OFF (guarda una foto cada --cada segundos)
    + / -     más / menos segundos entre fotos automáticas
    Q / ESC   salir

Consejo: en modo automático, ve moviendo y girando los objetos entre foto y foto
(saca la mano del área antes de que tome la foto: verás una cuenta regresiva).
"""

import argparse
import json
import time
from pathlib import Path

import cv2


def parse_args():
    p = argparse.ArgumentParser(description="Captura de fotos para dataset YOLO")
    p.add_argument("--recorte", default="zoom_area.json", help="JSON de ajustar_camara.py")
    p.add_argument("--camara", type=int, default=None)
    p.add_argument("--carpeta", default="dataset/imagenes", help="Dónde guardar las fotos")
    p.add_argument("--cada", type=float, default=3.0, help="Segundos entre fotos automáticas")
    return p.parse_args()


def main():
    args = parse_args()
    datos = json.loads(Path(args.recorte).read_text())
    indice = args.camara if args.camara is not None else datos.get("camara", 0)

    cap = cv2.VideoCapture(indice, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"No se pudo abrir /dev/video{indice}")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, datos["ancho_captura"])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, datos["alto_captura"])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    sx, sy = real_w / datos["ancho_captura"], real_h / datos["alto_captura"]
    x, y = int(datos["x"] * sx), int(datos["y"] * sy)
    w, h = int(datos["w"] * sx), int(datos["h"] * sy)

    carpeta = Path(args.carpeta)
    carpeta.mkdir(parents=True, exist_ok=True)
    total = len(list(carpeta.glob("*.jpg")))
    print(f"[INFO] Guardando en {carpeta.resolve()} ({total} fotos ya existentes)")
    print("[INFO] Espacio = foto | A = automático | +/- intervalo | Q = salir")

    auto = False
    cada = args.cada
    t_siguiente = 0.0
    flash_hasta = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue
        recorte = frame[y:y + h, x:x + w]

        guardar = False
        ahora = time.time()
        if auto and ahora >= t_siguiente:
            guardar = True
            t_siguiente = ahora + cada

        vista = recorte.copy()
        estado = f"Fotos: {total}"
        if auto:
            restante = max(0.0, t_siguiente - ahora)
            estado += f"   AUTO cada {cada:.0f}s  -> foto en {restante:.1f}s"
        cv2.putText(vista, estado, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(vista, estado, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 255) if auto else (255, 255, 255), 1)
        if ahora < flash_hasta:
            cv2.rectangle(vista, (0, 0), (vista.shape[1] - 1, vista.shape[0] - 1), (0, 255, 0), 6)

        cv2.imshow("Captura dataset", vista)
        tecla = cv2.waitKey(1) & 0xFF

        if tecla in (ord("q"), 27):
            break
        elif tecla == ord(" "):
            guardar = True
        elif tecla == ord("a"):
            auto = not auto
            t_siguiente = time.time() + cada
            print(f"[INFO] Modo automático {'ON' if auto else 'OFF'}")
        elif tecla in (ord("+"), ord("=")):
            cada = min(30.0, cada + 1)
        elif tecla in (ord("-"), ord("_")):
            cada = max(1.0, cada - 1)

        if guardar:
            nombre = carpeta / f"img_{time.strftime('%Y%m%d_%H%M%S')}_{total:04d}.jpg"
            cv2.imwrite(str(nombre), recorte)   # se guarda SIN los textos, al tamaño real
            total += 1
            flash_hasta = time.time() + 0.3
            print(f"  [{total}] {nombre.name}")

    cap.release()
    cv2.destroyAllWindows()
    print(f"[OK] {total} fotos en {carpeta.resolve()}")


if __name__ == "__main__":
    main()