"""
Conversión de píxeles (del área recortada) a centímetros en la mesa, usando homografia.json.

Uso desde el programa principal:
    from pixel_a_cm import ConversorCM
    conv = ConversorCM("homografia.json")

    # centro de la caja de YOLO (en píxeles del recorte, igual que con --recorte)
    x1, y1, x2, y2 = caja
    x_cm, y_cm = conv.centro_caja(x1, y1, x2, y2)
"""

import json
from pathlib import Path

import cv2
import numpy as np


class ConversorCM:
    def __init__(self, ruta="homografia.json"):
        datos = json.loads(Path(ruta).read_text())
        self.H = np.array(datos["H"], dtype=np.float64)
        self.error_max_cm = datos.get("error_max_cm")

    def a_cm(self, u, v):
        """Píxel (u, v) del recorte -> (x, y) en cm en el sistema del brazo."""
        p = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float64), self.H)
        return float(p[0, 0, 0]), float(p[0, 0, 1])

    def centro_caja(self, x1, y1, x2, y2):
        """Centro de una caja de detección (x1, y1, x2, y2) -> (x, y) en cm."""
        return self.a_cm((x1 + x2) / 2.0, (y1 + y2) / 2.0)


if __name__ == "__main__":
    import sys
    conv = ConversorCM(sys.argv[1] if len(sys.argv) > 1 else "homografia.json")
    print("Escribe un píxel 'u v' (Enter vacío para salir):")
    while True:
        linea = input("> ").strip()
        if not linea:
            break
        u, v = map(float, linea.replace(",", " ").split())
        x, y = conv.a_cm(u, v)
        print(f"  x = {x:.1f} cm,  y = {y:.1f} cm")