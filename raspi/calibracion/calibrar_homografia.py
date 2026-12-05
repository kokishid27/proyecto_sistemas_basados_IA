#!/usr/bin/env python3
"""
Calibración píxel -> centímetros (homografía) para el área de trabajo del brazo.

ANTES DE CORRERLO:
  1. Mide con regla, SOBRE LA MESA, la posición (x, y) en cm de cada esquina interna
     de las cintas, en el sistema del brazo:
        origen = eje de giro de la base,  x = hacia el frente,  y = hacia la izquierda
  2. Escribe esas medidas en PUNTOS_CM (abajo), en el orden en que vas a hacer clic.
     Puedes poner más de 4 puntos (marcas extra en la mesa) para más precisión.

USO (desde una terminal del escritorio / VNC, con el entorno activado):
    python3 calibrar_homografia.py --recorte zoom_area.json

  Paso 1 - Clic en cada punto, en el MISMO orden que PUNTOS_CM.
           U = deshacer último clic   F = tomar otra foto   R = borrar todos
           C = calcular (cuando ya marcaste todos)
  Paso 2 - Modo prueba: haz clic en cualquier parte y te dice (x, y) en cm.
           Pon un objeto en un lugar que midas con regla y compara.
           G = cuadrícula cada 5 cm   R = volver a marcar   Q = salir

Guarda homografia.json, que se usa con pixel_a_cm.py desde el programa principal.
"""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

# =====================  CAMBIA ESTO CON TUS MEDIDAS (en cm)  =====================
# Orden sugerido: superior-izquierda, superior-derecha, inferior-derecha, inferior-izquierda
# (tal como se ven en la imagen)
PUNTOS_CM = [
    (9.0,  16.65),   # 1: esquina interna cinta superior-izquierda
    (9.0, -15.0),   # 2: esquina interna cinta superior-derecha
    (22.5, -15.0),   # 3: esquina interna cinta inferior-derecha
    (22.5,  16.65)    # 4: esquina interna cinta inferior-izquierda
]
NOMBRES = ["sup-izq", "sup-der", "inf-der", "inf-izq"]   # solo para los mensajes
# =================================================================================

VENTANA = "Calibracion pixel -> cm"


def parse_args():
    p = argparse.ArgumentParser(description="Calibración de homografía píxel -> cm")
    p.add_argument("--recorte", default="zoom_area.json", help="JSON de ajustar_camara.py")
    p.add_argument("--camara", type=int, default=None, help="Índice de cámara (por defecto el del JSON)")
    p.add_argument("--salida", default="homografia.json")
    p.add_argument("--escala", type=float, default=1.5,
                   help="Agrandar la imagen en pantalla para hacer clic con más precisión")
    return p.parse_args()


# ------------------------------------------------------------------ cámara
def abrir_camara(indice, ancho, alto):
    '''
    @brief  Abre la cámara con el índice dado y configura resolución y buffer
    @param  indice  Índice de la cámara (0, 1, ...)
    @param  ancho   Ancho de captura en píxeles
    @param  alto    Alto de captura en píxeles
    @return Objeto cv2.VideoCapture
    @note   Se usa CAP_V4L2 y MJPG para que funcione en Raspberry Pi con la cámara USB Logitech C270
    '''
    cap = cv2.VideoCapture(indice, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"No se pudo abrir /dev/video{indice}")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def foto_promedio(cap, recorte, n=8):
    """
    @brief  Promedia varias fotos para reducir ruido y que las esquinas se vean más nítidas.
    @param  cap     Objeto cv2.VideoCapture
    @param  recorte Coordenadas del área de interés (x, y, w, h)
    @param  n       Número de fotos a promediar
    @return Imagen promediada
    """
    for _ in range(5):          # descartar fotos viejas del buffer
        cap.read()
    acumulado = None
    tomadas = 0
    for _ in range(n):
        ok, frame = cap.read()
        if not ok:
            continue
        x, y, w, h = recorte
        frame = frame[y:y + h, x:x + w].astype(np.float32)
        acumulado = frame if acumulado is None else acumulado + frame
        tomadas += 1
    if tomadas == 0:
        raise RuntimeError("La cámara no entregó imagen")
    return (acumulado / tomadas).astype(np.uint8)


def leer_recorte(ruta, ancho_real, alto_real):
    '''
    @brief  Lee el JSON de ajustar_camara.py y devuelve el recorte en píxeles del tamaño real
    @param  ruta        Ruta del JSON
    @param  ancho_real  Ancho real del área de interés en cm
    @param  alto_real   Alto real del área de interés en cm
    @return Tupla con el recorte en píxeles y el diccionario de configuración
    '''
    d = json.loads(Path(ruta).read_text())
    sx, sy = ancho_real / d["ancho_captura"], alto_real / d["alto_captura"]
    return (int(d["x"] * sx), int(d["y"] * sy), int(d["w"] * sx), int(d["h"] * sy)), d


# ------------------------------------------------------------------ matemáticas
def calcular_homografia(pix, cm):
    '''
    @brief  Calcula la homografía píxel -> cm a partir de los puntos marcados y sus coordenadas reales
    @param  pix  Lista de puntos en píxeles [(u, v), ...]
    @param  cm   Lista de puntos en centímetros [(x, y), ...]
    @return Matriz 3x3 de homografía
    @note   Si hay 4 puntos, se usa getPerspectiveTransform; si hay más, se usa findHomography (mínimos cuadrados)'''
    pix = np.array(pix, dtype=np.float32)
    cm = np.array(cm, dtype=np.float32)
    if len(pix) == 4:
        H = cv2.getPerspectiveTransform(pix, cm)
    else:
        H, _ = cv2.findHomography(pix, cm, 0)   # mínimos cuadrados con todos los puntos
    if H is None or not np.all(np.isfinite(H)) or abs(np.linalg.det(H)) < 1e-12:
        raise ValueError("No se pudo calcular (¿puntos repetidos o en línea recta?)")
    # Los clics deben formar un cuadrilátero de buen tamaño
    if cv2.contourArea(pix.reshape(-1, 1, 2)) < 100:
        raise ValueError("Los puntos marcados están casi en línea o muy juntos")
    return H


def pix_a_cm(H, u, v):
    '''
    @brief  Convierte coordenadas de píxel a centímetros usando la homografía
    @param  H   Matriz 3x3 de homografía
    @param  u   Coordenada x en píxeles
    @param  v   Coordenada y en píxeles
    @return Tupla con las coordenadas (x, y) en centímetros
    '''
    p = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), H)
    return float(p[0, 0, 0]), float(p[0, 0, 1])


def cm_a_pix(Hinv, x, y):
    '''
    @brief  Convierte coordenadas de centímetros a píxeles usando la homografía inversa
    @param  Hinv Matriz 3x3 de homografía inversa
    @param  x   Coordenada x en centímetros
    @param  y   Coordenada y en centímetros
    @return Tupla con las coordenadas (u, v) en píxeles
    '''
    p = cv2.perspectiveTransform(np.array([[[x, y]]], dtype=np.float32), Hinv)
    return float(p[0, 0, 0]), float(p[0, 0, 1])


def errores(H, pix, cm):
    '''
    @brief  Calcula el error de cada punto al aplicar la homografía
    @param  H   Matriz 3x3 de homografía
    @param  pix Lista de puntos en píxeles [(u, v), ...]
    @param  cm  Lista de puntos en centímetros [(x, y), ...]
    @return Lista con los errores de cada punto
    '''
    errs = []
    for (u, v), (x, y) in zip(pix, cm):
        xe, ye = pix_a_cm(H, u, v)
        errs.append(float(np.hypot(xe - x, ye - y)))
    return errs


# ------------------------------------------------------------------ dibujo
def texto(img, t, pos, color=(255, 255, 255), escala=0.5):
    '''
    @brief  Escribe texto en la imagen con borde para que se vea sobre cualquier fondo
    @param  img     Imagen (BGR)
    @param  t       Texto a escribir
    @param  pos     Posición (x, y)
    @param  color   Color del texto
    @param  escala  Escala del texto
    '''
    cv2.putText(img, t, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), 3)
    cv2.putText(img, t, pos, cv2.FONT_HERSHEY_SIMPLEX, escala, color, 1)


def dibujar_cuadricula(img, Hinv, cm_pts, paso=5.0, escala=1.0):
    '''
    @brief  Dibuja una cuadrícula en la imagen basada en puntos en centímetros
    @param  img     Imagen (BGR)
    @param  Hinv    Matriz 3x3 de homografía inversa
    @param  cm_pts  Lista de puntos en centímetros [(x, y), ...]
    @param  paso    Paso de la cuadrícula en centímetros
    @param  escala  Escala del dibujo
    '''
    xs = [p[0] for p in cm_pts]
    ys = [p[1] for p in cm_pts]
    x0, x1 = np.floor(min(xs) / paso) * paso, np.ceil(max(xs) / paso) * paso
    y0, y1 = np.floor(min(ys) / paso) * paso, np.ceil(max(ys) / paso) * paso
    color = (0, 200, 255)
    for x in np.arange(x0, x1 + 0.01, paso):
        a = cm_a_pix(Hinv, x, y0)
        b = cm_a_pix(Hinv, x, y1)
        cv2.line(img, (int(a[0] * escala), int(a[1] * escala)),
                 (int(b[0] * escala), int(b[1] * escala)), color, 1)
    for y in np.arange(y0, y1 + 0.01, paso):
        a = cm_a_pix(Hinv, x0, y)
        b = cm_a_pix(Hinv, x1, y)
        cv2.line(img, (int(a[0] * escala), int(a[1] * escala)),
                 (int(b[0] * escala), int(b[1] * escala)), color, 1)


# ------------------------------------------------------------------ programa
def main():
    args = parse_args()
    if len(PUNTOS_CM) < 4:
        raise SystemExit("Necesitas al menos 4 puntos en PUNTOS_CM")

    d_recorte = json.loads(Path(args.recorte).read_text())
    indice = args.camara if args.camara is not None else d_recorte.get("camara", 0)
    cap = abrir_camara(indice, d_recorte["ancho_captura"], d_recorte["alto_captura"])
    real_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    real_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    recorte, _ = leer_recorte(args.recorte, real_w, real_h)
    print(f"[INFO] Área de trabajo {recorte[2]}x{recorte[3]} px (desde {args.recorte})")

    esc = args.escala
    foto = foto_promedio(cap, recorte)
    clics = []                 # en píxeles del recorte (sin escalar)
    H = Hinv = None
    prueba = []                # puntos de prueba en modo 2
    ver_cuadricula = True

    def al_clic(evento, mx, my, flags, param):
        if evento != cv2.EVENT_LBUTTONDOWN:
            return
        u, v = mx / esc, my / esc
        if H is None:
            if len(clics) < len(PUNTOS_CM):
                clics.append((u, v))
                i = len(clics) - 1
                nombre = NOMBRES[i] if i < len(NOMBRES) else f"punto {i+1}"
                print(f"  Punto {i+1} ({nombre}): píxel ({u:.1f}, {v:.1f}) = {PUNTOS_CM[i]} cm")
        else:
            x, y = pix_a_cm(H, u, v)
            prueba.append((u, v, x, y))
            print(f"  Píxel ({u:.0f}, {v:.0f})  ->  x = {x:.1f} cm,  y = {y:.1f} cm")

    cv2.namedWindow(VENTANA, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(VENTANA, al_clic)
    print("\nPASO 1: haz clic en los puntos en este orden:")
    for i, p in enumerate(PUNTOS_CM):
        nombre = NOMBRES[i] if i < len(NOMBRES) else f"punto {i+1}"
        print(f"   {i+1}. {nombre}  ->  {p} cm")

    while True:
        img = cv2.resize(foto, None, fx=esc, fy=esc, interpolation=cv2.INTER_LINEAR)

        if H is None:
            for i, (u, v) in enumerate(clics):
                c = (int(u * esc), int(v * esc))
                cv2.drawMarker(img, c, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
                texto(img, str(i + 1), (c[0] + 8, c[1] - 8), (0, 255, 255))
            if len(clics) < len(PUNTOS_CM):
                i = len(clics)
                nombre = NOMBRES[i] if i < len(NOMBRES) else f"punto {i+1}"
                texto(img, f"Clic en el punto {i+1}: {nombre} {PUNTOS_CM[i]} cm", (10, 22), (0, 255, 0))
            else:
                texto(img, "Listo: presiona C para calcular", (10, 22), (0, 255, 0))
            texto(img, "U deshacer  F nueva foto  R borrar  C calcular  Q salir", (10, img.shape[0] - 10))
        else:
            if ver_cuadricula:
                dibujar_cuadricula(img, Hinv, PUNTOS_CM, 5.0, esc)
            for (u, v, x, y) in prueba[-6:]:
                c = (int(u * esc), int(v * esc))
                cv2.circle(img, c, 5, (0, 0, 255), -1)
                texto(img, f"({x:.1f}, {y:.1f}) cm", (c[0] + 8, c[1] - 8), (0, 255, 255))
            texto(img, "MODO PRUEBA: clic = (x, y) en cm   G cuadricula 5 cm", (10, 22), (0, 255, 0))
            texto(img, "R volver a marcar   F nueva foto   Q salir", (10, img.shape[0] - 10))

        cv2.imshow(VENTANA, img)
        tecla = cv2.waitKey(30) & 0xFF

        if tecla in (ord("q"), 27):
            break
        elif tecla == ord("f"):
            foto = foto_promedio(cap, recorte)
            print("  Nueva foto tomada")
        elif tecla == ord("u") and H is None and clics:
            clics.pop()
            print("  Último clic borrado")
        elif tecla == ord("r"):
            clics.clear(); prueba.clear(); H = Hinv = None
            print("\nPASO 1 de nuevo: marca los puntos")
        elif tecla == ord("g"):
            ver_cuadricula = not ver_cuadricula
        elif tecla == ord("c") and H is None:
            if len(clics) < len(PUNTOS_CM):
                print(f"  Faltan {len(PUNTOS_CM) - len(clics)} puntos por marcar")
                continue
            try:
                H = calcular_homografia(clics, PUNTOS_CM)
            except ValueError as e:
                print(f"  ERROR: {e}")
                continue
            Hinv = np.linalg.inv(H)
            errs = errores(H, clics, PUNTOS_CM)
            print("\nError en cada punto (0 es perfecto; con 4 puntos siempre sale ~0):")
            for i, e in enumerate(errs):
                print(f"   punto {i+1}: {e:.2f} cm")
            datos = {
                "H": H.tolist(),
                "puntos_pixel": [list(map(float, p)) for p in clics],
                "puntos_cm": [list(map(float, p)) for p in PUNTOS_CM],
                "error_max_cm": max(errs),
                "recorte": args.recorte,
                "recorte_px": list(recorte),
                "guardado": time.strftime("%Y-%m-%d %H:%M:%S"),
            }
            Path(args.salida).write_text(json.dumps(datos, indent=2))
            cv2.imwrite(str(Path(args.salida).with_suffix(".jpg")), foto)
            print(f"\n[OK] Guardado en {Path(args.salida).resolve()}")
            print("PASO 2: haz clic en la imagen para probar la conversión a cm\n")

    cap.release()
    cv2.destroyAllWindows()


# Para que se pueda importar sin ejecutar el programa
if __name__ == "__main__":
    main()