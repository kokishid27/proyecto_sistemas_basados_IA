"""
Cinemática inversa del brazo (base + hombro + codo + muñeca) y conversión a valores de servo.

Basado en tu programa (solución geométrica con ley de cosenos), convertido en funciones.

Sistema de coordenadas (el mismo de la homografía):
    origen = eje de giro de la base, sobre la mesa (z = 0 en la superficie)
    x = al frente del brazo, y = a su izquierda, z = hacia arriba.   Todo en CENTÍMETROS.

Uso desde el programa principal:
    from cinematica import planear_agarre
    poses = planear_agarre(x_cm, y_cm, "caja")   # lista de 6 valores de servo por paso
    for nombre, servos in poses:
        brazo.mover(servos)

Prueba rápida (sin brazo):
    python3 cinematica.py 25 5
"""

import math

# ============================ MIDE Y CAMBIA ESTO (en cm) ============================
D1 = 9.5    # altura del eje del HOMBRO sobre la mesa
A2 = 10.5   # del eje del hombro al eje del codo
A3 = 10.0    # del eje del codo al eje de la muñeca
D5 = 16.5   # del eje de la muñeca a la punta de la pinza (donde agarra)

# Conversión ángulo -> valor de servo:  servo = offset + signo * ángulo
#   θ1 base:   0 = brazo al frente (eje x)
#   θ2 hombro: 0 = eslabón horizontal, positivo hacia arriba
#   θ3 codo:   0 = antebrazo en línea con el brazo, negativo al doblar hacia abajo
#   θ4 muñeca: 0 = pinza en línea con el antebrazo
CAL = {
    "base":   {"offset": 92.0, "signo": -1, "min": 0,  "max": 180},   # 90 = al frente; signo: revisa hacia dónde gira
    "hombro": {"offset": 0.0,  "signo": +1, "min": 0,  "max": 120},   # medido: 0 = horizontal, 90 = vertical, tope 120
    "codo":   {"offset": 85.0, "signo": -1, "min": 0,  "max": 180},   # (mídelo)
    "muneca": {"offset": 87.0, "signo": -1, "min": 0,  "max": 180},   # (mídelo)
}

PINZA_CERRADA = {"bloque": 77.0 , "caja": 80.0, "cono": 80.0}   # valores de servo para cerrar la pinza según el objeto
GIRO_MUNECA = 0.0      # servo 5 (giro de la pinza): valor fijo por ahora
PINZA_ABIERTA = 35.0   # servo 6 (mídelo con el programa de 

# Alturas de agarre por objeto (cm sobre la mesa, ~ a media altura del objeto)
ALTURA_AGARRE = {"caja": 4.0, "bloque": 3.0, "cono": 4.0}
ALTURA_APROXIMACION = 8.0   # cm por encima del punto de agarre antes de bajar
# ====================================================================================


class FueraDeAlcance(Exception):
    pass


def normalizar(angulo):
    """Lleva un ángulo en grados al rango (-180, 180]. Ej: -267 -> 93, 204 -> -156."""
    a = (angulo + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def cinematica_inversa(x, y, z, gamma_deg=-90.0, codo="arriba"):
    """
    (x, y, z) de la punta de la pinza en cm y gamma = inclinación de la pinza
    (0 = horizontal, -90 = apuntando hacia abajo).
    Devuelve (θ1, θ2, θ3, θ4) en grados, con las convenciones de CAL.
    """
    g = math.radians(gamma_deg)
    th1 = math.atan2(y, x)
    r = math.hypot(x, y)

    # Posición de la muñeca en el plano del brazo (r, z), relativa al hombro
    e = z - D1 - D5 * math.sin(g)
    f = r - D5 * math.cos(g)
    c = math.hypot(e, f)

    # ¿Alcanza? (si no, acos daría "math domain error")
    if c > A2 + A3 - 1e-6 or c < abs(A2 - A3) + 1e-6:
        raise FueraDeAlcance(f"punto ({x:.1f}, {y:.1f}, {z:.1f}) fuera de alcance "
                             f"(distancia hombro-muñeca {c:.1f} cm, rango {abs(A2-A3):.1f}-{A2+A3:.1f})")

    beta = math.atan2(e, f)
    varfi = math.acos((c**2 + A2**2 - A3**2) / (2 * c * A2))
    eta = math.acos((A2**2 + A3**2 - c**2) / (2 * A2 * A3))

    if codo == "arriba":
        th2 = beta + varfi
        th3 = eta - math.pi
    else:
        th2 = beta - varfi
        th3 = math.pi - eta

    # Muñeca: la pinza debe quedar con inclinación gamma -> θ2 + θ3 + θ4 = gamma
    # (tu código usaba θ4 + 90°; aquí 0 = pinza en línea con el antebrazo)
    th4 = g - th2 - th3

    return tuple(normalizar(math.degrees(t)) for t in (th1, th2, th3, th4))


def cinematica_directa(th1, th2, th3, th4):
    """Ángulos (grados) -> (x, y, z, gamma). Sirve para comprobar."""
    t1, t2, t3, t4 = map(math.radians, (th1, th2, th3, th4))
    phi = t2 + t3 + t4
    r = A2 * math.cos(t2) + A3 * math.cos(t2 + t3) + D5 * math.cos(phi)
    z = D1 + A2 * math.sin(t2) + A3 * math.sin(t2 + t3) + D5 * math.sin(phi)
    return r * math.cos(t1), r * math.sin(t1), z, math.degrees(phi)


def a_servos(angulos, pinza):
    """(θ1..θ4) -> lista de 6 valores para brazo.mover(). Revisa límites de cada servo."""
    valores = []
    for nombre, theta in zip(("base", "hombro", "codo", "muneca"), angulos):
        cal = CAL[nombre]
        v = cal["offset"] + cal["signo"] * theta
        if not (cal["min"] <= v <= cal["max"]):
            raise FueraDeAlcance(f"{nombre}: θ={theta:.1f}° -> servo {v:.0f} fuera de [{cal['min']}, {cal['max']}]")
        valores.append(round(v, 1))
    return valores + [GIRO_MUNECA, pinza]


# Inclinaciones de pinza a probar, en orden de preferencia: primero vertical (-90°),
# luego cada vez más inclinada. Así los objetos cercanos se toman desde arriba y los
# lejanos con la pinza inclinada.
GAMMAS = list(range(-90, 1, 5))


def resolver(x, y, z, pinza, gammas=None, detalles=False):
    """
    Busca la primera combinación (inclinación de pinza, codo arriba/abajo) cuyos
    4 ángulos quepan en los límites de los servos.
    """
    ultimo = None
    for gamma in (gammas or GAMMAS):
        for codo in ("arriba", "abajo"):
            try:
                angulos = cinematica_inversa(x, y, z, gamma, codo)
                servos = a_servos(angulos, pinza)
                if detalles:
                    return servos, {"gamma": gamma, "codo": codo, "angulos": angulos}
                return servos
            except FueraDeAlcance as e:
                ultimo = e
    raise FueraDeAlcance(f"No hay solución para ({x:.1f}, {y:.1f}, {z:.1f}): {ultimo}")


def planear_agarre(x, y, clase):
    """Secuencia completa para agarrar un objeto en (x, y) de la mesa."""
    z = ALTURA_AGARRE.get(clase, 2.0)
    return [
        ("arriba del objeto", resolver(x, y, z + ALTURA_APROXIMACION, PINZA_ABIERTA)),
        ("bajar",             resolver(x, y, z,                       PINZA_ABIERTA)),
        ("cerrar pinza",      resolver(x, y, z,                       PINZA_CERRADA.get(clase, 80.0))),
        ("levantar",          resolver(x, y, z + ALTURA_APROXIMACION, PINZA_CERRADA.get(clase, 80.0))),
        ("llevar a destino", resolver(6.0, -15.0, z + ALTURA_APROXIMACION, PINZA_CERRADA.get(clase, 80.0))),
        ("soltar",             resolver(6.0, -15.0, z + ALTURA_APROXIMACION, PINZA_ABIERTA))
    ]


if __name__ == "__main__":
    import sys
    x = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    y = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    clase = sys.argv[3] if len(sys.argv) > 3 else "caja"

    z = ALTURA_AGARRE.get(clase, 2.0)
    try:
        servos, info = resolver(x, y, z, PINZA_ABIERTA, detalles=True)
    except FueraDeAlcance as e:
        raise SystemExit(f"No alcanza: {e}")
    th = info["angulos"]
    print(f"Solución: pinza a {info['gamma']}°, codo {info['codo']}")
    print(f"Ángulos (θ1..θ4): {[round(t, 1) for t in th]}")
    print(f"Servos:           {servos}")
    xc, yc, zc, gc = cinematica_directa(*th)

    xc1, yc1, zc1, gc1 = cinematica_directa(0, 70, -70, -135)
    print(f"Comprobación ejemplo: x={xc1:.2f} y={yc1:.2f} z={zc1:.2f} inclinación={gc1:.1f}°")
    print(f"Comprobación directa: x={xc:.2f} y={yc:.2f} z={zc:.2f} inclinación={gc:.1f}°")
    try:
        for nombre, servos in planear_agarre(x, y, clase):
            print(f"  {nombre:18s} -> {servos}")
    except FueraDeAlcance as e:
        print("  ", e)