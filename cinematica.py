"""
Cinemática inversa del brazo (base + hombro + codo + muñeca) y conversión a valores de servo

Basado en tu programa (solución geométrica con ley de cosenos), convertido en funciones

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

# ============================ MEDIDAS (en cm) ============================

D1 = 9.5    # Altura (en cm) desde la superficie de la mesa (z=0) hasta el eje del hombro
A2 = 10.5   # Longitud (en cm) del eslabón del brazo: del eje del hombro al eje del codo
A3 = 10.0   # Longitud (en cm) del eslabón del antebrazo: del eje del codo a la muñeca
D5 = 16.5   # Longitud (en cm) desde el eje de la muñeca hasta la punta de la pinza

# Conversión ángulo -> valor de servo:  servo = offset + signo * ángulo
#   θ1 base:   0 = brazo al frente (eje x)
#   θ2 hombro: 0 = eslabón horizontal, positivo hacia arriba
#   θ3 codo:   0 = antebrazo en línea con el brazo, negativo al doblar hacia abajo
#   θ4 muñeca: 0 = pinza en línea con el antebrazo
CAL = {  # Diccionario con la calibración de ángulo a valor de servo por articulación.
    "base":   {"offset": 92.0, "signo": -1, "min": 0,  "max": 180},   # Servo base: offset, sentido de giro y límites permitidos
    "hombro": {"offset": 0.0,  "signo": +1, "min": 0,  "max": 120},   # Servo hombro: offset, sentido y límites
    "codo":   {"offset": 85.0, "signo": -1, "min": 0,  "max": 180},   # Servo codo: offset, sentido y límites
    "muneca": {"offset": 87.0, "signo": -1, "min": 0,  "max": 180},   # Servo muñeca: offset, sentido y límites
}

PINZA_CERRADA = {"bloque": 77.0 , "caja": 80.0, "cono": 80.0}   # Valor de servo de pinza cerrada según el tipo de objeto
GIRO_MUNECA = 0.0      # Valor fijo para el 5.º servo (giro axial de la muñeca/pinza).
PINZA_ABIERTA = 35.0   # Valor de servo para mantener la pinza abierta

# Alturas de agarre por objeto (cm sobre la mesa, ~ a media altura del objeto)
ALTURA_AGARRE = {"caja": 4.0, "bloque": 3.0, "cono": 4.0}   # Altura z objetivo de sujeción para cada clase de objeto
ALTURA_APROXIMACION = 8.0   # Margen vertical extra (cm) por encima de z para acercarse o levantar sin chocar
# ====================================================================================


class FueraDeAlcance(Exception):  # Define una excepción para puntos inalcanzables o fuera de límite
    pass 


def normalizar(angulo): 
    """
    @brief Envuelve un ángulo en grados al intervalo (-180, 180].
    @param angulo: ángulo en grados (puede ser cualquier valor real).
    @return ángulo equivalente en el rango (-180, 180].
    """
    a = (angulo + 180.0) % 360.0 - 180.0  # Desplaza, aplica módulo 360 y regresa al rango [-180, 180).
    return 180.0 if a == -180.0 else a  # Convierte -180.0 en +180.0 para mantener el límite superior abierto/cerrado indicado.


def cinematica_inversa(x, y, z, gamma_deg=-90.0, codo="arriba"):  
    """
    @brief Calcula los ángulos articulares (θ1, θ2, θ3, θ4) para alcanzar la posición (x, y, z) con inclinación gamma.
    @param x, y, z: coordenadas de la punta de la pinza en cm, en el sistema de coordenadas del brazo.
    @param gamma_deg: inclinación deseada de la pinza en grados (-90° = vertical, 0° = horizontal).
    @param codo: "arriba" o "abajo" para elegir la configuración del codo.
    @return (θ1, θ2, θ3, θ4): tupla de ángulos en grados para la base, hombro, codo y muñeca.
    @raise FueraDeAlcance: si el punto (x, y, z) no es alcanzable o los ángulos exceden los límites de los servos.
    """
    g = math.radians(gamma_deg)  # Convierte la inclinación deseada de la pinza de grados a radianes
    th1 = math.atan2(y, x)  # Calcula el ángulo de giro de la base en el plano horizontal XY
    # Qué tan lejos en línea recta horizontal está el punto desde el eje central de la base
    r = math.hypot(x, y)  # Calcula la distancia radial horizontal sqrt(x^2 + y^2).

    # Posición de la muñeca en el plano del brazo (r, z), relativa al hombro
    e = z - D1 - D5 * math.sin(g)  # Altura relativa al hombro del eje de la muñeca, descontando D5
    f = r - D5 * math.cos(g)  # Alcance horizontal desde el hombro hasta la muñeca, descontando D5
    c = math.hypot(e, f)  # Distancia directa (hipotenusa) entre el eje del hombro y el eje de la muñeca

    # ¿Alcanza? (si no, acos daría "math domain error")
    if c > A2 + A3 - 1e-6 or c < abs(A2 - A3) + 1e-6:  # Verifica si la distancia c está dentro del triángulo posible con A2 y A3.
        raise FueraDeAlcance(f"punto ({x:.1f}, {y:.1f}, {z:.1f}) fuera de alcance "  # Lanza error si el punto no es alcanzable.
                             f"(distancia hombro-muñeca {c:.1f} cm, rango {abs(A2-A3):.1f}-{A2+A3:.1f})")

    beta = math.atan2(e, f)  # Ángulo de elevación de la recta hombro-muñeca respecto a la horizontal.
    varfi = math.acos((c**2 + A2**2 - A3**2) / (2 * c * A2))  # Ley de cosenos: ángulo en el hombro entre c y A2.
    eta = math.acos((A2**2 + A3**2 - c**2) / (2 * A2 * A3))  # Ley de cosenos: ángulo interior en el codo entre A2 y A3.

    if codo == "arriba":  # Rama con el codo elevado.
        th2 = beta + varfi  # Ángulo del hombro para configuración de codo arriba.
        th3 = eta - math.pi  # Ángulo del codo para configuración de codo arriba.
    else:  # Rama  con el codo bajo.
        th2 = beta - varfi  # Ángulo del hombro para configuración de codo abajo.
        th3 = math.pi - eta  # Ángulo del codo para configuración de codo abajo.

    # Muñeca: la pinza debe quedar con inclinación gamma -> θ2 + θ3 + θ4 = gamma
    th4 = g - th2 - th3  # Calcula el ángulo de la muñeca para lograr la inclinación final g.

    return tuple(normalizar(math.degrees(t)) for t in (th1, th2, th3, th4))  # Convierte θ1..θ4 a grados normalizados y los devuelve.


def cinematica_directa(th1, th2, th3, th4):  
    """
     @brief Calcula la posición (x, y, z) de la punta de la pinza y su inclinación a partir de los ángulos articulares.
     @param th1, th2, th3, th4: ángulos de la base, hombro, codo y muñeca en grados.
     @return (x, y, z, inclinación_en_grados): posición de la punta de la pinza y su inclinación final en grados.
    """
    t1, t2, t3, t4 = map(math.radians, (th1, th2, th3, th4))  # Convierte los 4 ángulos de grados a radianes.
    phi = t2 + t3 + t4  # Suma de ángulos en el plano vertical que determina la inclinación final.
    r = A2 * math.cos(t2) + A3 * math.cos(t2 + t3) + D5 * math.cos(phi)  # Proyección radial total de brazo, antebrazo y pinza.
    z = D1 + A2 * math.sin(t2) + A3 * math.sin(t2 + t3) + D5 * math.sin(phi)  # Altura total z desde el suelo/mesa.
    return r * math.cos(t1), r * math.sin(t1), z, math.degrees(phi)  # Devuelve (x, y, z, inclinación_en_grados).


def a_servos(angulos, pinza): 
    """
    @brief Convierte los ángulos articulares y el valor de pinza en valores de servo.
    @param angulos: tupla de 4 ángulos (θ1, θ2, θ3, θ4) en grados.
    @param pinza: valor de servo para la pinza (abierta o cerrada).
    @return lista de 6 valores de servo: [servo_base, servo_hombro, servo_codo, servo_muneca, servo_giro_muneca, servo_pinza].
    @raise FueraDeAlcance: si algún valor de servo calculado excede los límites definidos en CAL.
    """
    valores = []  # Lista donde se guardarán los valores calculados para los primeros 4 servos
    for nombre, theta in zip(("base", "hombro", "codo", "muneca"), angulos):  # Empareja cada articulación con su ángulo
        cal = CAL[nombre]  # Obtiene los parámetros de calibración de esa articulación
        v = cal["offset"] + cal["signo"] * theta  # Calcula el valor de servo correspondiente al ángulo theta
        if not (cal["min"] <= v <= cal["max"]):  # Comprueba que el valor calculado no exceda los límites del servo
            raise FueraDeAlcance(f"{nombre}: θ={theta:.1f}° -> servo {v:.0f} fuera de [{cal['min']}, {cal['max']}]")  # Si se sale del rango, lanza error
        valores.append(round(v, 1))  # Redondea a 1 decimal y agrega el valor a la lista
    return valores + [GIRO_MUNECA, pinza]  # Agrega el giro de muñeca (servo 5) y la pinza (servo 6) al final


# Inclinaciones de pinza a probar, en orden de preferencia: primero vertical (-90°),
# luego cada vez más inclinada. Así los objetos cercanos se toman desde arriba y los
# lejanos con la pinza inclinada.
GAMMAS = list(range(-90, 1, 5))  # Genera la lista [-90, -85, -80, ..., 0] de ángulos gamma a intentar.


def resolver(x, y, z, pinza, gammas=None, detalles=False):  # Encuentra una solución válida de servos para un punto dado.
    """
    Busca la primera combinación (inclinación de pinza, codo arriba/abajo) cuyos
    4 ángulos quepan en los límites de los servos.
    """
    ultimo = None  # Guarda el último error FueraDeAlcance ocurrido durante la búsqueda.
    for gamma in (gammas or GAMMAS):  # Recorre las inclinaciones gamma (usa las pasadas o GAMMAS por defecto).
        for codo in ("arriba", "abajo"):  # Prueba primero con codo arriba y luego con codo abajo.
            try:  # Intenta calcular y validar los ángulos para esta combinación.
                angulos = cinematica_inversa(x, y, z, gamma, codo)  # Resuelve cinemática inversa.
                servos = a_servos(angulos, pinza)  # Convierte a valores de servo y verifica límites.
                if detalles:  # Si se pidieron detalles adicionales...
                    return servos, {"gamma": gamma, "codo": codo, "angulos": angulos}  # ...devuelve servos y diccionario con info.
                return servos  # Si no se pidieron detalles, devuelve solo la lista de 6 servos.
            except FueraDeAlcance as e:  # Si esta combinación no alcanza o excede límites de servo...
                ultimo = e  # ...guarda el error y continúa con la siguiente combinación.
    raise FueraDeAlcance(f"No hay solución para ({x:.1f}, {y:.1f}, {z:.1f}): {ultimo}")  # Si ninguna combinación sirve, lanza error.


def planear_agarre(x, y, clase):  # Construye la secuencia de pasos para recoger un objeto y llevarlo al destino.
    """
    @brief Genera la secuencia de pasos (nombre, servos) para agarrar un objeto en (x, y) y llevarlo a destino.
    @param x, y: coordenadas del objeto a agarrar en cm.
    @param clase: tipo de objeto ("caja", "bloque", "cono") para determinar altura de agarre y pinza cerrada.
    """
    z = ALTURA_AGARRE.get(clase, 2.0)  # Obtiene la altura de agarre según la clase (o 2.0 cm por defecto)
    return [  # Devuelve una lista de tuplas (nombre_del_paso, lista_de_6_servos)
        ("arriba del objeto", resolver(x, y, z + ALTURA_APROXIMACION, PINZA_ABIERTA)),  # Paso 1: posicionarse arriba con pinza abierta.
        ("bajar",             resolver(x, y, z,                       PINZA_ABIERTA)),  # Paso 2: bajar a la altura de agarre con pinza abierta.
        ("cerrar pinza",      resolver(x, y, z,                       PINZA_CERRADA.get(clase, 80.0))),  # Paso 3: cerrar la pinza sobre el objeto.
        ("levantar",          resolver(x, y, z + ALTURA_APROXIMACION, PINZA_CERRADA.get(clase, 80.0))),  # Paso 4: elevar el objeto sujetado.
        ("llevar a destino", resolver(6.0, -15.0, z + ALTURA_APROXIMACION, PINZA_CERRADA.get(clase, 80.0))),  # Paso 5: trasladar a (6.0, -15.0) arriba.
        ("soltar",             resolver(6.0, -15.0, z + ALTURA_APROXIMACION, PINZA_ABIERTA))  # Paso 6: abrir la pinza para soltar el objeto.
    ]


if __name__ == "__main__":  # Ejecuta este bloque solo si el archivo se corre directamente como script.
    import sys  # Importa sys para leer argumentos pasados desde la línea de comandos.
    x = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0  # Toma x del 1.er argumento o usa 20.0 cm por defecto.
    y = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0  # Toma y del 2.º argumento o usa 0.0 cm por defecto.
    clase = sys.argv[3] if len(sys.argv) > 3 else "caja"  # Toma la clase del 3.er argumento o usa "caja" por defecto.

    z = ALTURA_AGARRE.get(clase, 2.0)  # Obtiene la altura de agarre para la clase elegida.
    try:  # Intenta resolver el punto de agarre inicial con detalles.
        servos, info = resolver(x, y, z, PINZA_ABIERTA, detalles=True)  # Obtiene servos y metadatos (gamma, codo, ángulos).
    except FueraDeAlcance as e:  # Si el punto no es alcanzable...
        raise SystemExit(f"No alcanza: {e}")  # ...termina el script mostrando el motivo.
    th = info["angulos"]  # Extrae la tupla de ángulos (θ1, θ2, θ3, θ4) en grados.
    print(f"Solución: pinza a {info['gamma']}°, codo {info['codo']}")  # Imprime la inclinación y postura de codo elegidas.
    print(f"Ángulos (θ1..θ4): {[round(t, 1) for t in th]}")  # Imprime los 4 ángulos redondeados a 1 decimal.
    print(f"Servos:           {servos}")  # Imprime los 6 valores de servo calculados.
    xc, yc, zc, gc = cinematica_directa(*th)  # Calcula la posición y orientación reales a partir de los ángulos obtenidos.

    xc1, yc1, zc1, gc1 = cinematica_directa(0, 70, -70, -135)  # Prueba cinemática directa con un conjunto fijo de ángulos de ejemplo.
    print(f"Comprobación ejemplo: x={xc1:.2f} y={yc1:.2f} z={zc1:.2f} inclinación={gc1:.1f}°")  # Muestra resultado del ejemplo fijo.
    print(f"Comprobación directa: x={xc:.2f} y={yc:.2f} z={zc:.2f} inclinación={gc:.1f}°")  # Muestra resultado de validar la solución actual.
    try:  # Intenta generar e imprimir toda la secuencia de agarre.
        for nombre, servos in planear_agarre(x, y, clase):  # Recorre cada paso planeado (nombre y servos).
            print(f"  {nombre:18s} -> {servos}")  # Imprime el nombre alineado y los valores de servo de cada paso.
    except FueraDeAlcance as e:  # Si algún paso de la secuencia queda fuera de alcance...
        print("  ", e)  # ...imprime el error sin abortar el resto de la salida.