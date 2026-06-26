"""
lidar_utils.py
--------------
Funciones PURAS (sin estado, sin ROS) para procesar un LiDAR 2D
(sensor_msgs/LaserScan) del reto CapyTown - "El Censo y el Guardian de las Cajas".

Al ser puras se pueden probar de forma aislada (ver test/) y reutilizar tanto
en el detector (Parte A) como en la FSM (Parte B).

Convencion de marcos (ROS REP-103):
    base_link -> x hacia adelante, y hacia la izquierda, angulo CCW (anti-horario).

ESAN - Robotica de Moviles 2026-I  |  Proyecto CapyTown
"""

import math
from typing import List, Tuple

# Un "punto" del barrido se representa como (angulo, rango) en coordenadas polares.
PuntoPolar = Tuple[float, float]


def filtrar_scan(ranges: List[float],
                 angle_min: float,
                 angle_increment: float,
                 range_min: float,
                 range_max: float) -> List[PuntoPolar]:
    """Convierte el arreglo crudo de rangos en una lista de puntos validos.

    Descarta lecturas inf/nan y las que caen fuera del rango fisico del sensor
    [range_min, range_max]. Devuelve tuplas (angulo, rango) en orden de barrido.

    Este es el paso 3.3 del reto: "Filtrado previo".
    """
    puntos: List[PuntoPolar] = []
    for i, r in enumerate(ranges):
        # math.isfinite() descarta inf y nan de una sola vez.
        if not math.isfinite(r):
            continue
        if r < range_min or r > range_max:
            continue
        angulo = angle_min + i * angle_increment
        puntos.append((angulo, r))
    return puntos


def polar_a_cartesiano(angulo: float, rango: float) -> Tuple[float, float]:
    """Pasa de (angulo, rango) a (x, y) en el marco del robot (base_link).

    x = r*cos(theta) ,  y = r*sin(theta)   (paso 3.2 del reto).
    """
    x = rango * math.cos(angulo)
    y = rango * math.sin(angulo)
    return x, y


def componer_odom(x_robot: float, y_robot: float,
                  pose_x: float, pose_y: float, pose_yaw: float
                  ) -> Tuple[float, float]:
    """Transforma un punto del marco del robot (base_link) al marco 'odom'.

    Aplica T_odom_base: rotacion por el yaw del robot + traslacion por su
    posicion en odom. Asi la caja queda FIJA en el mundo aunque el robot se mueva
    (paso 3.2 del reto).

        [x_odom]   [cos(yaw)  -sin(yaw)] [x_robot]   [pose_x]
        [y_odom] = [sin(yaw)   cos(yaw)] [y_robot] + [pose_y]
    """
    c = math.cos(pose_yaw)
    s = math.sin(pose_yaw)
    x_odom = c * x_robot - s * y_robot + pose_x
    y_odom = s * x_robot + c * y_robot + pose_y
    return x_odom, y_odom


def yaw_desde_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extrae el yaw (rotacion en Z) de un quaternion. Util para leer /odom."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def clustering_1d(puntos: List[PuntoPolar],
                  umbral_salto: float) -> List[List[PuntoPolar]]:
    """Agrupa puntos consecutivos del barrido por DISCONTINUIDAD de rango.

    Recorre los puntos en orden angular. Si el salto de rango entre un punto
    y el siguiente supera 'umbral_salto', cierra el cluster actual y abre uno
    nuevo. Es el clustering 1D clasico para LiDAR de un solo plano (paso 3.3).

    Nota didactica: un objeto compacto (caja) produce puntos con rango similar;
    un borde -> pared/fondo produce un salto grande que separa los clusters.
    """
    if not puntos:
        return []

    clusters: List[List[PuntoPolar]] = []
    cluster_actual: List[PuntoPolar] = [puntos[0]]

    for i in range(1, len(puntos)):
        r_prev = puntos[i - 1][1]
        r_act = puntos[i][1]
        if abs(r_act - r_prev) > umbral_salto:
            clusters.append(cluster_actual)
            cluster_actual = [puntos[i]]
        else:
            cluster_actual.append(puntos[i])

    clusters.append(cluster_actual)
    return clusters


def centroide_cluster(cluster: List[PuntoPolar]) -> Tuple[float, float]:
    """Centroide del cluster en (x, y) del marco del robot.

    Promedia los puntos ya convertidos a cartesiano -- mas estable que
    promediar angulo y rango por separado.
    """
    sx = 0.0
    sy = 0.0
    for ang, r in cluster:
        x, y = polar_a_cartesiano(ang, r)
        sx += x
        sy += y
    n = len(cluster)
    return sx / n, sy / n


def ancho_cluster(cluster: List[PuntoPolar]) -> float:
    """Ancho aparente del cluster: distancia entre su primer y ultimo punto.

    Es la "huella" del objeto vista por el LiDAR; se usa para validar que el
    cluster tenga el tamano de una caja y descartar paredes (muy anchas) o
    ruido (muy angosto).
    """
    if len(cluster) < 2:
        return 0.0
    x0, y0 = polar_a_cartesiano(*cluster[0])
    x1, y1 = polar_a_cartesiano(*cluster[-1])
    return math.hypot(x1 - x0, y1 - y0)


def distancia(p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
    """Distancia euclidiana entre dos puntos (x, y)."""
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def rango_minimo_en_sector(ranges: List[float],
                           angle_min: float,
                           angle_increment: float,
                           range_min: float,
                           range_max: float,
                           sector_rad: float) -> float:
    """Distancia minima valida dentro del sector frontal +/- sector_rad.

    Util para la FSM (Parte B): vigila el frente del robot. Devuelve inf si no
    hay lecturas validas en el sector.
    """
    d_min = float('inf')
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        if r < range_min or r > range_max:
            continue
        ang = angle_min + i * angle_increment
        # Normalizar a [-pi, pi] para comparar con un sector centrado en 0.
        ang = math.atan2(math.sin(ang), math.cos(ang))
        if abs(ang) <= sector_rad:
            d_min = min(d_min, r)
    return d_min
