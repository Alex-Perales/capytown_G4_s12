"""
test_lidar_utils.py
-------------------
Pruebas de las funciones PURAS del procesamiento LiDAR.
Se ejecutan sin ROS:  pytest -q  (o)  python3 -m pytest

Cubren: filtrado, polar->cartesiano, composicion a odom, clustering 1D,
centroide y ancho de cluster.
"""

import math

from box_detector import lidar_utils as lu


def test_filtrar_descarta_inf_nan_y_fuera_de_rango():
    ranges = [float('inf'), float('nan'), 0.05, 1.0, 50.0]
    pts = lu.filtrar_scan(ranges, angle_min=0.0, angle_increment=0.1,
                          range_min=0.1, range_max=10.0)
    # Solo 1.0 sobrevive (0.05 < range_min, 50 > range_max, inf/nan fuera).
    assert len(pts) == 1
    assert math.isclose(pts[0][1], 1.0)
    assert math.isclose(pts[0][0], 0.3)  # angulo del indice 3


def test_polar_a_cartesiano():
    x, y = lu.polar_a_cartesiano(0.0, 2.0)
    assert math.isclose(x, 2.0) and math.isclose(y, 0.0, abs_tol=1e-9)
    x, y = lu.polar_a_cartesiano(math.pi / 2, 1.0)
    assert math.isclose(x, 0.0, abs_tol=1e-9) and math.isclose(y, 1.0)


def test_componer_odom_traslacion_pura():
    # Sin rotacion: solo se suma la pose del robot.
    ox, oy = lu.componer_odom(1.0, 0.0, pose_x=2.0, pose_y=3.0, pose_yaw=0.0)
    assert math.isclose(ox, 3.0) and math.isclose(oy, 3.0)


def test_componer_odom_rotacion_90():
    # Robot girado +90 deg: un punto al frente (x=1) cae hacia +y en odom.
    ox, oy = lu.componer_odom(1.0, 0.0, pose_x=0.0, pose_y=0.0,
                              pose_yaw=math.pi / 2)
    assert math.isclose(ox, 0.0, abs_tol=1e-9) and math.isclose(oy, 1.0)


def test_yaw_desde_quaternion_90():
    # Quaternion de yaw=90 deg.
    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert math.isclose(lu.yaw_desde_quaternion(*q), math.pi / 2, abs_tol=1e-6)


def test_clustering_separa_por_salto():
    # Dos grupos de rango ~1.0 y ~2.0 con un salto grande en medio.
    pts = [(0.0, 1.00), (0.1, 1.01), (0.2, 1.02),
           (0.3, 2.00), (0.4, 2.01)]
    clusters = lu.clustering_1d(pts, umbral_salto=0.15)
    assert len(clusters) == 2
    assert len(clusters[0]) == 3 and len(clusters[1]) == 2


def test_clustering_un_solo_objeto():
    pts = [(0.0, 1.00), (0.1, 1.01), (0.2, 0.99)]
    clusters = lu.clustering_1d(pts, umbral_salto=0.15)
    assert len(clusters) == 1


def test_centroide_y_ancho():
    # Cluster simetrico alrededor del frente a 1 m.
    pts = [(-0.1, 1.0), (0.0, 1.0), (0.1, 1.0)]
    cx, cy = lu.centroide_cluster(pts)
    assert math.isclose(cx, 1.0, abs_tol=1e-2)
    assert math.isclose(cy, 0.0, abs_tol=1e-6)
    ancho = lu.ancho_cluster(pts)
    assert 0.15 < ancho < 0.25   # ~2 * 1.0 * sin(0.1) ~= 0.20 m


def test_rango_minimo_en_sector():
    # Punto cercano (0.3 m) al frente y otro lejos a un lado fuera de sector.
    ranges = [0.3, 5.0]
    # idx0 -> angulo 0 (frente), idx1 -> angulo 1.5 rad (~86 deg, fuera de +/-45)
    d = lu.rango_minimo_en_sector(ranges, angle_min=0.0, angle_increment=1.5,
                                  range_min=0.1, range_max=10.0,
                                  sector_rad=math.radians(45))
    assert math.isclose(d, 0.3)
