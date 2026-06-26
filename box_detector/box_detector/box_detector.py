#!/usr/bin/env python3
"""
box_detector.py
---------------
PARTE A del reto: "El Censo".

Nodo ROS2 que detecta cajas con un LiDAR 2D (MS200) y lleva el censo de cuantas
cajas UNICAS ha visto el robot mientras recorre El Jiron Principal.

Pipeline (paso 3 del reto):
    /scan  ->  filtrar (inf/nan/rango)  ->  clustering 1D por discontinuidad
           ->  validar por ancho ~ caja y numero de puntos  ->  centroide (base_link)
           ->  componer con /odom (marco odom)  ->  deduplicar
           ->  publicar /cajas_avistadas (PoseArray) + /cajas_markers (RViz)

Topicos:
    sub  /scan             sensor_msgs/LaserScan
    sub  /odom             nav_msgs/Odometry
    pub  /cajas_avistadas  geometry_msgs/PoseArray
    pub  /cajas_markers    visualization_msgs/MarkerArray

ESAN - Robotica de Moviles 2026-I  |  Proyecto CapyTown  |  Grupo G4
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Pose
from visualization_msgs.msg import Marker, MarkerArray

from box_detector import lidar_utils as lu


class BoxDetector(Node):
    def __init__(self):
        super().__init__('box_detector')

        # ---- Parametros (sobreescribibles con params.yaml) ----
        self.declare_parameter('umbral_salto', 0.12)       # m, salto que separa clusters
        self.declare_parameter('min_puntos', 4)            # puntos minimos por cluster
        self.declare_parameter('ancho_caja', 0.20)         # m, ancho nominal de la caja
        self.declare_parameter('tolerancia_ancho', 0.10)   # m, +/- sobre ancho_caja
        self.declare_parameter('rango_max_deteccion', 3.0) # m, ignora cajas lejanas
        self.declare_parameter('dist_duplicado', 0.30)     # m, misma caja si < esto
        self.declare_parameter('frame_odom', 'odom')       # frame_id de publicacion

        self.umbral_salto = self.get_parameter('umbral_salto').value
        self.min_puntos = int(self.get_parameter('min_puntos').value)
        self.ancho_caja = self.get_parameter('ancho_caja').value
        self.tol_ancho = self.get_parameter('tolerancia_ancho').value
        self.rango_max = self.get_parameter('rango_max_deteccion').value
        self.dist_dup = self.get_parameter('dist_duplicado').value
        self.frame_odom = self.get_parameter('frame_odom').value

        # ---- Estado ----
        self.pose = (0.0, 0.0, 0.0)   # (x, y, yaw) del robot en marco odom
        self.tengo_odom = False
        self.cajas_censo = []         # centroides unicos en marco odom

        # ---- Suscriptores y publicadores ----
        self.create_subscription(LaserScan, '/scan', self.cb_scan, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.pub_cajas = self.create_publisher(PoseArray, '/cajas_avistadas', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/cajas_markers', 10)

        self.get_logger().info('box_detector iniciado. Esperando /scan y /odom...')

    # ------------------------------------------------------------------
    def cb_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = lu.yaw_desde_quaternion(q.x, q.y, q.z, q.w)
        self.pose = (p.x, p.y, yaw)
        self.tengo_odom = True

    # ------------------------------------------------------------------
    def cb_scan(self, msg: LaserScan):
        if not self.tengo_odom:
            return  # sin odom no podemos fijar la caja en el mundo

        # 1) Filtrar lecturas invalidas y fuera de rango.
        puntos = lu.filtrar_scan(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max)
        if not puntos:
            return

        # 2) Clustering 1D por discontinuidad de rango.
        clusters = lu.clustering_1d(puntos, self.umbral_salto)

        # 3) Validar candidatos por numero de puntos y ancho aparente.
        pose_x, pose_y, pose_yaw = self.pose
        detecciones_odom = []

        for c in clusters:
            if len(c) < self.min_puntos:
                continue
            ancho = lu.ancho_cluster(c)
            if abs(ancho - self.ancho_caja) > self.tol_ancho:
                continue

            cx, cy = lu.centroide_cluster(c)            # marco base_link
            if (cx * cx + cy * cy) ** 0.5 > self.rango_max:
                continue

            ox, oy = lu.componer_odom(cx, cy, pose_x, pose_y, pose_yaw)  # marco odom
            detecciones_odom.append((ox, oy))

        # 4) Actualizar el censo deduplicando contra lo ya visto.
        nuevas = 0
        for d in detecciones_odom:
            if not self._ya_censada(d):
                self.cajas_censo.append(d)
                nuevas += 1
        if nuevas:
            self.get_logger().info(
                f'Nuevas cajas: {nuevas}  |  Censo total: {len(self.cajas_censo)}')

        # 5) Publicar resultados.
        self._publicar(msg.header)

    # ------------------------------------------------------------------
    def _ya_censada(self, punto):
        for c in self.cajas_censo:
            if lu.distancia(punto, c) < self.dist_dup:
                return True
        return False

    # ------------------------------------------------------------------
    def _publicar(self, header):
        # PoseArray con el censo completo, en marco odom.
        pa = PoseArray()
        pa.header.stamp = header.stamp
        pa.header.frame_id = self.frame_odom
        for (x, y) in self.cajas_censo:
            p = Pose()
            p.position.x = float(x)
            p.position.y = float(y)
            p.orientation.w = 1.0
            pa.poses.append(p)
        self.pub_cajas.publish(pa)

        # MarkerArray para RViz (cubos naranjas + texto con el id).
        ma = MarkerArray()
        for i, (x, y) in enumerate(self.cajas_censo):
            cubo = Marker()
            cubo.header.frame_id = self.frame_odom
            cubo.header.stamp = header.stamp
            cubo.ns = 'cajas'
            cubo.id = i
            cubo.type = Marker.CUBE
            cubo.action = Marker.ADD
            cubo.pose.position.x = float(x)
            cubo.pose.position.y = float(y)
            cubo.pose.position.z = 0.1
            cubo.pose.orientation.w = 1.0
            cubo.scale.x = self.ancho_caja
            cubo.scale.y = self.ancho_caja
            cubo.scale.z = 0.2
            cubo.color.r = 0.96
            cubo.color.g = 0.62
            cubo.color.b = 0.04
            cubo.color.a = 0.9
            ma.markers.append(cubo)

            # Texto flotante con el numero de caja.
            txt = Marker()
            txt.header.frame_id = self.frame_odom
            txt.header.stamp = header.stamp
            txt.ns = 'cajas_texto'
            txt.id = 1000 + i
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = float(x)
            txt.pose.position.y = float(y)
            txt.pose.position.z = 0.35
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.15
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.text = f'#{i + 1}'
            ma.markers.append(txt)
        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    nodo = BoxDetector()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.get_logger().info(
            f'Censo final: {len(nodo.cajas_censo)} cajas unicas.')
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
