#!/usr/bin/env python3
"""
metrics_logger.py
-----------------
Nodo de METRICAS del reto (seccion 6: metricas_lidar.csv).

Compara las cajas detectadas (/cajas_avistadas) contra un ground-truth
declarado por parametro (posiciones reales medidas con cinta) y calcula por
corrida:
    VP  (verdaderos positivos)  : caja real detectada
    FP  (falsos positivos)      : deteccion sin caja real cerca
    FN  (falsos negativos)      : caja real no detectada
    tasa_deteccion = VP / (VP + FN)
    error_pos_prom_cm : distancia media VP <-> caja real (en cm)

Tambien escucha (opcional) /dist_min_parada (std_msgs/Float32, en metros) que
publica behavior_fsm para registrar la distancia minima de parada de la corrida.

Al apagar el nodo (Ctrl+C) APENDE una fila a 'metricas_lidar.csv' con el
numero de corrida indicado por parametro. Asi se acumulan las 10 corridas en
un solo archivo (crea la cabecera si el archivo no existe).

Esquema de columnas (igual al de la tabla del reto):
    corrida, cajas_reales, cajas_detectadas, VP, FP, FN,
    tasa_deteccion, error_pos_prom_cm, dist_min_parada_cm, colisiones, rodeo_exitoso

ESAN - Robotica de Moviles 2026-I  |  Proyecto CapyTown  |  Grupo G4
"""

import csv
import math
import os

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Float32


COLUMNAS = ['corrida', 'cajas_reales', 'cajas_detectadas', 'VP', 'FP', 'FN',
            'tasa_deteccion', 'error_pos_prom_cm', 'dist_min_parada_cm',
            'colisiones', 'rodeo_exitoso']


class MetricsLogger(Node):
    def __init__(self):
        super().__init__('metrics_logger')

        # Ground-truth: lista plana [x1, y1, x2, y2, ...] en marco odom.
        self.declare_parameter('ground_truth', [
            1.0, 0.5,
            2.0, -0.5,
            3.0, 0.4,
        ])
        self.declare_parameter('tolerancia_match', 0.30)  # m para contar VP
        self.declare_parameter('archivo_csv', 'metricas_lidar.csv')
        self.declare_parameter('corrida', 1)              # numero de corrida (1-10)
        self.declare_parameter('colisiones', 0)           # se anota a mano si ocurre
        self.declare_parameter('rodeo_exitoso', 'Si')     # Si/No de la corrida

        gt_plano = list(self.get_parameter('ground_truth').value)
        self.gt = [(gt_plano[i], gt_plano[i + 1])
                   for i in range(0, len(gt_plano) - 1, 2)]
        self.tol = self.get_parameter('tolerancia_match').value
        self.archivo = self.get_parameter('archivo_csv').value
        self.corrida = int(self.get_parameter('corrida').value)
        self.colisiones = int(self.get_parameter('colisiones').value)
        self.rodeo_exitoso = self.get_parameter('rodeo_exitoso').value

        self.ultimas_detecciones = []
        self.dist_min_parada = float('inf')   # m; se actualiza desde la FSM

        self.create_subscription(
            PoseArray, '/cajas_avistadas', self.cb_cajas, 10)
        self.create_subscription(
            Float32, '/dist_min_parada', self.cb_dist_parada, 10)
        self.get_logger().info(
            f'metrics_logger iniciado. Corrida {self.corrida} | '
            f'ground-truth: {len(self.gt)} cajas.')

    def cb_cajas(self, msg: PoseArray):
        self.ultimas_detecciones = [
            (p.position.x, p.position.y) for p in msg.poses]

    def cb_dist_parada(self, msg: Float32):
        # Guardamos la menor distancia de parada reportada en la corrida.
        if math.isfinite(msg.data):
            self.dist_min_parada = min(self.dist_min_parada, msg.data)

    # ------------------------------------------------------------------
    def calcular(self):
        """Emparejamiento codicioso deteccion <-> caja real dentro de tolerancia."""
        det = list(self.ultimas_detecciones)
        gt_libres = list(self.gt)
        vp = 0
        errores = []

        for d in det:
            mejor_idx = -1
            mejor_dist = self.tol
            for i, g in enumerate(gt_libres):
                dist = math.hypot(d[0] - g[0], d[1] - g[1])
                if dist < mejor_dist:
                    mejor_dist = dist
                    mejor_idx = i
            if mejor_idx >= 0:
                vp += 1
                errores.append(mejor_dist)
                gt_libres.pop(mejor_idx)

        fp = len(det) - vp           # detecciones sin pareja
        fn = len(gt_libres)          # cajas reales sin detectar
        tasa = vp / (vp + fn) if (vp + fn) > 0 else 0.0
        err_cm = (sum(errores) / len(errores) * 100.0) if errores else 0.0
        return vp, fp, fn, tasa, err_cm

    # ------------------------------------------------------------------
    def guardar_csv(self):
        vp, fp, fn, tasa, err_cm = self.calcular()
        dist_cm = (self.dist_min_parada * 100.0
                   if math.isfinite(self.dist_min_parada) else '')

        fila = {
            'corrida': self.corrida,
            'cajas_reales': len(self.gt),
            'cajas_detectadas': len(self.ultimas_detecciones),
            'VP': vp, 'FP': fp, 'FN': fn,
            'tasa_deteccion': round(tasa, 3),
            'error_pos_prom_cm': round(err_cm, 1),
            'dist_min_parada_cm': (round(dist_cm, 1) if dist_cm != '' else ''),
            'colisiones': self.colisiones,
            'rodeo_exitoso': self.rodeo_exitoso,
        }

        existe = os.path.isfile(self.archivo)
        with open(self.archivo, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=COLUMNAS)
            if not existe:
                w.writeheader()
            w.writerow(fila)

        self.get_logger().info(
            f'CSV actualizado ({self.archivo}) corrida {self.corrida}: '
            f'VP={vp} FP={fp} FN={fn} tasa={tasa:.2f} err={err_cm:.1f}cm')


def main(args=None):
    rclpy.init(args=args)
    nodo = MetricsLogger()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.guardar_csv()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
