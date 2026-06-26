#!/usr/bin/env python3
"""
behavior_fsm.py
---------------
PARTE B del reto: "El Guardian".

Maquina de estados (FSM) que vigila el sector frontal con el LiDAR y reacciona
ante las cajas SIN tumbarlas. Implementa el flujo pedido en la seccion 4:

    CRUCERO  ->  CAJA_EN_PISTA  ->  PARAR  ->  ESPERAR_3S  ->  RODEAR  ->  CRUCERO

Distancias (sector frontal +/- sector_frontal_deg):
    alerta  < dist_alerta (0.30 m)  ->  CAJA_EN_PISTA (avanza con cautela)
    parada  < dist_parada (0.15 m)  ->  PARAR  ->  ESPERAR_3S  ->  RODEAR

Bonus "El Tambo" (modo_bonus: 'tambo'): en lugar de rodear, el robot se ALINEA
perpendicular a la cara de la caja y se estaciona a 10 cm (+/- 2).

Topicos:
    sub  /scan                sensor_msgs/LaserScan
    pub  /cmd_vel             geometry_msgs/Twist
    pub  /dist_min_parada     std_msgs/Float32   (para metrics_logger)
    sub  /lateral_correction  std_msgs/Float32   (opcional, del wall_follower)

ESAN - Robotica de Moviles 2026-I  |  Proyecto CapyTown  |  Grupo G4
"""

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


# Estados de la FSM.
CRUCERO = 'CRUCERO'
CAJA_EN_PISTA = 'CAJA_EN_PISTA'
PARAR = 'PARAR'
ESPERAR_3S = 'ESPERAR_3S'
RODEAR = 'RODEAR'
ESTACIONAR = 'ESTACIONAR'   # bonus "El Tambo"
FIN = 'FIN'                 # estado terminal del bonus


class BehaviorFSM(Node):
    def __init__(self):
        super().__init__('behavior_fsm')

        # ---- Parametros ----
        self.declare_parameter('sector_frontal_deg', 45.0)  # +/- grados al frente
        self.declare_parameter('dist_alerta', 0.30)         # m -> CAJA_EN_PISTA
        self.declare_parameter('dist_parada', 0.15)         # m -> PARAR
        self.declare_parameter('vel_crucero', 0.15)         # m/s
        self.declare_parameter('vel_precaucion', 0.07)      # m/s
        self.declare_parameter('vel_giro', 0.5)             # rad/s
        self.declare_parameter('espera_seg', 3.0)           # s detenido
        self.declare_parameter('angulo_rodeo_deg', 30.0)    # grados de giro del rodeo
        self.declare_parameter('avance_rodeo_seg', 2.0)     # s de avance al rodear
        # Bonus El Tambo
        self.declare_parameter('modo_bonus', 'rodear')      # 'rodear' | 'tambo'
        self.declare_parameter('dist_estacion', 0.10)       # m, objetivo de parqueo
        self.declare_parameter('tol_estacion', 0.02)        # m, +/- del objetivo
        self.declare_parameter('tol_alineacion_deg', 5.0)   # grados para "perpendicular"

        self.sector = math.radians(self.get_parameter('sector_frontal_deg').value)
        self.d_alerta = self.get_parameter('dist_alerta').value
        self.d_parada = self.get_parameter('dist_parada').value
        self.v_crucero = self.get_parameter('vel_crucero').value
        self.v_precaucion = self.get_parameter('vel_precaucion').value
        self.w_giro = self.get_parameter('vel_giro').value
        self.espera = self.get_parameter('espera_seg').value
        self.ang_rodeo = math.radians(self.get_parameter('angulo_rodeo_deg').value)
        self.t_avance = self.get_parameter('avance_rodeo_seg').value
        self.modo_bonus = self.get_parameter('modo_bonus').value
        self.d_estacion = self.get_parameter('dist_estacion').value
        self.tol_estacion = self.get_parameter('tol_estacion').value
        self.tol_alin = math.radians(self.get_parameter('tol_alineacion_deg').value)

        # ---- Estado de la FSM ----
        self.estado = CRUCERO
        self.dist_frente = float('inf')
        self.ang_obstaculo = 0.0      # angulo (rad) del punto mas cercano del frente
        self.t_inicio_estado = self.get_clock().now()
        self.fase_rodeo = 0           # 0=girar+, 1=avanzar, 2=girar-, 3=fin
        self._w_lateral = 0.0         # correccion del wall_follower (solo en CRUCERO)
        self._dist_parada_reportada = False

        # ---- ROS I/O ----
        self.create_subscription(LaserScan, '/scan', self.cb_scan, 10)
        self.create_subscription(Float32, '/lateral_correction',
                                 self._cb_lateral, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_dist = self.create_publisher(Float32, '/dist_min_parada', 10)
        self.create_timer(0.1, self.loop_control)  # bucle de control 10 Hz

        self.get_logger().info(
            f'behavior_fsm iniciado en CRUCERO. modo_bonus={self.modo_bonus}')

    # ------------------------------------------------------------------
    def _cb_lateral(self, msg: Float32):
        self._w_lateral = msg.data

    # ------------------------------------------------------------------
    def cb_scan(self, msg: LaserScan):
        """Distancia y angulo del punto mas cercano dentro del sector frontal."""
        d_min = float('inf')
        ang_min = 0.0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            ang = math.atan2(math.sin(ang), math.cos(ang))  # -> [-pi, pi]
            if abs(ang) <= self.sector and r < d_min:
                d_min = r
                ang_min = ang
        self.dist_frente = d_min
        self.ang_obstaculo = ang_min

    # ------------------------------------------------------------------
    def _tiempo_en_estado(self) -> float:
        return (self.get_clock().now() - self.t_inicio_estado).nanoseconds * 1e-9

    def _cambiar(self, nuevo):
        if nuevo != self.estado:
            self.get_logger().info(f'{self.estado} -> {nuevo} '
                                   f'(d_frente={self.dist_frente:.2f} m)')
            self.estado = nuevo
            self.t_inicio_estado = self.get_clock().now()

    def _publicar(self, v, w):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub_cmd.publish(cmd)

    def _reportar_dist_parada(self):
        """Publica la distancia a la que se detuvo (para metrics_logger)."""
        out = Float32()
        out.data = float(self.dist_frente)
        self.pub_dist.publish(out)

    # ------------------------------------------------------------------
    def loop_control(self):
        d = self.dist_frente

        if self.estado == CRUCERO:
            self._dist_parada_reportada = False
            if d < self.d_parada:
                self._cambiar(PARAR)
            elif d < self.d_alerta:
                self._cambiar(CAJA_EN_PISTA)
            else:
                # Avanza recto aplicando la correccion lateral si la hay.
                self._publicar(self.v_crucero, self._w_lateral)

        elif self.estado == CAJA_EN_PISTA:
            if d < self.d_parada:
                self._cambiar(PARAR)
            elif d >= self.d_alerta:
                self._cambiar(CRUCERO)         # se despejo el frente
            else:
                self._publicar(self.v_precaucion, 0.0)  # avanza con cautela

        elif self.estado == PARAR:
            self._publicar(0.0, 0.0)
            if not self._dist_parada_reportada:
                self._reportar_dist_parada()
                self._dist_parada_reportada = True
            self._cambiar(ESPERAR_3S)

        elif self.estado == ESPERAR_3S:
            self._publicar(0.0, 0.0)
            if self._tiempo_en_estado() >= self.espera:
                if self.modo_bonus == 'tambo':
                    self._cambiar(ESTACIONAR)
                else:
                    self.fase_rodeo = 0
                    self._cambiar(RODEAR)

        elif self.estado == RODEAR:
            self._ejecutar_rodeo()

        elif self.estado == ESTACIONAR:
            self._ejecutar_estacionamiento()

        elif self.estado == FIN:
            self._publicar(0.0, 0.0)  # bonus completo: robot estacionado

    # ------------------------------------------------------------------
    def _ejecutar_rodeo(self):
        """Maniobra de evasion en 3 fases: girar +ang, avanzar, girar -ang."""
        t_giro = self.ang_rodeo / self.w_giro
        t = self._tiempo_en_estado()

        if self.fase_rodeo == 0:          # girar a la izquierda (+)
            if t < t_giro:
                self._publicar(0.0, self.w_giro)
            else:
                self.fase_rodeo = 1
                self.t_inicio_estado = self.get_clock().now()

        elif self.fase_rodeo == 1:        # avanzar para bordear la caja
            if t < self.t_avance:
                self._publicar(self.v_crucero, 0.0)
            else:
                self.fase_rodeo = 2
                self.t_inicio_estado = self.get_clock().now()

        elif self.fase_rodeo == 2:        # girar a la derecha (-) para reorientar
            if t < t_giro:
                self._publicar(0.0, -self.w_giro)
            else:
                self.fase_rodeo = 3
                self.t_inicio_estado = self.get_clock().now()

        else:                              # fin del rodeo -> volver a crucero
            self._publicar(0.0, 0.0)
            self._cambiar(CRUCERO)

    # ------------------------------------------------------------------
    def _ejecutar_estacionamiento(self):
        """Bonus 'El Tambo': alinear perpendicular a la cara y parar a 10 cm.

        1) Si el punto mas cercano no esta centrado (ang_obstaculo != 0),
           girar despacio para encararlo -> robot perpendicular a la cara.
        2) Ya alineado, ajustar avance/retroceso hasta d = dist_estacion +/- tol.
        3) En tolerancia: detener y pasar a FIN.
        """
        d = self.dist_frente
        ang = self.ang_obstaculo

        # 1) Alinear: encarar el punto mas cercano de la cara.
        if abs(ang) > self.tol_alin:
            w = self.w_giro * 0.5 * (1.0 if ang > 0 else -1.0)
            self._publicar(0.0, w)
            return

        # 2 y 3) Ya perpendicular: regular la distancia al objetivo.
        error = d - self.d_estacion
        if abs(error) <= self.tol_estacion:
            self._publicar(0.0, 0.0)
            self.get_logger().info(
                f'Estacionado en El Tambo a {d * 100:.1f} cm de la cara.')
            self._cambiar(FIN)
        else:
            # Avance proporcional y lento, saturado, para no tumbar la caja.
            v = max(-0.04, min(0.04, 0.3 * error))
            self._publicar(v, 0.0)


def main(args=None):
    rclpy.init(args=args)
    nodo = BehaviorFSM()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo._publicar(0.0, 0.0)  # asegurar robot detenido al salir
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
