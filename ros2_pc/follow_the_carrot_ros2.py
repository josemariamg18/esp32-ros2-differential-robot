#!/usr/bin/env python3
# ============================================================================
#  TAREA 7 (PC ROS 2): NODO FOLLOW THE CARROT EN PYTHON (rclpy)
# ============================================================================

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose2D
from geometry_msgs.msg import Twist


class FollowTheCarrotNode(Node):
    """Nodo ROS 2 que ejecuta Follow the carrot en el PC y publica en /cmd_vel."""

    def __init__(self):
        super().__init__('follow_the_carrot_ros2_node')

        # --------------------------------------------------------------------
        # 1. WAYPOINTS Y PARÁMETROS DE FOLLOW THE CARROT
        # --------------------------------------------------------------------
        # Trayectoria por defecto: triángulo (0,0) -> (1,1) -> (0,1) -> (0,0)
        self.waypoints = [
            (0.00, 0.00),
            (1.00, 1.00),
            (0.00, 1.00),
            (0.00, 0.00),
        ]

        self.l_eje_m = 0.224              # Distancia centro-centro entre ruedas (m)

        self.vel_base_m_s       = 0.14    # Velocidad lineal base de avance (m/s)
        self.k_carrot           = 0.12    # Ganancia angular [(m/s)/rad]
        self.correccion_max_m_s = 0.12    # Saturación de corrección diferencial por rueda (m/s)
        self.dist_lookahead_m   = 0.25    # Distancia de anticipación del punto zanahoria (m)
        self.dist_cambio_wp_m   = 0.15    # Radio para pasar suavemente al siguiente tramo (m)
        self.tolerancia_meta_m  = 0.08    # Radio de parada definitiva en el último waypoint (m)

        self.timeout_pose_s     = 1.0     # Parada de seguridad si no llega /robot_pose en 1 s
        self.periodo_control_s  = 0.05    # Periodo del lazo de control: 50 ms (20 Hz)

        # --------------------------------------------------------------------
        # 2. VARIABLES DE ESTADO
        # --------------------------------------------------------------------
        self.x_robot            = 0.0
        self.y_robot            = 0.0
        self.theta_robot        = 0.0
        self.pose_recibida      = False
        self.tiempo_ultima_pose = None

        self.tramo_actual       = 0       # Índice del punto inicial A del segmento activo
        self.tarea_finalizada   = False

        # --------------------------------------------------------------------
        # 3. SUSCRIPTOR /robot_pose, PUBLICADOR /cmd_vel Y TIMER (20 Hz)
        # --------------------------------------------------------------------
        self.sub_pose = self.create_subscription(
            Pose2D,
            '/robot_pose',
            self.callback_pose,
            qos_profile_sensor_data,
        )

        self.pub_cmd_vel = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
        )

        self.timer = self.create_timer(self.periodo_control_s, self.ejecutar_control)

        self.get_logger().info(
            'Nodo Follow the Carrot iniciado. Esperando mensajes en /robot_pose desde el ESP32...'
        )

    # ------------------------------------------------------------------------
    # 4. FUNCIONES AUXILIARES GEOMÉTRICAS
    # ------------------------------------------------------------------------
    @staticmethod
    def normalizar_angulo(ang: float) -> float:
        while ang > math.pi:
            ang -= 2.0 * math.pi  # Mantiene ángulo <= +PI
        while ang < -math.pi:
            ang += 2.0 * math.pi  # Mantiene ángulo >= -PI
        return ang

    @staticmethod
    def saturar(valor: float, minimo: float, maximo: float) -> float:
        return max(minimo, min(valor, maximo))

    def calcular_punto_carrot(self, punto_a, punto_b):
        ax, ay = punto_a
        bx, by = punto_b

        vx = bx - ax
        vy = by - ay
        longitud = math.hypot(vx, vy)

        # Evita división por cero si coinciden dos waypoints
        if longitud < 1e-4:
            return bx, by

        ux = vx / longitud
        uy = vy / longitud

        # Proyección del robot sobre el segmento [A -> B]
        proj = (self.x_robot - ax) * ux + (self.y_robot - ay) * uy
        if proj < 0.0:
            proj = 0.0

        # Adelanta el punto zanahoria sin superar B
        s_carrot = proj + self.dist_lookahead_m
        if s_carrot > longitud:
            s_carrot = longitud

        x_carrot = ax + s_carrot * ux
        y_carrot = ay + s_carrot * uy
        return x_carrot, y_carrot

    # ------------------------------------------------------------------------
    # 5. CALLBACK DE /robot_pose Y PUBLICACIÓN DE /cmd_vel
    # ------------------------------------------------------------------------
    def callback_pose(self, msg: Pose2D):
        self.x_robot            = float(msg.x)
        self.y_robot            = float(msg.y)
        self.theta_robot        = float(msg.theta)
        self.tiempo_ultima_pose = self.get_clock().now()

        if not self.pose_recibida:
            self.pose_recibida = True
            self.get_logger().info(
                f'Primera pose recibida: x={self.x_robot:.3f}, y={self.y_robot:.3f}, '
                f'theta={self.theta_robot:.3f} rad. Iniciando seguimiento...'
            )

    def publicar_velocidad(self, v_lineal: float, w_angular: float):
        cmd = Twist()
        cmd.linear.x  = float(v_lineal)
        cmd.angular.z = float(w_angular)
        self.pub_cmd_vel.publish(cmd)

    # ------------------------------------------------------------------------
    # 6. LAZO PRINCIPAL DE FOLLOW THE CARROT (20 Hz)
    # ------------------------------------------------------------------------
    def ejecutar_control(self):
        # Si aún no hay pose o no hay waypoints válidos, detiene el robot
        if not self.pose_recibida or len(self.waypoints) < 2:
            self.publicar_velocidad(0.0, 0.0)
            return

        # Watchdog: si no llega /robot_pose en más de 1 s, manda parada
        edad_pose_s = (self.get_clock().now() - self.tiempo_ultima_pose).nanoseconds * 1e-9
        if edad_pose_s > self.timeout_pose_s:
            self.get_logger().warn(
                'Sin datos recientes en /robot_pose (> 1.0 s). Enviando parada de seguridad.',
                throttle_duration_sec=2.0,
            )
            self.publicar_velocidad(0.0, 0.0)
            return

        if self.tarea_finalizada:
            self.publicar_velocidad(0.0, 0.0)
            return

        punto_a = self.waypoints[self.tramo_actual]
        punto_b = self.waypoints[self.tramo_actual + 1]
        dist_a_b = math.hypot(punto_b[0] - self.x_robot, punto_b[1] - self.y_robot)
        es_ultimo_tramo = (self.tramo_actual >= len(self.waypoints) - 2)

        # Criterio de llegada a meta definitiva
        if es_ultimo_tramo and dist_a_b <= self.tolerancia_meta_m:
            self.tarea_finalizada = True
            self.publicar_velocidad(0.0, 0.0)
            self.get_logger().info(
                f'META ALCANZADA en pose ({self.x_robot:.3f}, {self.y_robot:.3f}, '
                f'{self.theta_robot:.3f} rad). Robot detenido.'
            )
            return

        # Transición suave al siguiente segmento antes de llegar a B
        if (not es_ultimo_tramo) and dist_a_b <= self.dist_cambio_wp_m:
            self.tramo_actual += 1
            punto_a = self.waypoints[self.tramo_actual]
            punto_b = self.waypoints[self.tramo_actual + 1]
            self.get_logger().info(
                f'Cambiando al tramo {self.tramo_actual}: {punto_a} -> {punto_b}'
            )

        # Punto zanahoria y error angular en [-pi, pi]
        x_carrot, y_carrot = self.calcular_punto_carrot(punto_a, punto_b)
        theta_objetivo = math.atan2(y_carrot - self.y_robot, x_carrot - self.x_robot)
        error_theta = self.normalizar_angulo(theta_objetivo - self.theta_robot)

        # Ley de control equivalente a Tarea 5 convertida a (v, w) para /cmd_vel
        correccion = self.saturar(
            self.k_carrot * error_theta,
            -self.correccion_max_m_s,
            self.correccion_max_m_s,
        )
        v_cmd = self.vel_base_m_s
        w_cmd = (2.0 * correccion) / self.l_eje_m

        self.publicar_velocidad(v_cmd, w_cmd)

        self.get_logger().info(
            f'Tramo {self.tramo_actual} | Pose=({self.x_robot:.2f}, {self.y_robot:.2f}, '
            f'{self.theta_robot:.2f}) | Carrot=({x_carrot:.2f}, {y_carrot:.2f}) | '
            f'e_th={error_theta:.2f} -> v={v_cmd:.2f}, w={w_cmd:.2f}',
            throttle_duration_sec=0.5,
        )


def main(args=None):
    rclpy.init(args=args)
    nodo = FollowTheCarrotNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        nodo.get_logger().info('Interrupción por teclado (Ctrl+C): enviando parada al robot...')
        nodo.publicar_velocidad(0.0, 0.0)
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
