#!/usr/bin/env python3
"""
Nodo de caminata cinemática para visualizar y validar Bogobot_V1 en RViz.

Publica:
  /joint_states          sensor_msgs/JointState     (los 18 joints q1..q18)
  /caminata/marcadores   visualization_msgs/Marker  (trayectoria 3D de ambos pies)
"""

from collections import deque
import math

from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker

from .ik_pierna import crear_solver_pierna

JOINT_NAMES = [f'q{i}' for i in range(1, 19)]

# Posición del origen cadera (q9/q11 y q10/q12) en el frame 'chest' según el URDF
HIP_Z_EN_CHEST = 0.3825 - 0.025  # 0.3575 m
HIP_Y_RIGHT = 0.055              # pierna derecha en tu URDF
HIP_Y_LEFT = -0.055              # pierna izquierda en tu URDF


def trayectoria_pie(fase: float, largo_paso: float, alto_paso: float, altura_cadera: float):
    """
    Devuelve (x, z) del tobillo respecto a la cadera para fase en [0, 1).
      - [0.0, 0.5): apoyo (pie en el suelo, de +L/2 a -L/2)
      - [0.5, 1.0): vuelo (pie levantado en arco, de -L/2 a +L/2)
    """
    u = fase % 1.0
    if u < 0.5:
        s = u / 0.5
        x = (largo_paso / 2.0) * (1.0 - 2.0 * s)
        z = -altura_cadera
    else:
        s = (u - 0.5) / 0.5
        x = -(largo_paso / 2.0) * math.cos(math.pi * s)
        z = -altura_cadera + alto_paso * math.sin(math.pi * s)
    return x, z


class CaminataRviz(Node):

    def __init__(self):
        super().__init__('caminata_rviz')
        self.declare_parameter('rate', 50.0)              # [Hz]
        self.declare_parameter('frecuencia', 0.8)         # [Hz] pasos completos por segundo
        self.declare_parameter('largo_paso', 0.09)        # [m] longitud de zancada
        self.declare_parameter('alto_paso', 0.045)        # [m] altura al levantar el pie
        self.declare_parameter('altura_cadera', 0.29)     # [m] < 0.33 m para evitar singularidad
        self.declare_parameter('balanceo_lateral', 0.02)  # [m] transferencia lateral de peso
        self.declare_parameter('amplitud_brazo', 0.35)    # [rad] balanceo de hombros
        self.declare_parameter('ik_metodo', 'geometrico')

        metodo = self.get_parameter('ik_metodo').value
        self.solver = crear_solver_pierna(metodo)

        self.pub_joints = self.create_publisher(JointState, 'joint_states', 10)
        self.pub_markers = self.create_publisher(Marker, 'caminata/marcadores', 10)

        self.rastro_izq = deque(maxlen=80)
        self.rastro_der = deque(maxlen=80)

        rate = float(self.get_parameter('rate').value)
        self.inicio = self.get_clock().now()
        self.timer = self.create_timer(1.0 / rate, self.actualizar)
        self.get_logger().info(f'Caminata RViz activa (IK: {metodo})')

    def actualizar(self):
        ahora = self.get_clock().now()
        t = (ahora - self.inicio).nanoseconds * 1e-9

        freq = float(self.get_parameter('frecuencia').value)
        largo = float(self.get_parameter('largo_paso').value)
        alto = float(self.get_parameter('alto_paso').value)
        altura = float(self.get_parameter('altura_cadera').value)
        sway = float(self.get_parameter('balanceo_lateral').value)
        amp_brazo = float(self.get_parameter('amplitud_brazo').value)

        # Fases opuestas (desfasadas medio ciclo)
        fase_izq = (freq * t) % 1.0
        fase_der = (fase_izq + 0.5) % 1.0

        # Trayectoria en el plano sagital de cada pie
        x_izq, z_izq = trayectoria_pie(fase_izq, largo, alto, altura)
        x_der, z_der = trayectoria_pie(fase_der, largo, alto, altura)

        # Balanceo lateral: cuando la izquierda apoya (fase_izq en [0, 0.5)),
        # el torso se inclina hacia -Y, así que los pies se desplazan en +Y
        y_sway = sway * math.sin(2.0 * math.pi * fase_izq)

        # Resolver IK de ambas piernas
        izq = self.solver.resolver(x_izq, y_sway, z_izq)
        der = self.solver.resolver(x_der, y_sway, z_der)

        # Brazos en contrafase con sus piernas (q positivo = hacia atrás)
        norm_paso = (largo / 2.0) if largo > 1e-6 else 1.0
        q1_brazo_izq = amp_brazo * (x_izq / norm_paso)
        q2_brazo_der = amp_brazo * (x_der / norm_paso)

        valores = {
            'q1': q1_brazo_izq, 'q3': 0.0, 'q4': 0.0,
            'q2': q2_brazo_der, 'q5': 0.0, 'q6': 0.0,
            # Pierna derecha (y > 0)
            'q7': der.cadera_yaw,
            'q9': der.cadera_roll,
            'q11': der.cadera_pitch,
            'q13': der.rodilla_pitch,
            'q15': der.tobillo_pitch,
            'q17': der.tobillo_roll,
            # Pierna izquierda (y < 0)
            'q8': izq.cadera_yaw,
            'q10': izq.cadera_roll,
            'q12': izq.cadera_pitch,
            'q14': izq.rodilla_pitch,
            'q16': izq.tobillo_pitch,
            'q18': izq.tobillo_roll,
        }

        stamp = ahora.to_msg()
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = JOINT_NAMES
        msg.position = [valores[n] for n in JOINT_NAMES]
        self.pub_joints.publish(msg)

        # Dibujar trayectorias de tobillos en RViz (frame 'chest')
        p_izq = Point(x=x_izq, y=HIP_Y_LEFT + y_sway, z=HIP_Z_EN_CHEST + z_izq)
        p_der = Point(x=x_der, y=HIP_Y_RIGHT + y_sway, z=HIP_Z_EN_CHEST + z_der)
        self.rastro_izq.append(p_izq)
        self.rastro_der.append(p_der)

        if len(self.rastro_izq) >= 2:
            self.pub_markers.publish(
                self._crear_linea(stamp, 0, self.rastro_izq, (0.1, 0.7, 1.0))
            )
            self.pub_markers.publish(
                self._crear_linea(stamp, 1, self.rastro_der, (1.0, 0.3, 0.3))
            )

    def _crear_linea(self, stamp, ident, puntos, rgb):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'chest'
        m.ns = 'trayectoria_pies'
        m.id = ident
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.006
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 0.9
        m.points = list(puntos)
        return m


def main(args=None):
    rclpy.init(args=args)
    node = CaminataRviz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()