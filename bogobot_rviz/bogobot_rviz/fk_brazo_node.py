"""
Nodo de cinemática directa del brazo izquierdo (chest → link_left_palm).

En cada mensaje de /joint_states:
  1. arma el diccionario {joint: ángulo},
  2. calcula la pose de la mano con fk_brazo.fk(),
  3. publica el resultado:
       /fk/mano_izquierda  geometry_msgs/PointStamped  (posición, para usarla en código)
       /fk/marcador        visualization_msgs/Marker   (esfera + rastro, para verla en RViz)

No mueve el robot: solo calcula y publica dónde está la mano.
"""

from collections import deque

from geometry_msgs.msg import Point
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker

from .fk_brazo import BASE
from .fk_brazo import fk
from .fk_brazo import MANO_LINK_LEFT
from .fk_brazo import posicion


class FkBrazoNode(Node):

    def __init__(self):
        super().__init__('fk_brazo')
        self.declare_parameter('efector', MANO_LINK_LEFT)
        self.declare_parameter('frame_base', BASE)
        self.declare_parameter('diametro', 0.04)        # [m] tamaño de la esfera
        self.declare_parameter('largo_rastro', 60)      # puntos guardados del recorrido

        self.efector = self.get_parameter('efector').value
        self.base = self.get_parameter('frame_base').value
        self.diametro = float(self.get_parameter('diametro').value)
        self.rastro = deque(maxlen=int(self.get_parameter('largo_rastro').value))

        self.pub_punto = self.create_publisher(PointStamped, 'fk/mano_izquierda', 10)
        self.pub_marcador = self.create_publisher(Marker, 'fk/marcador', 10)
        self.create_subscription(JointState, 'joint_states', self.al_recibir_joints, 10)
        self.get_logger().info(f'FK activa: {self.base} → {self.efector}')

    def al_recibir_joints(self, msg):
        angulos = dict(zip(msg.name, msg.position))
        try:
            T = fk(angulos, self.efector, self.base)
        except (KeyError, ValueError) as error:
            self.get_logger().warn(f'No pude calcular la FK: {error}',
                                   throttle_duration_sec=2.0)
            return
        x, y, z = (float(v) for v in posicion(T))

        punto = PointStamped()
        punto.header.stamp = msg.header.stamp
        punto.header.frame_id = self.base
        punto.point = Point(x=x, y=y, z=z)
        self.pub_punto.publish(punto)

        self.rastro.append(Point(x=x, y=y, z=z))
        self.pub_marcador.publish(self.esfera(msg.header.stamp, punto.point))
        if len(self.rastro) >= 2:
            self.pub_marcador.publish(self.linea_rastro(msg.header.stamp))

        self.get_logger().info(f'Mano (FK): x={x:+.4f}  y={y:+.4f}  z={z:+.4f} m',
                               throttle_duration_sec=1.0)

    def marcador_base(self, stamp, ident, tipo):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = self.base
        m.ns = 'fk_brazo'
        m.id = ident
        m.type = tipo
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def esfera(self, stamp, centro):
        m = self.marcador_base(stamp, 0, Marker.SPHERE)
        m.pose.position = centro
        m.scale.x = m.scale.y = m.scale.z = self.diametro
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.9
        return m

    def linea_rastro(self, stamp):
        m = self.marcador_base(stamp, 1, Marker.LINE_STRIP)
        m.points = list(self.rastro)
        m.scale.x = 0.005                               # grosor de la línea [m]
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.8, 0.0, 0.8
        return m


def main(args=None):
    rclpy.init(args=args)
    node = FkBrazoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
