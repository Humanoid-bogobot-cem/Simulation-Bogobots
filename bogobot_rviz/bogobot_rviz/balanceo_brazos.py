"""
Balanceo de brazos tipo caminata para el Bogobot_V1.

Publica /joint_states con los 18 joints en 0, excepto los hombros:
    q1 =  A · sin(2π f t)     brazo de los links "left"  (eje y: adelante/atrás)
    q2 = −A · sin(2π f t)     brazo de los links "right" (contrafase)

Con q positivo el brazo va hacia atrás (comprobado con la FK), así que cuando
un brazo va adelante el otro va atrás, como al caminar.

Es un generador de movimiento sencillo (senoidal), no un generador de marcha.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = [f'q{i}' for i in range(1, 19)]


class BalanceoBrazos(Node):

    def __init__(self):
        super().__init__('balanceo_brazos')
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('amplitude', 0.35)   # [rad] ≈ 20°
        self.declare_parameter('frequency', 0.8)    # [Hz] ciclos de balanceo por segundo

        self.publisher = self.create_publisher(JointState, 'joint_states', 10)
        rate = self.get_parameter('rate').value
        self.timer = self.create_timer(1.0 / rate, self.publicar)
        self.inicio = self.get_clock().now()

    def publicar(self):
        t = (self.get_clock().now() - self.inicio).nanoseconds * 1e-9
        amplitud = self.get_parameter('amplitude').value
        frecuencia = self.get_parameter('frequency').value
        s = math.sin(2 * math.pi * frecuencia * t)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [0.0] * len(JOINT_NAMES)
        msg.position[JOINT_NAMES.index('q1')] = amplitud * s
        msg.position[JOINT_NAMES.index('q2')] = -amplitud * s
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BalanceoBrazos()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
