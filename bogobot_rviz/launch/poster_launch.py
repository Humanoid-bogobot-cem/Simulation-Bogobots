"""
Launch para las capturas del póster.

Igual que simulation_launch.py, pero el movimiento lo genera balanceo_brazos
(brazos adelante/atrás en contrafase, como al caminar) en lugar de
joint_publisher, y corre el nodo fk_brazo (esfera + rastro de la mano).
No modifica simulation_launch.py ni joint_publisher.py.

Uso:  ros2 launch bogobot_rviz poster_launch.py
"""

from launch import LaunchDescription
from launch.substitutions import FileContent
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    paquete = FindPackageShare('bogobot_rviz')
    urdf = FileContent(PathJoinSubstitution([paquete, 'urdf', 'humanoid_main.urdf']))
    rviz_config = PathJoinSubstitution([paquete, 'urdf', 'rviz_conf.rviz'])

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': urdf}]),
        Node(
            package='bogobot_rviz',
            executable='balanceo_brazos',
            name='balanceo_brazos',
            output='screen',
            parameters=[{'amplitude': 0.35, 'frequency': 0.8}]),
        Node(
            package='bogobot_rviz',
            executable='fk_brazo',
            name='fk_brazo',
            output='screen',
            parameters=[{'largo_rastro': 40}]),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config]),
    ])
