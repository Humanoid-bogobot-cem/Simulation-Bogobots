from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'bogobot_rviz'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name,'urdf'), glob('urdf/*')),
        #(os.path.join('share', package_name), glob('meshes/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='leog',
    maintainer_email='leo_gracidam@hotmail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'joint_publisher = bogobot_rviz.joint_publisher:main',
            'fk_brazo = bogobot_rviz.fk_brazo_node:main',
            'balanceo_brazos = bogobot_rviz.balanceo_brazos:main',
            'caminata_rviz = bogobot_rviz.caminata_rviz:main',
        ],
    },
)
