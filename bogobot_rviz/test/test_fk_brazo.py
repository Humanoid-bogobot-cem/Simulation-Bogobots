"""
Pruebas de la cinemática directa del brazo izquierdo (chest → link_left_palm).

Ejecutar desde la carpeta raíz del paquete:

    pytest -v test/test_fk_brazo.py

Cadena probada: chest → q1 → q3 → q4 → link_left_palm.
Unidades: radianes y metros.
"""

import math
from pathlib import Path
import re

from bogobot_rviz.fk_brazo import cadena
from bogobot_rviz.fk_brazo import fk
from bogobot_rviz.fk_brazo import fk_frames
from bogobot_rviz.fk_brazo import JOINTS_BRAZOS
from bogobot_rviz.fk_brazo import joints_desde_urdf
from bogobot_rviz.fk_brazo import MANO_LINK_LEFT
from bogobot_rviz.fk_brazo import posicion
import numpy as np
import pytest

MANO = MANO_LINK_LEFT
TOL = 1e-9            # cálculos exactos: solo error de redondeo de la computadora
TOL_ROS_POS = 1e-3    # 1 mm contra ROS
TOL_ROS_ROT = 5e-3    # elementos de la matriz de rotación contra ROS
URDF = Path(__file__).resolve().parents[1] / 'urdf' / 'humanoid_main.urdf'


def angulos(q1=0.0, q3=0.0, q4=0.0):
    """Arma el diccionario de ángulos del brazo izquierdo."""
    return {'q1': q1, 'q3': q3, 'q4': q4}


def pose_aleatoria(semilla):
    """Pose aleatoria reproducible (misma semilla → mismos ángulos)."""
    rng = np.random.default_rng(semilla)
    return angulos(*rng.uniform(-math.pi, math.pi, 3))


# ---------------------------------------------------------------------------
# 0. Los datos del módulo son los del URDF del paquete
# ---------------------------------------------------------------------------

def test_0_constantes_coinciden_con_urdf():
    """Las medidas escritas en fk_brazo.py son las mismas del URDF."""
    if not URDF.exists():
        pytest.skip(f'No encontré {URDF}')
    del_urdf = joints_desde_urdf(str(URDF))
    for nombre in ('q1', 'q3', 'q4'):
        assert del_urdf[nombre] == JOINTS_BRAZOS[nombre], (
            f'{nombre} en fk_brazo.py no coincide con el URDF')
    assert [j.nombre for j in cadena(MANO)] == ['q1', 'q3', 'q4']


# ---------------------------------------------------------------------------
# 1. Pose cero
# ---------------------------------------------------------------------------

def test_1_pose_cero_es_suma_de_offsets():
    """Con todo en 0, la mano está en la suma de los origin xyz."""
    suma = sum(np.array(j.xyz) for j in cadena(MANO))
    T = fk(angulos(), MANO)
    np.testing.assert_allclose(posicion(T), suma, atol=TOL)
    np.testing.assert_allclose(posicion(T), [0.0, -0.134, 0.416], atol=TOL)
    np.testing.assert_allclose(T[:3, :3], np.eye(3), atol=TOL)


# ---------------------------------------------------------------------------
# 2. La rotación siempre es una rotación válida
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('semilla', range(10))
def test_2_rotacion_valida(semilla):
    """R es ortonormal (R^T R = I), det(R) = +1 y la última fila es [0 0 0 1]."""
    T = fk(pose_aleatoria(semilla), MANO)
    R = T[:3, :3]
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=TOL)
    assert np.linalg.det(R) == pytest.approx(1.0, abs=TOL)
    np.testing.assert_allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=TOL)


# ---------------------------------------------------------------------------
# 3. Invariantes geométricos
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('semilla', range(5))
@pytest.mark.parametrize('joint', ['q1', 'q3', 'q4'])
def test_3_girar_un_joint_no_cambia_su_distancia_a_la_mano(joint, semilla):
    """
    Al girar un joint, la mano se mueve en un círculo alrededor de su eje.

    Por eso no cambian: (a) la posición del joint, (b) la distancia
    joint→mano y (c) la componente de joint→mano a lo largo del eje.
    """
    base = pose_aleatoria(semilla)
    j = JOINTS_BRAZOS[joint]
    referencia = None
    for q in np.linspace(-math.pi, math.pi, 7):
        frames = fk_frames(dict(base, **{joint: q}), MANO)
        T_joint = frames[j.hijo]          # su origen es el centro del joint
        p_joint = T_joint[:3, 3]
        eje_mundo = T_joint[:3, :3] @ np.array(j.eje)
        v = posicion(frames[MANO]) - p_joint
        medida = (p_joint, np.linalg.norm(v), float(v @ eje_mundo))
        if referencia is None:
            referencia = medida
            continue
        np.testing.assert_allclose(medida[0], referencia[0], atol=TOL)
        assert medida[1] == pytest.approx(referencia[1], abs=TOL)
        assert medida[2] == pytest.approx(referencia[2], abs=TOL)


# ---------------------------------------------------------------------------
# 4. Casos calculados a mano (un solo joint a ±90° o 180°)
# ---------------------------------------------------------------------------

CASOS_A_MANO = [
    # (descripción, ángulos, posición esperada de la mano)
    ('q1=+90 brazo hacia atras', angulos(q1=math.pi / 2), (-0.164, -0.134, 0.580)),
    ('q1=-90 brazo hacia adelante', angulos(q1=-math.pi / 2), (0.164, -0.134, 0.580)),
    ('q1=180 brazo hacia arriba', angulos(q1=math.pi), (0.0, -0.134, 0.744)),
    ('q3=+90 hacia el centro', angulos(q3=math.pi / 2), (0.0, 0.030, 0.580)),
    ('q3=-90 hacia afuera', angulos(q3=-math.pi / 2), (0.0, -0.298, 0.580)),
    ('q4=+90 no mueve el origen', angulos(q4=math.pi / 2), (0.0, -0.134, 0.416)),
]


@pytest.mark.parametrize('angs, esperado',
                         [c[1:] for c in CASOS_A_MANO],
                         ids=[c[0] for c in CASOS_A_MANO])
def test_4_casos_a_mano(angs, esperado):
    """Comparación contra cuentas hechas en papel (ver docs, sección 2.4)."""
    np.testing.assert_allclose(posicion(fk(angs, MANO)), esperado, atol=TOL)


def test_4_q4_solo_cambia_orientacion():
    """q4=+90° gira la palma: su orientación debe ser exactamente Rx(90°)."""
    R = fk(angulos(q4=math.pi / 2), MANO)[:3, :3]
    rx90 = np.array([[1.0, 0.0, 0.0],
                     [0.0, 0.0, -1.0],
                     [0.0, 1.0, 0.0]])
    np.testing.assert_allclose(R, rx90, atol=TOL)


# ---------------------------------------------------------------------------
# 5. Comparación contra la "verdad" de ROS (robot_state_publisher + tf2_echo)
# ---------------------------------------------------------------------------
#
# Para cada pose: publica los ángulos, corre
#     ros2 run tf2_ros tf2_echo chest link_left_palm -p 6
# y pega abajo, en 'tf2_echo', un bloque de lo que imprime (desde "At time"
# hasta la matriz). Basta con que incluya las líneas Translation y Quaternion.
# Mientras el texto esté vacío, la prueba aparece como SKIPPED.

MEDICIONES_ROS = [
    {
        'angulos': angulos(q1=0.0, q3=0.0, q4=0.0),
        'tf2_echo': """
- Translation: [0.000000, -0.134000, 0.416000]
- Rotation: in Quaternion (xyzw) [0.000000, 0.000000, 0.000000, 1.000000]
""",
    },
    {
        'angulos': angulos(q1=0.5, q3=-0.3, q4=0.8),
        'tf2_echo': """
- Translation: [-0.075114, -0.182465, 0.442505]
- Rotation: in Quaternion (xyzw) [0.239713, 0.239713, -0.061209, 0.938791]
""",
    },
    {
        'angulos': angulos(q1=-1.0, q3=0.7, q4=-0.4),
        'tf2_echo': """
- Translation: [0.105549, -0.028348, 0.512228]
- Rotation: in Quaternion (xyzw) [0.131144, -0.474042, 0.071644, 0.867728]
""",
    },
]


def leer_tf2_echo(texto):
    """Extrae (posición, cuaternión xyzw) del ÚLTIMO bloque impreso por tf2_echo."""
    traslaciones = re.findall(r'Translation:\s*\[([^\]]+)\]', texto)
    cuaterniones = re.findall(r'Quaternion[^\[]*\[([^\]]+)\]', texto)
    if not traslaciones:
        return None, None
    pos = np.array([float(v) for v in traslaciones[-1].split(',')])
    quat = None
    if cuaterniones:
        quat = np.array([float(v) for v in cuaterniones[-1].split(',')])
    return pos, quat


def cuaternion_a_matriz(q):
    """Convierte un cuaternión (x, y, z, w) en matriz de rotación 3x3."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def test_5a_lector_de_tf2_echo():
    """El lector entiende el formato que imprime tf2_echo en ROS 2 Jazzy."""
    ejemplo = """At time 1763500000.123456789
- Translation: [0.000000, -0.134000, 0.416000]
- Rotation: in Quaternion (xyzw) [0.707107, 0.000000, 0.000000, 0.707107]
- Rotation: in RPY (radian) [1.570796, -0.000000, 0.000000]
"""
    pos, quat = leer_tf2_echo(ejemplo)
    np.testing.assert_allclose(pos, [0.0, -0.134, 0.416])
    np.testing.assert_allclose(cuaternion_a_matriz(quat),
                               fk(angulos(q4=math.pi / 2), MANO)[:3, :3], atol=1e-5)


@pytest.mark.parametrize('medicion', MEDICIONES_ROS,
                         ids=[f'ros_pose_{i}' for i in range(len(MEDICIONES_ROS))])
def test_5b_coincide_con_tf2_echo(medicion):
    """La FK coincide con robot_state_publisher: posición a 1 mm y orientación."""
    pos_ros, quat_ros = leer_tf2_echo(medicion['tf2_echo'])
    if pos_ros is None:
        pytest.skip('Falta pegar la salida de tf2_echo para esta pose.')
    T = fk(medicion['angulos'], MANO)
    error_mm = 1000 * np.linalg.norm(posicion(T) - pos_ros)
    assert error_mm <= TOL_ROS_POS * 1000, (
        f'Error de posición {error_mm:.3f} mm. FK={posicion(T)}  ROS={pos_ros}')
    if quat_ros is not None:
        np.testing.assert_allclose(T[:3, :3], cuaternion_a_matriz(quat_ros),
                                   atol=TOL_ROS_ROT)
