#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Cinemática directa (FK) de los brazos del Bogobot_V1.

Archivo: fk_brazo.py

Idea central
------------
La FK se construye EXACTAMENTE con las transformadas del URDF, no con
parámetros Denavit-Hartenberg. Para cada joint de la cadena:

    T_padre→hijo(q) = T_origin(xyz, rpy) · T_rot(axis, q)

    - T_origin : transformada FIJA que el URDF escribe en <origin xyz rpy>.
                 Lleva del frame del eslabón padre al frame del joint.
    - T_rot    : rotación pura de ángulo q alrededor de <axis>,
                 calculada con la fórmula de Rodrigues (eje-ángulo).

Y la pose de la mano respecto a la base es el producto en cadena:

    T_chest→mano = T_q1(q1) · T_q3(q3) · T_q4(q4)      (brazo link_left_*)
    T_chest→mano = T_q2(q2) · T_q5(q5) · T_q6(q6)      (brazo link_right_*)

Es la misma composición que hace robot_state_publisher (internamente usa
KDL), por eso el resultado debe coincidir con `ros2 run tf2_ros tf2_echo`.

Dependencias: numpy + biblioteca estándar (xml.etree solo para la función
opcional que lee un URDF). NO importa rclpy: se puede probar aislado.

Unidades: ángulos en radianes, distancias en metros.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Mapping, Tuple
import xml.etree.ElementTree as ET

import numpy as np

Vec3 = Tuple[float, float, float]

# ---------------------------------------------------------------------------
# 1. Descripción de los joints (copiada del URDF humanoid_main.urdf)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Joint:
    """Un <joint> del URDF, con solo lo que la FK necesita."""

    nombre: str
    padre: str          # <parent link='...'>
    hijo: str           # <child link='...'>
    xyz: Vec3           # <origin xyz='...'>  [m]
    rpy: Vec3           # <origin rpy='...'>  [rad]  (roll, pitch, yaw)
    eje: Vec3           # <axis xyz='...'>    (vector unitario)
    inferior: float     # <limit lower='...'> [rad]
    superior: float     # <limit upper='...'> [rad]
    tipo: str = 'revolute'


DOS_PI = 2.0 * math.pi

# Base de referencia: el link raíz del URDF.
BASE = 'chest'

# Nombres de los eslabones finales, tal cual aparecen en el URDF.
# OJO: en el URDF, 'left' está en y<0 y 'right' en y>0 (ver docs).
MANO_LINK_LEFT = 'link_left_palm'     # cadena q1 → q3 → q4
MANO_LINK_RIGHT = 'link_right_palm'   # cadena q2 → q5 → q6

JOINTS_BRAZOS: Dict[str, Joint] = {
    # --- brazo con links 'left' (y negativa) ---
    'q1': Joint('q1', 'chest', 'link_base_left_shoulder',
                (0.0, -0.11, 0.58), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                -DOS_PI, DOS_PI),
    'q3': Joint('q3', 'link_base_left_shoulder', 'link_left_arm',
                (0.0, -0.024, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
                -DOS_PI, DOS_PI),
    'q4': Joint('q4', 'link_left_arm', 'link_left_palm',
                (0.0, 0.0, -0.164), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
                -DOS_PI, DOS_PI),
    # --- brazo con links 'right' (y positiva) ---
    'q2': Joint('q2', 'chest', 'link_base_right_shoulder',
                (0.0, 0.11, 0.58), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                -DOS_PI, DOS_PI),
    'q5': Joint('q5', 'link_base_right_shoulder', 'link_right_arm',
                (0.0, 0.024, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
                -DOS_PI, DOS_PI),
    'q6': Joint('q6', 'link_right_arm', 'link_right_palm',
                (0.0, 0.0, -0.164), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
                -DOS_PI, DOS_PI),
}


# ---------------------------------------------------------------------------
# 2. Bloques matemáticos: rotaciones y matrices homogéneas
# ---------------------------------------------------------------------------

def rot_x(a: float) -> np.ndarray:
    """Rotación de ángulo a [rad] alrededor del eje X."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0],
                     [0.0, c, -s],
                     [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    """Rotación de ángulo a [rad] alrededor del eje Y."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    """Rotación de ángulo a [rad] alrededor del eje Z."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0],
                     [s, c, 0.0],
                     [0.0, 0.0, 1.0]])


def rpy_a_matriz(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    Convierte <origin rpy> del URDF en una matriz de rotación.

    Convención URDF: ángulos sobre ejes FIJOS X, Y, Z
    aplicados en ese orden (primero roll, luego pitch, luego yaw).
    Como matriz eso equivale a  R = Rz(yaw) · Ry(pitch) · Rx(roll).
    """
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def antisimetrica(v: np.ndarray) -> np.ndarray:
    """
    Matriz [v]x tal que [v]x · w = v × w (producto cruz).

    Es la pieza que necesita la fórmula de Rodrigues.
    """
    x, y, z = v
    return np.array([[0.0, -z, y],
                     [z, 0.0, -x],
                     [-y, x, 0.0]])


def rodrigues(eje: Vec3, angulo: float) -> np.ndarray:
    """
    Rotación de 'angulo' alrededor de un eje unitario k (Rodrigues).

    Fórmula:

        R = I + sin(θ)·K + (1 − cos(θ))·K²,   con K = [k]x

    Funciona para cualquier eje, no solo X/Y/Z. Así no hay que escribir un
    caso especial por cada <axis> posible del URDF.
    """
    k = np.asarray(eje, dtype=float)
    norma = np.linalg.norm(k)
    if norma < 1e-12:
        raise ValueError('El eje de rotación no puede ser el vector cero.')
    k = k / norma  # el URDF debería traerlo unitario; normalizamos por seguridad
    K = antisimetrica(k)
    return np.eye(3) + math.sin(angulo) * K + (1.0 - math.cos(angulo)) * (K @ K)


def homogenea(R: np.ndarray, p) -> np.ndarray:
    """
    Arma la matriz homogénea 4x4 a partir de R y p.

        | R  p |
        | 0  1 |
    R (3x3) orienta, p (3x1) traslada. Multiplicarlas = componer movimientos.
    """
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(p, dtype=float)
    return T


# ---------------------------------------------------------------------------
# 3. Transformada de un joint y FK de la cadena
# ---------------------------------------------------------------------------

def transformada_origin(j: Joint) -> np.ndarray:
    """Parte FIJA del joint: <origin xyz rpy> (no depende de q)."""
    return homogenea(rpy_a_matriz(*j.rpy), j.xyz)


def transformada_joint(j: Joint, q: float) -> np.ndarray:
    """
    Transformada completa del joint: T_padre→hijo(q) = T_origin · Rot(axis, q).

    El orden importa: primero nos movemos al frame del joint (origin) y
    DESPUÉS giramos alrededor del eje expresado en ese frame. Así lo define
    la especificación URDF y así lo hace robot_state_publisher.
    """
    T = transformada_origin(j)
    if j.tipo in ('revolute', 'continuous'):
        T = T @ homogenea(rodrigues(j.eje, q), (0.0, 0.0, 0.0))
    elif j.tipo == 'prismatic':
        k = np.asarray(j.eje, dtype=float)
        T = T @ homogenea(np.eye(3), q * k / np.linalg.norm(k))
    # 'fixed': solo el origin
    return T


def cadena(efector: str, base: str = BASE,
           joints: Mapping[str, Joint] = JOINTS_BRAZOS) -> List[Joint]:
    """
    Devuelve la lista ordenada de joints desde 'base' hasta 'efector'.

    Recorre el árbol del URDF hacia atrás (hijo → padre).
    """
    por_hijo = {j.hijo: j for j in joints.values()}
    ruta: List[Joint] = []
    link = efector
    while link != base:
        if link not in por_hijo:
            raise ValueError(f"No hay cadena de '{base}' a '{efector}' "
                             f"(se perdió en '{link}').")
        j = por_hijo[link]
        ruta.append(j)
        link = j.padre
    ruta.reverse()
    return ruta


def _angulo(j: Joint, angulos: Mapping[str, float],
            verificar_limites: bool) -> float:
    if j.tipo == 'fixed':
        return 0.0
    if j.nombre not in angulos:
        raise KeyError(f"Falta el ángulo del joint '{j.nombre}' en el diccionario.")
    q = float(angulos[j.nombre])
    if verificar_limites and j.tipo != 'continuous':
        tol = 1e-9
        if not (j.inferior - tol <= q <= j.superior + tol):
            raise ValueError(f'{j.nombre}={q:.4f} rad fuera de límites '
                             f'[{j.inferior:.4f}, {j.superior:.4f}].')
    return q


def fk_frames(angulos: Mapping[str, float],
              efector: str = MANO_LINK_LEFT,
              base: str = BASE,
              joints: Mapping[str, Joint] = JOINTS_BRAZOS,
              verificar_limites: bool = True) -> Dict[str, np.ndarray]:
    """
    Igual que fk(), pero regresa TODOS los frames intermedios.

    Formato:
        {nombre_link: T_base→link (4x4)}
    incluyendo la base (identidad). Útil para pruebas y para depurar.
    """
    frames = {base: np.eye(4)}
    T = np.eye(4)
    for j in cadena(efector, base, joints):
        T = T @ transformada_joint(j, _angulo(j, angulos, verificar_limites))
        frames[j.hijo] = T.copy()
    return frames


def fk(angulos: Mapping[str, float],
       efector: str = MANO_LINK_LEFT,
       base: str = BASE,
       joints: Mapping[str, Joint] = JOINTS_BRAZOS,
       verificar_limites: bool = True) -> np.ndarray:
    """
    Calcula la pose de la mano respecto a la base (FUNCIÓN PRINCIPAL).

    Parámetros
    ----------
    angulos : dict {nombre_joint: ángulo [rad]}. Puede traer joints de más
              (por ejemplo los 18 del robot); solo se usan los de la cadena.
    efector : link final (MANO_LINK_LEFT o MANO_LINK_RIGHT).
    base    : link de referencia (por defecto 'chest').

    Regresa
    -------
    np.ndarray 4x4: pose del frame 'efector' expresada en el frame 'base'.
        T[:3, :3] → orientación de la mano
        T[:3,  3] → posición de la mano [m]
    """
    return fk_frames(angulos, efector, base, joints, verificar_limites)[efector]


def posicion(T: np.ndarray) -> np.ndarray:
    """Extrae la posición (x, y, z) de una matriz homogénea."""
    return T[:3, 3].copy()


# ---------------------------------------------------------------------------
# 4. (Opcional) Leer los joints directamente de un URDF — sin ROS
# ---------------------------------------------------------------------------

def _tupla(texto: str | None, defecto: Vec3) -> Vec3:
    if texto is None:
        return defecto
    v = [float(x) for x in texto.split()]
    return (v[0], v[1], v[2])


def joints_desde_urdf(urdf: str) -> Dict[str, Joint]:
    """
    Lee los <joint> de un URDF (ruta a archivo o texto XML).

    Usa solo la biblioteca estándar. Sirve para verificar que las constantes de arriba
    coinciden con el URDF real, o para usar el URDF que publica ROS
    (parámetro robot_description) en la Etapa 3.
    """
    texto = urdf
    if not urdf.lstrip().startswith('<'):
        with open(urdf, 'r', encoding='utf-8') as f:
            texto = f.read()
    raiz = ET.fromstring(texto)
    resultado: Dict[str, Joint] = {}
    for el in raiz.findall('joint'):
        origen = el.find('origin')
        eje = el.find('axis')
        lim = el.find('limit')
        resultado[el.get('name')] = Joint(
            nombre=el.get('name'),
            padre=el.find('parent').get('link'),
            hijo=el.find('child').get('link'),
            xyz=_tupla(origen.get('xyz') if origen is not None else None, (0.0, 0.0, 0.0)),
            rpy=_tupla(origen.get('rpy') if origen is not None else None, (0.0, 0.0, 0.0)),
            eje=_tupla(eje.get('xyz') if eje is not None else None, (1.0, 0.0, 0.0)),
            inferior=float(lim.get('lower', -math.inf)) if lim is not None else -math.inf,
            superior=float(lim.get('upper', math.inf)) if lim is not None else math.inf,
            tipo=el.get('type'),
        )
    return resultado


# ---------------------------------------------------------------------------
# 5. Demo rápida:  python3 fk_brazo.py
# ---------------------------------------------------------------------------

if __name__ == '__main__':
    np.set_printoptions(precision=4, suppress=True)
    cero = {f'q{i}': 0.0 for i in range(1, 19)}

    for mano in (MANO_LINK_LEFT, MANO_LINK_RIGHT):
        nombres = [j.nombre for j in cadena(mano)]
        print(f"\n=== {BASE} → {mano}   (cadena {' → '.join(nombres)}) ===")
        print('Pose cero, T =\n', fk(cero, mano))

    ejemplo = dict(cero, q1=math.pi / 2)
    print('\nq1 = +90°  →  posición de link_left_palm:',
          posicion(fk(ejemplo, MANO_LINK_LEFT)), '(esperado: [-0.164, -0.134, 0.58])')
