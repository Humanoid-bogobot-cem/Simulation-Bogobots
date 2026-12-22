#!/usr/bin/env python3
"""
Cinemática inversa (IK) intercambiable para las piernas de Bogobot_V1.

Estructura (Patrón Strategy):
  - SolverPierna       : contrato base (todos los solvers devuelven los 6 ángulos).
  - IkPiernaGeometrica : solución analítica exacta para el URDF (L1=0.17, L2=0.16).
  - IkPiernaEquipo     : plantilla vacía para conectar las ecuaciones del equipo.
  - crear_solver_pierna(): fábrica para alternar métodos desde un parámetro ROS 2.

Sin dependencias de ROS (solo biblioteca estándar).
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math


L1_MUSLO = 0.17      # [m] q11/q12 -> q13/q14 en humanoid_main.urdf
L2_ESPINILLA = 0.16  # [m] q13/q14 -> q15/q16 en humanoid_main.urdf


@dataclass(frozen=True)
class AngulosPierna:
    """Los 6 ángulos [rad] de una pierna, listos para asignar a q7..q18."""

    cadera_yaw: float
    cadera_roll: float
    cadera_pitch: float
    rodilla_pitch: float
    tobillo_pitch: float
    tobillo_roll: float


class SolverPierna(ABC):
    """Interfaz común para cualquier método de IK de pierna."""

    @abstractmethod
    def resolver(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float = 0.0,
    ) -> AngulosPierna:
        """
        Calcula los 6 ángulos para llevar el tobillo a (x, y, z) [m]
        respecto al origen de la cadera (q9/q11 o q10/q12), con z < 0.
        """


class IkPiernaGeometrica(SolverPierna):
    """
    IK geométrica cerrada manteniendo la planta del pie paralela al suelo.

    Convención del URDF (frente = +X, arriba = +Z, eje pitch = +Y):
      - cadera_pitch < 0  -> muslo hacia adelante (+X)
      - rodilla_pitch > 0 -> rodilla flexionada hacia atrás (-X)
    """

    def __init__(self, l1: float = L1_MUSLO, l2: float = L2_ESPINILLA):
        self.l1 = l1
        self.l2 = l2

    def resolver(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float = 0.0,
    ) -> AngulosPierna:
        # 1. Plano frontal (Roll): apunta la pierna hacia y
        z_abs = max(1e-6, -z)
        q_cadera_roll = math.atan2(y, z_abs)
        d_z = math.hypot(y, z_abs)  # distancia efectiva en el plano sagital de la pierna

        # 2. Distancia cadera -> tobillo acotada al espacio alcanzable
        r = math.hypot(x, d_z)
        r_min = abs(self.l1 - self.l2) + 1e-4
        r_max = (self.l1 + self.l2) - 1e-4
        r = max(r_min, min(r_max, r))

        # 3. Ley de cosenos para la rodilla (solución positiva = flexión hacia atrás)
        cos_rodilla = (r * r - self.l1 * self.l1 - self.l2 * self.l2) / (
            2.0 * self.l1 * self.l2
        )
        cos_rodilla = max(-1.0, min(1.0, cos_rodilla))
        q_rodilla = math.acos(cos_rodilla)

        # 4. Ángulo de cadera pitch
        alfa = math.atan2(
            self.l2 * math.sin(q_rodilla),
            self.l1 + self.l2 * math.cos(q_rodilla),
        )
        q_cadera_pitch = math.atan2(-x, d_z) - alfa

        # 5. Tobillo compensa exactamente para dejar el pie plano
        q_tobillo_pitch = -(q_cadera_pitch + q_rodilla)
        q_tobillo_roll = -q_cadera_roll

        return AngulosPierna(
            cadera_yaw=yaw,
            cadera_roll=q_cadera_roll,
            cadera_pitch=q_cadera_pitch,
            rodilla_pitch=q_rodilla,
            tobillo_pitch=q_tobillo_pitch,
            tobillo_roll=q_tobillo_roll,
        )


class IkPiernaEquipo(SolverPierna):
    """Espacio listo para pegar las fórmulas definitivas de tu equipo."""

    def resolver(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float = 0.0,
    ) -> AngulosPierna:
        raise NotImplementedError(
            'Pendiente: sustituir con las ecuaciones analíticas del equipo.'
        )


def crear_solver_pierna(metodo: str = 'geometrico', **kwargs) -> SolverPierna:
    """Permite cambiar el cálculo de IK con un parámetro de ROS 2."""
    registro = {
        'geometrico': IkPiernaGeometrica,
        'equipo': IkPiernaEquipo,
    }
    if metodo not in registro:
        raise ValueError(f"Método IK desconocido: '{metodo}'. Opciones: {list(registro)}")
    return registro[metodo](**kwargs)