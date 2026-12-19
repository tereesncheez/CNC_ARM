"""Coordenadas de la PLANTILLA del profesor (PlantillaCuadricula.pdf).

La plantilla es una cuadrícula con rayos cada 5 grados que salen del centro
del borde de arriba.  El EJE DE GIRO de la base del brazo va justo en ese
punto (donde se juntan los rayos), con el brazo mirando hacia el papel.

Coordenadas de la plantilla (en cm), mirando la hoja con la base arriba:
  * x: hacia la DERECHA de la hoja (+) o la izquierda (-)
  * y: hacia ABAJO, alejándose de la base (siempre >= 0 sobre el papel)
  * ángulo de rayo: 0 = borde de arriba a la derecha, 90 = recto hacia abajo
    (el rayo central), 180 = borde de arriba a la izquierda
  * radio: distancia desde el punto donde se juntan los rayos

Relación con el robot (kinematics.py: X hacia delante, Y a la izquierda del
robot, Z arriba, mm):  el robot mira hacia abajo de la hoja, así que su
izquierda es la derecha de la hoja ->  X_robot = 10*y,  Y_robot = 10*x.
Si al probar sale en espejo (la punta va al lado contrario), pon
"plantilla": {"espejo": true} en arm_config.json.

Las coordenadas en cm son FÍSICAS: no dependen de a qué tamaño se imprima la
plantilla.  cuadro_mm solo sirve para dibujar la cuadrícula en pantalla igual
que la del papel (el PDF es A2: cuadros de 2 cm a tamaño real, 1 cm si se
imprime en A4 "ajustar a página").  Mide un cuadro con una regla.
"""
from __future__ import annotations

import math
from typing import Tuple

from .config import Config


def _sx(cfg: Config) -> float:
    return -1.0 if cfg.plantilla.espejo else 1.0


def a_robot(cfg: Config, x_cm: float, y_cm: float) -> Tuple[float, float]:
    """(x, y) de la plantilla en cm -> (X, Y) del robot en mm."""
    return 10.0 * y_cm, 10.0 * x_cm * _sx(cfg)


def desde_robot(cfg: Config, X_mm: float, Y_mm: float) -> Tuple[float, float]:
    """(X, Y) del robot en mm -> (x, y) de la plantilla en cm."""
    return Y_mm / 10.0 * _sx(cfg), X_mm / 10.0


def polar_a_xy(angulo_deg: float, radio_cm: float) -> Tuple[float, float]:
    """Rayo (grados, 90 = central) + radio en cm -> (x, y) de la plantilla en cm."""
    a = math.radians(angulo_deg)
    return radio_cm * math.cos(a), radio_cm * math.sin(a)


def xy_a_polar(x_cm: float, y_cm: float) -> Tuple[float, float]:
    """(x, y) de la plantilla -> (ángulo de rayo en grados, radio en cm)."""
    return math.degrees(math.atan2(y_cm, x_cm)), math.hypot(x_cm, y_cm)


def hoja_cm(cfg: Config) -> Tuple[float, float, float]:
    """Bordes de la hoja en cm de plantilla: (x_izquierda, x_derecha, y_fondo).
    Medido en el PDF: el centro de los rayos está sobre una línea de la
    cuadrícula, con 15 cuadros a la izquierda, 14.7 a la derecha y 21 de fondo."""
    c = cfg.plantilla.cuadro_mm / 10.0
    return -15.0 * c, 14.7 * c, 21.0 * c
