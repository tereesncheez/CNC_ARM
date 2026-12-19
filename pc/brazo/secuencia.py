"""Grabar y reproducir movimientos (22/11/2026).

Una SECUENCIA es una lista de PUNTOS. Cada punto es la postura del brazo:
    base (grados del servo), hombro (grados), codo (grados), pinza (grados del servo)

Se graba desde la pestana "C: Grabar" de la GUI (boton "Guardar punto" o la
tecla P), moviendo el brazo antes con los joysticks del Arduino o con los de
la pantalla. Al reproducir, la GUI pone la placa en AUTO y le manda los
puntos uno a uno con la orden T (la misma que usa la IK), esperando a que
llegue a cada uno. NO hace falta cambiar el firmware.

Los ficheros se guardan en pc/secuencias/<nombre>.json y se pueden abrir con
el Bloc de notas.
"""
from __future__ import annotations

import json
import os
import re
from dataclasses import asdict, dataclass
from typing import List, Tuple

CARPETA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "secuencias")

# tiempos de la reproduccion (segundos)
TIEMPO_MAX_PUNTO = 10.0   # si no llega en este tiempo, sigue al siguiente punto (y lo avisa)
TIEMPO_PINZA = 0.8        # espera despues de abrir/cerrar la pinza


@dataclass
class Punto:
    base: float
    hombro: float
    codo: float
    pinza: float

    def texto(self) -> str:
        return f"base {self.base:.0f}  shoulder {self.hombro:.1f}  elbow {self.codo:.1f}  grip {self.pinza:.0f}"


def nombre_valido(nombre: str) -> str:
    """Deja solo letras, numeros, - y _ (para que sea un nombre de fichero seguro)."""
    n = re.sub(r"[^A-Za-z0-9_-]", "", nombre.strip())
    return n or "movimiento"


def ruta(nombre: str, carpeta: str = CARPETA) -> str:
    return os.path.join(carpeta, nombre_valido(nombre) + ".json")


def guardar(nombre: str, puntos: List[Punto], pausa: float, carpeta: str = CARPETA) -> str:
    os.makedirs(carpeta, exist_ok=True)
    p = ruta(nombre, carpeta)
    with open(p, "w", encoding="utf-8") as f:
        json.dump({"pausa_s": pausa, "puntos": [asdict(x) for x in puntos]}, f, indent=2)
    return p


def cargar(nombre: str, carpeta: str = CARPETA) -> Tuple[List[Punto], float]:
    with open(ruta(nombre, carpeta), encoding="utf-8") as f:
        d = json.load(f)
    puntos = [Punto(float(x["base"]), float(x["hombro"]), float(x["codo"]), float(x["pinza"]))
              for x in d.get("puntos", [])]
    return puntos, float(d.get("pausa_s", 0.5))


def listar(carpeta: str = CARPETA) -> List[str]:
    if not os.path.isdir(carpeta):
        return []
    return sorted(f[:-5] for f in os.listdir(carpeta) if f.endswith(".json"))
