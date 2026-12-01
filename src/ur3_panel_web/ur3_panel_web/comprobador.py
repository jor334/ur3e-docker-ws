"""Comprobación de choques ANTES de mover, con el modelo MuJoCo del brazo.

El panel mueve el brazo en "espacio de juntas": manda la postura final y el controlador interpola. Con
las velocidades y aceleraciones a cero en los extremos, todas las juntas empiezan y acaban a la vez,
así que el camino es una línea recta entre la postura actual y la final (en ángulos de junta).

Aquí se recorre esa línea a pasos pequeños y, en cada paso, MuJoCo calcula si alguna pieza del brazo
toca a otra o se acerca al suelo (la superficie donde está atornillada la base) más de un margen.
Solo usa la geometría del modelo, no su física. Por eso sirve igual para la simulación y para el
robot real: el modelo sale de la descripción oficial de UR.
"""
import math

import mujoco
import numpy as np


class Comprobador:

    def __init__(self, ruta_modelo, juntas, margen_suelo):
        self.m = mujoco.MjModel.from_xml_path(ruta_modelo)
        self.d = mujoco.MjData(self.m)
        ids = [self.m.joint(n).id for n in juntas]
        self.adr = [self.m.jnt_qposadr[i] for i in ids]
        # límites de cada junta (rad). La muñeca 3 no tiene límite en el modelo: se usan ±360° como en el UR
        self.limites = [tuple(self.m.jnt_range[i]) if self.m.jnt_limited[i] else (-2 * math.pi, 2 * math.pi)
                        for i in ids]
        # el suelo "crece" margen_suelo: lo que se acerque más que eso cuenta como choque
        self.m.geom_margin[self.m.geom('floor').id] = margen_suelo
        # la base está apoyada en el suelo: ese contacto no cuenta
        self.base = {0, self.m.body('base_link').id, self.m.body('base_link_inertia').id}

    def comprobar(self, inicio, fin):
        """Devuelve '' si el movimiento inicio -> fin (rad) es seguro, o el motivo si no lo es."""
        for n, (q, (bajo, alto)) in enumerate(zip(fin, self.limites)):
            if not bajo - 1e-6 <= q <= alto + 1e-6:
                return (f'la junta {n + 1} pide {math.degrees(q):.1f}°, fuera de su límite '
                        f'[{math.degrees(bajo):.0f}°, {math.degrees(alto):.0f}°]')
        inicio, fin = np.asarray(inicio), np.asarray(fin)
        pasos = max(2, int(np.abs(fin - inicio).max() / math.radians(1)) + 1)  # un paso por grado
        for s in np.linspace(0.0, 1.0, pasos):
            self.d.qpos[self.adr] = inicio + s * (fin - inicio)
            mujoco.mj_fwdPosition(self.m, self.d)  # posiciones de todas las piezas + contactos
            for k in range(self.d.ncon):
                c = self.d.contact[k]
                cuerpos = {self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]}
                if 0 in cuerpos and cuerpos <= self.base:
                    continue
                a, b = (self.nombre(i) for i in sorted(cuerpos))
                return f'choque entre {a} y {b} al {100 * s:.0f}% del movimiento'
        return ''

    def nombre(self, cuerpo):
        return 'el suelo/mesa' if cuerpo == 0 else self.m.body(cuerpo).name
