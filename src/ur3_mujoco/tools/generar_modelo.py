#!/usr/bin/env python3
"""Genera el modelo MuJoCo (MJCF) del UR3 / UR3e a partir de la descripción OFICIAL de Universal Robots.

Fuente: el paquete ur_description (Universal_Robots_ROS2_Description), el mismo que usa el driver de ROS 2.
Así la simulación y el robot real comparten cinemática, masas, inercias, límites y mallas.

Qué sale de UR (oficial)                    | Qué es emulado o estimado (UR no lo publica)
--------------------------------------------+------------------------------------------------------------
cinemática (parámetros DH calibrados)       | servo de posición (kp) que imita el control interno del UR
masas, centros de masa, tensores de inercia | compensación de gravedad (el controlador del UR también la hace)
límites de posición y par de cada junta     | armature = inercia del rotor reflejada por la reductora
mallas visuales (colores) y de colisión     | sensor fuerza/par en la muñeca (solo ur3e, como el real)

Uso (desde la raíz del workspace, con ROS cargado):
    python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3
    python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3e
    # con la calibración del brazo (sale de ur_calibration, ver README):
    python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3e --kinematics src/ur3_mujoco/config/ur3e_calibracion.yaml

Requiere: xacro y ur_description (ROS), y en Python: mujoco, numpy, trimesh, pycollada (docker/requirements.txt).
"""
import argparse
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import collada
import mujoco
import numpy as np
import trimesh
from ament_index_python.packages import get_package_share_directory

PKG_DIR = Path(__file__).resolve().parents[1]
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Colores oficiales de UR (los de las mallas e-Series). Las mallas CB3 traen los mismos materiales con
# otro nombre (en alemán) y oscurecidos por la exportación de Blender, así que se mapean a esta paleta.
PALETA = {
    'link_grey':  dict(rgba=(0.820, 0.820, 0.820, 1), specular=0.5, shininess=0.5),
    'joint_grey': dict(rgba=(0.278, 0.278, 0.278, 1), specular=0.1, shininess=0.1),
    'ur_blue':    dict(rgba=(0.490, 0.678, 0.800, 1), specular=0.1, shininess=0.1),
    'black':      dict(rgba=(0.033, 0.033, 0.033, 1), specular=0.1, shininess=0.1),
}
MATERIAL_DAE = {
    'linkgrey': 'link_grey', 'jointgrey': 'joint_grey', 'urblue': 'ur_blue', 'black': 'black',  # e-Series
    'rohr': 'link_grey', 'verbindung': 'joint_grey', 'blau': 'ur_blue', 'grey': 'black',        # CB3
    'material': 'link_grey', 'material_002': 'black',                                           # base CB3
}

# ESTIMADO. Inercia del rotor reflejada en la junta (kg·m²) y rigidez del servo por Nm de par máximo.
# Escalados con el par máximo oficial de cada junta. Ajustables con identificación del brazo real.
ARMATURE_POR_NM = 0.1 / 56.0
KP_POR_NM = 40.0

# Tabla DH oficial publicada por UR (solo para verificar; el modelo usa el URDF).
DH_OFICIAL = {
    'ur3':  dict(d=[0.1519, 0, 0, 0.11235, 0.08535, 0.0819], a=[0, -0.24365, -0.21325, 0, 0, 0]),
    'ur3e': dict(d=[0.15185, 0, 0, 0.13105, 0.08535, 0.0921], a=[0, -0.24355, -0.2132, 0, 0, 0]),
}
DH_ALPHA = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]


# ---------------------------------------------------------------- utilidades de transformaciones
def rpy_a_matriz(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def origen(el):
    """<origin xyz rpy> de URDF -> matriz homogénea 4x4."""
    t = np.eye(4)
    o = el.find('origin') if el is not None else None
    if o is not None:
        t[:3, :3] = rpy_a_matriz(*map(float, o.get('rpy', '0 0 0').split()))
        t[:3, 3] = list(map(float, o.get('xyz', '0 0 0').split()))
    return t


def quat(r):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(r).flatten())
    return q


def fmt(v):
    v = np.where(np.abs(v) < 1e-12, 0.0, v)
    return ' '.join(f'{x:.10g}' for x in np.atleast_1d(v))


def pose(el, t):
    if np.linalg.norm(t[:3, 3]) > 1e-12:
        el.set('pos', fmt(t[:3, 3]))
    if not np.allclose(t[:3, :3], np.eye(3), atol=1e-12):
        el.set('quat', fmt(quat(t[:3, :3])))


# ---------------------------------------------------------------- lectura del URDF
def generar_urdf(ur_type, kinematics):
    xacro_file = Path(get_package_share_directory('ur_description')) / 'urdf' / 'ur.urdf.xacro'
    cmd = ['xacro', str(xacro_file), f'ur_type:={ur_type}', 'name:=ur']
    if kinematics:
        cmd.append(f'kinematics_params:={Path(kinematics).expanduser().resolve()}')
    return subprocess.run(cmd, check=True, capture_output=True, text=True).stdout


def ruta_paquete(uri):
    m = re.match(r'package://([^/]+)/(.*)', uri)
    return Path(get_package_share_directory(m.group(1))) / m.group(2) if m else Path(uri.removeprefix('file://'))


# ---------------------------------------------------------------- mallas
def convertir_visual(dae, t, nombre, assets):
    """DAE con varios materiales -> un OBJ por material, ya en el marco del link. Devuelve [(malla, material)]."""
    doc = collada.Collada(str(dae))
    assert doc.assetInfo.unitmeter in (None, 1.0) and doc.assetInfo.upaxis in (None, 'Z_UP'), dae
    grupos = {}
    for geometria in doc.scene.objects('geometry'):  # ya con las transformaciones de la escena aplicadas
        for prim in geometria.primitives():
            if isinstance(prim, collada.lineset.BoundLineSet):  # aristas sueltas: no son superficie
                continue
            if not isinstance(prim, collada.triangleset.BoundTriangleSet):
                prim = prim.triangleset()
            dae_mat = (prim.material.name or prim.material.id) if prim.material is not None else ''
            clave = re.sub(r'-material$', '', dae_mat.lower())
            mat = MATERIAL_DAE.get(clave) or MATERIAL_DAE.get(re.sub(r'_\d+$', '', clave))
            if mat is None:
                print(f'  aviso: material "{dae_mat}" de {dae.name} sin mapear, se usa link_grey')
                mat = 'link_grey'
            grupos.setdefault(mat, []).append(prim.vertex[prim.vertex_index].reshape(-1, 3))
    salida = []
    for mat, tris in sorted(grupos.items()):
        v = np.vstack(tris)
        m = trimesh.Trimesh(v, np.arange(len(v)).reshape(-1, 3))  # process=True une vértices repetidos
        m.apply_transform(t)
        fichero = f'{nombre}_{mat}.obj'
        # sin normales: MuJoCo las calcula y respeta las aristas vivas de la pieza CAD
        (assets / fichero).write_text(trimesh.exchange.obj.export_obj(
            m, include_normals=False, include_color=False, include_texture=False))
        salida.append((fichero, mat))
    return salida


def convertir_colision(stl, t, nombre, assets):
    m = trimesh.load(stl, force='mesh')
    m.apply_transform(t)
    fichero = f'{nombre}_collision.stl'
    m.export(assets / fichero)
    return fichero


# ---------------------------------------------------------------- construcción del MJCF
def construir(ur_type, urdf_xml, salida):
    urdf = ET.fromstring(urdf_xml)
    links = {l.get('name'): l for l in urdf.findall('link')}
    hijos = {}
    for j in urdf.findall('joint'):
        hijos.setdefault(j.find('parent').get('link'), []).append(j)

    assets_dir = salida / 'assets'
    if assets_dir.exists():
        shutil.rmtree(assets_dir)
    assets_dir.mkdir(parents=True)

    raiz = ET.Element('mujoco', model=ur_type)
    ET.SubElement(raiz, 'compiler', angle='radian', meshdir='assets', autolimits='true', inertiafromgeom='false')
    # 500 Hz: la frecuencia del lazo de control del UR e-Series (el CB3 usa 125 Hz hacia fuera).
    ET.SubElement(raiz, 'option', timestep='0.002', integrator='implicitfast')
    default = ET.SubElement(ET.SubElement(raiz, 'default'), 'default', {'class': ur_type})
    ET.SubElement(default, 'joint', axis='0 0 1')
    ET.SubElement(default, 'site', size='0.005', rgba='1 0.4 0 1', group='4')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'visual'}), 'geom',
                  type='mesh', contype='0', conaffinity='0', group='2')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'collision'}), 'geom', type='mesh', group='3')

    asset = ET.SubElement(raiz, 'asset')
    for nombre, p in PALETA.items():
        ET.SubElement(asset, 'material', name=nombre, rgba=fmt(p['rgba']),
                      specular=str(p['specular']), shininess=str(p['shininess']))

    mundo = ET.SubElement(raiz, 'worldbody')
    contacto = ET.SubElement(raiz, 'contact')
    actuadores = ET.SubElement(raiz, 'actuator')
    sensores = ET.SubElement(raiz, 'sensor')
    info_juntas = {}

    def link_real(l):
        return l.find('inertial') is not None or l.find('visual') is not None

    def agregar_link(nombre, cuerpo, t):
        """Coloca el link `nombre` (con pose t respecto a `cuerpo`) y recorre sus hijos."""
        l = links[nombre]
        if not link_real(l):  # marcos sin masa (base, flange, tool0, ft_frame) -> sites
            if nombre == 'ft_frame' and ur_type.endswith('e'):
                # El sensor F/T del e-Series está en la brida y mide solo lo que cuelga de ella. Un cuerpo
                # sin masa ahí hace que el sensor de MuJoCo mida lo mismo: herramientas, carga y contactos
                # se montan como hijos de este cuerpo.
                sensor = ET.SubElement(cuerpo, 'body', name='ft_sensor')
                pose(sensor, t)
                ET.SubElement(sensor, 'site', name=nombre)
            elif cuerpo.tag == 'body':
                pose(ET.SubElement(cuerpo, 'site', name=nombre), t)
            for j in hijos.get(nombre, []):
                agregar_joint(j, cuerpo, t @ origen(j))
            return
        body = ET.SubElement(cuerpo, 'body', name=nombre)
        pose(body, t)
        # gravcomp: el controlador del UR compensa la gravedad internamente (cuenta en el límite de par).
        body.set('gravcomp', '1')
        ine = l.find('inertial')
        m, ti = float(ine.find('mass').get('value')), origen(ine)
        i = {k: float(v) for k, v in ine.find('inertia').attrib.items()}
        tensor = np.array([[i['ixx'], i['ixy'], i['ixz']],
                           [i['ixy'], i['iyy'], i['iyz']],
                           [i['ixz'], i['iyz'], i['izz']]])
        tensor = ti[:3, :3] @ tensor @ ti[:3, :3].T  # del marco <inertial> del URDF al marco del link
        ET.SubElement(body, 'inertial', pos=fmt(ti[:3, 3]), mass=fmt(m), fullinertia=fmt(
            [tensor[0, 0], tensor[1, 1], tensor[2, 2], tensor[0, 1], tensor[0, 2], tensor[1, 2]]))
        return body

    def agregar_joint(j, cuerpo, t):
        hijo = j.find('child').get('link')
        body = agregar_link(hijo, cuerpo, t)
        if body is None:
            return
        l = links[hijo]
        if j.get('type') in ('revolute', 'continuous'):
            nombre = j.get('name')
            lim = j.find('limit')
            esfuerzo = float(lim.get('effort'))
            joint = ET.Element('joint', name=nombre, axis=j.find('axis').get('xyz'))
            body.insert(1, joint)  # justo después de <inertial>
            # las dos piezas de una junta se rozan en el modelo de colisión; en el real giran una contra otra
            ET.SubElement(contacto, 'exclude', body1=cuerpo.get('name'), body2=hijo)
            rango = None
            if j.get('type') == 'revolute':
                rango = (float(lim.get('lower')), float(lim.get('upper')))
                joint.set('range', fmt(rango))
            joint.set('armature', f'{ARMATURE_POR_NM * esfuerzo:.4g}')
            joint.set('actuatorfrcrange', fmt([-esfuerzo, esfuerzo]))
            joint.set('actuatorgravcomp', 'true')
            info_juntas[nombre] = dict(esfuerzo=esfuerzo, rango=rango, vel=float(lim.get('velocity')))
            act = ET.SubElement(actuadores, 'position', name=nombre, joint=nombre,
                                kp=f'{KP_POR_NM * esfuerzo:.4g}', dampratio='1')
            act.set('ctrlrange', fmt(rango if rango else (-2 * np.pi, 2 * np.pi)))
            for tipo in ('jointpos', 'jointvel', 'jointactuatorfrc'):
                ET.SubElement(sensores, tipo, name=f'{nombre}_{tipo.removeprefix("joint")}', joint=nombre)
        for v in l.findall('visual'):
            uri = v.find('geometry/mesh').get('filename')
            base = Path(uri).stem
            for fichero, mat in convertir_visual(ruta_paquete(uri), origen(v), base, assets_dir):
                ET.SubElement(asset, 'mesh', name=Path(fichero).stem, file=fichero)
                ET.SubElement(body, 'geom', {'class': 'visual', 'mesh': Path(fichero).stem, 'material': mat})
        for c in l.findall('collision'):
            uri = c.find('geometry/mesh').get('filename')
            fichero = convertir_colision(ruta_paquete(uri), origen(c), Path(uri).stem, assets_dir)
            ET.SubElement(asset, 'mesh', name=Path(fichero).stem, file=fichero)
            ET.SubElement(body, 'geom', {'class': 'collision', 'mesh': Path(fichero).stem,
                                         'name': f'{hijo}_collision'})
        for jj in hijos.get(hijo, []):
            agregar_joint(jj, body, origen(jj))

    # base_link es la raíz (fijada al mundo, como el robot atornillado a su mesa)
    base = ET.SubElement(mundo, 'body', name='base_link', childclass=ur_type)
    for j in hijos['base_link']:
        agregar_joint(j, base, origen(j))

    ET.SubElement(sensores, 'framepos', name='tool0_pos', objtype='site', objname='tool0')
    ET.SubElement(sensores, 'framequat', name='tool0_quat', objtype='site', objname='tool0')
    if ur_type.endswith('e'):  # el e-Series trae sensor de fuerza/par integrado en la brida
        ET.SubElement(sensores, 'force', name='ft_force', site='ft_frame')
        ET.SubElement(sensores, 'torque', name='ft_torque', site='ft_frame')

    # "home" = brazo vertical (config/initial_positions.yaml de ur_description)
    # "zero" = todas las juntas a 0: brazo estirado en horizontal, como el 0 del teach pendant
    posturas = {
        'home': [0, -1.57, 0, -1.57, 0, 0],
        'zero': [0] * 6,
    }
    kf = ET.SubElement(raiz, 'keyframe')
    for nombre, q in posturas.items():
        ET.SubElement(kf, 'key', name=nombre, qpos=fmt(q), ctrl=fmt(q))

    ET.indent(raiz, '  ')
    cabecera = (f'<!-- {ur_type.upper()} generado por tools/generar_modelo.py desde ur_description '
                f'(Universal Robots). NO editar a mano: modificar el generador y regenerar. -->\n')
    (salida / f'{ur_type}.xml').write_text(cabecera + ET.tostring(raiz, encoding='unicode') + '\n')
    (salida / 'scene.xml').write_text(ESCENA.format(ur_type=ur_type))
    return info_juntas


ESCENA = """<mujoco model="{ur_type} scene">
  <include file="{ur_type}.xml"/>

  <statistic center="0 0 0.3" extent="0.9"/>

  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="135" elevation="-20"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <light pos="0 0 1.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
"""


# ---------------------------------------------------------------- verificación
def fk_urdf(urdf_xml, q):
    """Cinemática directa world -> tool0 recorriendo el URDF (referencia independiente de MuJoCo)."""
    urdf = ET.fromstring(urdf_xml)
    por_hijo = {j.find('child').get('link'): j for j in urdf.findall('joint')}
    cadena, link = [], 'tool0'
    while link in por_hijo:
        cadena.append(por_hijo[link])
        link = por_hijo[link].find('parent').get('link')
    t = np.eye(4)
    for j in reversed(cadena):
        t = t @ origen(j)
        if j.get('name') in JOINTS:
            rot = np.eye(4)
            eje = np.array(list(map(float, j.find('axis').get('xyz').split())))
            ang = q[JOINTS.index(j.get('name'))]
            k = np.array([[0, -eje[2], eje[1]], [eje[2], 0, -eje[0]],
                          [-eje[1], eje[0], 0]])
            rot[:3, :3] = np.eye(3) + np.sin(ang) * k + (1 - np.cos(ang)) * k @ k
            t = t @ rot
    return t


def fk_dh(ur_type, q):
    """Cinemática directa 'base' -> 'tool0' con la tabla DH oficial de UR."""
    dh, t = DH_OFICIAL[ur_type], np.eye(4)
    for i in range(6):
        ct, st, ca, sa = np.cos(q[i]), np.sin(q[i]), np.cos(DH_ALPHA[i]), np.sin(DH_ALPHA[i])
        t = t @ np.array([[ct, -st * ca, st * sa, dh['a'][i] * ct],
                          [st, ct * ca, -ct * sa, dh['a'][i] * st],
                          [0, sa, ca, dh['d'][i]], [0, 0, 0, 1]])
    return t


def site_pose(m, d, nombre):
    t = np.eye(4)
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, nombre)
    t[:3, :3], t[:3, 3] = d.site_xmat[sid].reshape(3, 3), d.site_xpos[sid]
    return t


def verificar(ur_type, urdf_xml, salida, calibrado):
    m = mujoco.MjModel.from_xml_path(str(salida / 'scene.xml'))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    err_urdf = err_dh = 0.0
    for _ in range(200):
        q = rng.uniform(-np.pi, np.pi, 6)
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        tool0 = site_pose(m, d, 'tool0')
        e = fk_urdf(urdf_xml, q)
        err_urdf = max(err_urdf, np.abs(tool0 - e).max())
        rel = np.linalg.inv(site_pose(m, d, 'base')) @ tool0
        err_dh = max(err_dh, np.abs(rel - fk_dh(ur_type, q)).max())
    print(f'  cinemática  MuJoCo vs URDF : error máx {err_urdf:.1e}')
    if not calibrado:
        print(f'  cinemática  MuJoCo vs DH oficial de UR: error máx {err_dh:.1e}')
    assert err_urdf < 1e-6, 'la cinemática no coincide con el URDF'
    assert calibrado or err_dh < 1e-6, 'la cinemática no coincide con la tabla DH oficial'

    masa = sum(m.body_mass[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)]
               for b in ['base_link_inertia', 'shoulder_link', 'upper_arm_link', 'forearm_link',
                         'wrist_1_link', 'wrist_2_link', 'wrist_3_link'])
    print(f'  masa total  {masa:.3f} kg')

    # mantener "home" 3 s: no debe derivar ni tener contactos internos
    mujoco.mj_resetDataKeyframe(m, d, m.key('home').id)
    q0 = d.qpos.copy()
    while d.time < 3.0:
        mujoco.mj_step(m, d)
    print(f'  estabilidad home 3 s: deriva máx {np.abs(d.qpos - q0).max():.1e} rad, contactos {d.ncon}')
    assert np.abs(d.qpos - q0).max() < 1e-3 and d.ncon == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ur-type', choices=['ur3', 'ur3e'], required=True)
    ap.add_argument('--kinematics', help='YAML de calibración de tu brazo (ur_calibration)')
    args = ap.parse_args()

    salida = PKG_DIR / 'models' / args.ur_type
    salida.mkdir(parents=True, exist_ok=True)
    print(f'Generando {args.ur_type} en {salida}')
    urdf_xml = generar_urdf(args.ur_type, args.kinematics)
    info = construir(args.ur_type, urdf_xml, salida)
    for nombre, i in info.items():
        rango = f'[{np.degrees(i["rango"][0]):.0f}, {np.degrees(i["rango"][1]):.0f}]°' if i['rango'] else 'continua'
        print(f'  {nombre:20s} par máx {i["esfuerzo"]:5.1f} Nm  vel máx {np.degrees(i["vel"]):5.0f}°/s  {rango}')
    verificar(args.ur_type, urdf_xml, salida, calibrado=bool(args.kinematics))
    print('OK')


if __name__ == '__main__':
    main()
