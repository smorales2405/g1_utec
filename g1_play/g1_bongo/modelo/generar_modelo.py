#!/usr/bin/env python3
"""Genera g1_manos_goma.xml (MJCF): el G1 .152 con las manos de goma, de pie en modo Regular y con el cuerpo fijo.

    python3 modelo/generar_modelo.py        (de nuevo si cambian el URDF o la postura medida)

Parte del URDF del repo, g1_29dof_with_fake_hands.urdf (modo 15, muñecas 5010, masas de la balanza), y lo convierte
con el propio MuJoCo. Despues:
  - Pelvis fija al mundo, con la orientacion de la IMU medida en Regular (roll y pitch; yaw 0, mirando a +x) y a la
    altura a la que las suelas tocan z = 0.
  - Piernas rigidas en la postura medida: con la pelvis fija no hacen nada, y asi siempre tocan el suelo.
  - Cintura y brazos (los 17 motores de rt/arm_sdk) con juntas cuyo cero sigue siendo el del URDF, pero con
    ref = postura medida: al cargar el modelo (qpos0, mj_resetData) el robot ya esta en la postura de Regular,
    sin keyframe (que dejaria de valer al añadir juntas en el bongo).
  - Un <motor> por junta con el limite de par del URDF; el simulador calcula el PD de arm_sdk.
  - Juntas: armadura 0.01, amortiguamiento 0.05 y friccion 0.2 (0.1 en las muñecas), como el MJCF de Unitree.
  - Colisiones con las mallas (MuJoCo usa su envolvente convexa) en grupos (contype/conaffinity):
        1 entorno (suelo, bongo)   2 brazo izq   4 cuerpo   8 brazo der
    Cada brazo (del hombro yaw a la mano) choca con el entorno, con el cuerpo y con el otro brazo. El cuerpo no
    choca con el entorno ni consigo mismo. Lo que se añada al entorno: contype="1" conaffinity="11".
  - Geometria visual en el grupo 2 y la de colision en el 3 (oculta; tecla 3 en el visor).
  - Mallas con su ruta relativa a esta carpeta, sin meshdir: el meshdir de MuJoCo valdria tambien para el bongo.
  - Sitios mano_izq / mano_der en el centro de masas de cada mano de goma.
"""
import os, re, sys, tempfile
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
REPO = os.path.dirname(os.path.dirname(BONGO))
PAQUETE = os.path.join(REPO, "ros2_g1_ws", "src", "g1_edu_inspire_rh56e2_description")
URDF = os.path.join(PAQUETE, "urdf", "g1_29dof_with_fake_hands.urdf")
MALLAS = os.path.join(PAQUETE, "meshes", "g1")
SALIDA = os.path.join(AQUI, "g1_manos_goma.xml")
sys.path.insert(0, BONGO)
import g1  # noqa: E402

ENTORNO, BRAZO_IZQ, CUERPO, BRAZO_DER = 1, 2, 4, 8
CHOCA_CON = {BRAZO_IZQ: ENTORNO | CUERPO | BRAZO_DER, BRAZO_DER: ENTORNO | CUERPO | BRAZO_IZQ,
             CUERPO: BRAZO_IZQ | BRAZO_DER}
ESLABONES_BRAZO = ("shoulder_yaw_link", "elbow_link", "wrist_roll_link", "wrist_pitch_link", "wrist_yaw_link",
                   "rubber_hand")
CDM_MANO = "0.05361 {y} 0.00215"   # centro de masas de la mano de goma en su eslabon (g1_fake_hand.urdf.xacro)


def grupo(cuerpo):
    for lado, g in (("left_", BRAZO_IZQ), ("right_", BRAZO_DER)):
        if cuerpo.startswith(lado) and cuerpo[len(lado):] in ESLABONES_BRAZO:
            return g
    return CUERPO


def urdf_a_mjcf():
    """El URDF convertido por MuJoCo (mj_saveLastXML), como arbol XML."""
    texto = re.sub(r'package://g1_edu_inspire_rh56e2_description/meshes/[^/"]+/', "", open(URDF).read())
    texto = texto.replace("</robot>", f'<mujoco><compiler meshdir="{MALLAS}" balanceinertia="true" '
                                      'discardvisual="false" fusestatic="false" strippath="false"/></mujoco></robot>', 1)
    with tempfile.TemporaryDirectory() as tmp:
        ruta = os.path.join(tmp, "g1.urdf")
        open(ruta, "w").write(texto)
        m = mujoco.MjModel.from_xml_path(ruta)
        mujoco.mj_saveLastXML(os.path.join(tmp, "g1.xml"), m)
        return ET.parse(os.path.join(tmp, "g1.xml")).getroot()


def num(texto, defecto):
    return np.array([float(x) for x in texto.split()]) if texto else np.array(defecto, float)


def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def girar(cuerpo, eje, angulo):
    """Hornea en el cuerpo un giro de `angulo` sobre `eje` (la junta esta en el origen del cuerpo)."""
    q, giro, nuevo = num(cuerpo.get("quat"), [1, 0, 0, 0]), np.zeros(4), np.zeros(4)
    mujoco.mju_axisAngle2Quat(giro, eje, angulo)
    mujoco.mju_mulQuat(nuevo, q, giro)
    cuerpo.set("quat", fmt(nuevo / np.linalg.norm(nuevo)))


def cuat_rpy(roll, pitch, yaw):
    q = np.zeros(4)
    mujoco.mju_euler2Quat(q, np.array([roll, pitch, yaw]), "XYZ")   # extrinseco x, y, z = intrinseco z-y-x
    return q


def construir(raiz, pelvis_z):
    postura = dict(zip(g1.MOTORES, g1.POSTURA_REGULAR))
    raiz.set("model", "g1_manos_goma")
    comp = raiz.find("compiler")
    # sin meshdir (en MuJoCo vale para todos los archivos incluidos, tambien el del bongo): cada malla con su ruta
    comp.attrib.pop("meshdir", None)
    for malla in raiz.iter("mesh"):
        malla.set("file", os.path.relpath(os.path.join(MALLAS, os.path.basename(malla.get("file"))), AQUI))
    comp.set("autolimits", "true")

    padres = {h: p for p in raiz.iter() for h in p}
    juntas_17 = [g1.MOTORES[i] for i in g1.ARM_SDK]
    for j in list(raiz.iter("joint")):
        n, cuerpo = j.get("name"), padres[j]
        assert j.get("pos") in (None, "0 0 0"), n
        eje = num(j.get("axis"), [0, 0, 1])
        if n not in juntas_17:              # piernas: rigidas en la postura medida
            girar(cuerpo, eje, postura[n])
            cuerpo.remove(j)
            continue
        girar(cuerpo, eje, postura[n])      # el cuerpo queda en la postura de Regular...
        j.set("ref", f"{postura[n]:.6g}")   # ...y qpos sigue medido desde el cero del URDF
        j.set("armature", "0.01")
        j.set("damping", "0.05")
        j.set("frictionloss", "0.1" if "wrist" in n else "0.2")

    pelvis = raiz.find("worldbody/body[@name='pelvis']")
    pelvis.set("pos", f"0 0 {pelvis_z:.5f}")
    pelvis.set("quat", fmt(cuat_rpy(g1.RPY_REGULAR[0], g1.RPY_REGULAR[1], 0.0)))

    for cuerpo in raiz.iter("body"):
        g = grupo(cuerpo.get("name"))
        for geom in cuerpo.findall("geom"):
            if geom.get("contype") == "0" and geom.get("conaffinity") == "0":   # visual
                geom.set("group", "2")
            else:                                                              # colision
                geom.set("group", "3")
                geom.set("contype", str(g))
                geom.set("conaffinity", str(CHOCA_CON[g]))
                geom.set("rgba", "0.9 0.5 0.1 0.35")
        if cuerpo.get("name") in ("left_rubber_hand", "right_rubber_hand"):
            lado = "izq" if cuerpo.get("name").startswith("left") else "der"
            ET.SubElement(cuerpo, "site", name=f"mano_{lado}", size="0.01", rgba="1 0 0 0.6", group="4",
                          pos=CDM_MANO.format(y="-0.00296" if lado == "izq" else "0.00296"))

    for viejo in raiz.findall("actuator"):
        raiz.remove(viejo)
    act = ET.SubElement(raiz, "actuator")
    for n in juntas_17:
        j = raiz.find(f".//joint[@name='{n}']")
        lim = num(j.get("actuatorfrcrange"), [0, 0])
        ET.SubElement(act, "motor", name=n[:-len("_joint")], joint=n, ctrlrange=fmt(lim))
    return raiz


def escribir(raiz, ruta):
    ET.indent(raiz, space="  ")
    cabecera = ("<!-- GENERADO por generar_modelo.py: no editar a mano. G1 EDU-U6 (modo 15) con las manos de goma,\n"
                "     cuerpo fijo en la postura de Regular medida en el G1 .152 (postura_regular_152.json). -->\n")
    open(ruta, "w").write(cabecera + ET.tostring(raiz, encoding="unicode") + "\n")


def altura_suelas(ruta):
    """Con el modelo de `ruta`: z minima de las esferas de contacto de los pies (las 4 de cada suela del URDF de
    Unitree, que marcan la suela), z minima de la malla visual de los pies e inclinacion de cada pie."""
    m = mujoco.MjModel.from_xml_path(ruta)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    esferas, mallas, inclinacion = [], [], {}
    for lado in ("left", "right"):
        b = m.body(f"{lado}_ankle_roll_link").id
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b:
                continue
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE:
                esferas.append(d.geom_xpos[g][2] - m.geom_size[g][0])
            elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mid = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
                mallas.append((d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
        inclinacion[lado] = np.degrees(np.arccos(np.clip(d.xmat[b].reshape(3, 3)[2, 2], -1, 1)))
    assert len(esferas) == 8, f"se esperaban 4 esferas por pie, hay {len(esferas)}"
    return min(esferas), min(mallas), inclinacion, m, d


def main():
    tmp = SALIDA + ".tmp"
    escribir(construir(urdf_a_mjcf(), 0.0), tmp)
    z0 = altura_suelas(tmp)[0]
    escribir(construir(urdf_a_mjcf(), -z0), SALIDA)
    os.remove(tmp)
    zmin, zmalla, incl, m, d = altura_suelas(SALIDA)
    print(f"{SALIDA}: {m.nq} juntas, {m.nu} motores, {m.body_subtreemass[0]:.2f} kg")
    print(f"  pelvis a z = {-z0:.4f} m; suela (esferas) mas baja a z = {zmin * 1000:+.2f} mm, malla del pie a "
          f"{zmalla * 1000:+.1f} mm; inclinacion de los pies: izq {incl['left']:.2f} grados, der {incl['right']:.2f}")
    q = np.array([d.qpos[m.joint(n).qposadr[0]] for n in (g1.MOTORES[i] for i in g1.ARM_SDK)])
    print(f"  qpos0 - postura medida: {np.abs(q - g1.POSTURA_REGULAR[g1.ARM_SDK]).max():.1e} rad")
    for lado in ("izq", "der"):
        print(f"  mano_{lado}: {fmt(np.round(d.site(f'mano_{lado}').xpos, 4))} m")
    print(f"  contactos en la postura de Regular: {d.ncon}")
    for c in d.contact[:d.ncon]:
        print(f"    {m.body(m.geom_bodyid[c.geom1]).name} - {m.body(m.geom_bodyid[c.geom2]).name}: {c.dist * 1000:.1f} mm")


if __name__ == "__main__":
    main()
