"""Carga la escena del bongo (escena.xml) con el stand donde se quiera: distancia, lateral, altura e inclinacion.

    import escena
    m = escena.cargar(distancia=0.30, inclinacion=20)      # MjModel; lo que no se da, como en bongo_stand.xml
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    escena.parches(m, d)    # {"grande": (centro, normal), "pequeno": ...} en el mundo
    escena.colocar(m, distancia=0.5, inclinacion=30)   # mover el stand en un modelo ya cargado (barridos)

  distancia    x del eje del tubo del stand (el de la rotula), m. El robot esta en x = 0 mirando a +x.
  lateral      y del eje del tubo, m (0 = centrado con el robot).
  altura       junta bongo_altura del URDF, m: 0 = el soporte a 47 mm del eje (lo mas bajo), hasta 0.30.
  inclinacion  junta bongo_inclinacion, grados: 0 = parches horizontales; positivo, inclinados hacia el robot
               (hasta 90); negativo, hacia el otro lado (hasta -21).
  giro         giro del stand sobre el suelo alrededor del eje del tubo, grados (positivo, antihorario visto desde
               arriba). 0 = la linea entre los dos tambores paralela a los hombros del robot.
Con altura 0 e inclinacion 0, la parte superior del bongo esta a 0.977 m del suelo, como en el real.

En MuJoCo el stand no tiene juntas (los golpes no lo mueven): la altura y la inclinacion se fijan en el modelo antes
de compilarlo, con MjSpec. Los limites son los del URDF (bongo/bongo_stand.urdf).
"""
import os
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
ESCENA = os.path.join(AQUI, "escena.xml")
URDF = os.path.join(AQUI, "bongo", "bongo_stand.urdf")
MJCF_BONGO = os.path.join(AQUI, "bongo_stand.xml")
TAMBORES = ("grande", "pequeno")


def _limites():
    j = {e.get("name"): e.find("limit") for e in ET.parse(URDF).getroot().findall("joint")}
    alt = (float(j["bongo_altura"].get("lower")), float(j["bongo_altura"].get("upper")))
    inc = tuple(np.degrees([float(j["bongo_inclinacion"].get("lower")), float(j["bongo_inclinacion"].get("upper"))]))
    return alt, inc


def _defecto():
    r = ET.parse(MJCF_BONGO).getroot()
    base = r.find(".//body[@name='bongo_base']")
    link2 = r.find(".//body[@name='bongo_link2']")
    x, y, _ = (float(v) for v in base.get("pos").split())
    return x, y, float(link2.get("pos").split()[2])


LIMITE_ALTURA, LIMITE_INCLINACION = _limites()
DISTANCIA, LATERAL, Z_EJE0 = _defecto()


def _giro(grados):
    """Cuaternion de la base del stand: en bongo_stand.xml esta girada 180 grados (el robot del lado de la rotula)."""
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.array([0.0, 0.0, 1.0]), np.radians(180.0 + grados))
    return q


def cargar(distancia=None, lateral=None, altura=0.0, inclinacion=0.0, giro=0.0, escena=ESCENA):
    """MjModel de la escena con el stand en esa posicion. inclinacion y giro en grados."""
    distancia = DISTANCIA if distancia is None else distancia
    lateral = LATERAL if lateral is None else lateral
    if not LIMITE_ALTURA[0] - 1e-9 <= altura <= LIMITE_ALTURA[1] + 1e-9:
        raise ValueError(f"altura {altura} m fuera de {LIMITE_ALTURA}")
    if not LIMITE_INCLINACION[0] - 1e-6 <= inclinacion <= LIMITE_INCLINACION[1] + 1e-6:
        raise ValueError(f"inclinacion {inclinacion} grados fuera de {LIMITE_INCLINACION}")
    s = mujoco.MjSpec.from_file(os.path.abspath(escena))
    s.body("bongo_base").pos = [distancia, lateral, 0.0]
    s.body("bongo_base").quat = _giro(giro)
    s.body("bongo_link2").pos = [0.0, 0.0, Z_EJE0 + altura]
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.array([0.0, 1.0, 0.0]), np.radians(inclinacion))
    s.body("bongo_link3").quat = q
    return s.compile()


def colocar(m, distancia=None, lateral=None, altura=0.0, inclinacion=0.0, giro=0.0):
    """Mueve el stand en un MjModel ya cargado, sin recompilar (para barridos): el stand no tiene juntas y sus
    cuerpos son estaticos, asi que basta cambiar body_pos y body_quat. Despues hace falta mj_kinematics o mj_forward."""
    distancia = DISTANCIA if distancia is None else distancia
    lateral = LATERAL if lateral is None else lateral
    m.body("bongo_base").pos[:] = [distancia, lateral, 0.0]
    m.body("bongo_base").quat[:] = _giro(giro)
    m.body("bongo_link2").pos[:] = [0.0, 0.0, Z_EJE0 + altura]
    mujoco.mju_axisAngle2Quat(m.body("bongo_link3").quat, np.array([0.0, 1.0, 0.0]), np.radians(inclinacion))


def parches(m, d):
    """Centro y normal (hacia fuera del tambor) de cada parche, en el mundo."""
    return {t: (d.site(f"centro_parche_{t}").xpos.copy(), d.site(f"centro_parche_{t}").xmat.reshape(3, 3)[:, 2].copy())
            for t in TAMBORES}


def describir(m, d):
    lineas = []
    for t, (c, n) in parches(m, d).items():
        incl = np.degrees(np.arccos(np.clip(n[2], -1, 1)))
        lineas.append(f"parche {t}: centro ({c[0]:.3f}, {c[1]:+.3f}, {c[2]:.3f}) m, inclinado {incl:.0f} grados")
    return "; ".join(lineas)
