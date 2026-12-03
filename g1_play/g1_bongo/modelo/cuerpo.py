"""Donde esta la pelvis cuando el robot se sostiene solo (politica de piernas): con los pies quietos en el suelo, la
pelvis la ponen las juntas de las piernas.

En modelo/g1_manos_goma.xml la pelvis esta fija y las piernas no tienen juntas (postura de Regular). Con la politica,
el cuerpo se mueve con los brazos: en la simulacion de su paquete, con los brazos en reposo la pelvis queda a 0.753 m
y 2.3 grados hacia atras (en Regular, 0.764 m y 2.4 hacia delante). Aqui se calcula la pose de la pelvis con la
cinematica de las piernas del modelo de la politica (models/g1_utec_goma.xml de su paquete, G1_POLITICA), y los
pies como referencia fija:
  - en la postura de reposo (q29 de rt/lowstate con los brazos en reposo, cuando se mide el bongo con la camara):
    las suelas de los dos pies planas sobre el suelo (z = 0, la media de los dos pies) y la pelvis en x = y = 0 y
    yaw 0, como en el resto del proyecto (el bongo se mide respecto a la pelvis);
  - en otra postura (por ejemplo, con las manos sobre los parches): la pelvis donde la ponen las piernas con los pies
    en el mismo sitio que en el reposo (la media de lo que da cada pie).

    import cuerpo
    c = cuerpo.Cuerpo(q29_reposo)                   # q29: rad, orden de rt/lowstate (g1.MOTORES)
    pos, quat = c.pelvis(q29)                       # pose de la pelvis en el mundo (quat w x y z)
    cuerpo.poner_pelvis(m, pos, quat)               # en el modelo del bongo (la pelvis es un cuerpo fijo)
"""
import os
import numpy as np
import mujoco

POLITICA = os.environ.get("G1_POLITICA", os.path.expanduser(
    "~/Documents/g1_sim_goma_20261203_legs9500_brazos2bc/g1_sim_goma_20261203_legs9500_brazos2bc"))
PIES = ("left_ankle_roll_link", "right_ankle_roll_link")
SUELA = np.array([0.035, 0.0, -0.035])      # centro de la suela en el marco del pie: las 4 esferas de contacto del
                                            # URDF de Unitree (x de -0.05 a 0.12, z -0.03, radio 0.005)
PIERNAS_Y_CINTURA = 15


def _mat(q):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, q)
    return R.reshape(3, 3)


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=float).ravel())
    return q


def _media_rot(Rs):
    """Media de rotaciones parecidas (la proyeccion de la media de las matrices sobre SO(3))."""
    U, _, Vt = np.linalg.svd(np.mean(Rs, axis=0))
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def rpy(R):
    """roll, pitch, yaw (grados) de una matriz de rotacion, como la IMU (ZYX)."""
    return np.degrees([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])])


class Cuerpo:
    def __init__(self, q29_reposo, politica=POLITICA):
        import g1
        ruta = os.path.join(politica, "models", "g1_utec_goma.xml")
        if not os.path.isfile(ruta):
            raise FileNotFoundError(f"no encuentro el modelo de la politica: {ruta} (G1_POLITICA)")
        self.m = mujoco.MjModel.from_xml_path(ruta)
        self.d = mujoco.MjData(self.m)
        self.qadr = np.array([self.m.joint(n).qposadr[0] for n in g1.MOTORES[:PIERNAS_Y_CINTURA]])
        self.pies = [self.m.body(n).id for n in PIES]
        self.pelvis_id = self.m.body("pelvis").id
        Tp = self._pies_en_pelvis(q29_reposo)
        R0 = _media_rot([R for R, _ in Tp]).T              # pies planos: la pelvis con esta rotacion
        yaw = np.arctan2(R0[1, 0], R0[0, 0])
        c, s = np.cos(-yaw), np.sin(-yaw)
        Rwp = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ R0      # y sin yaw
        suelas = [Rwp @ (p + R @ SUELA) for R, p in Tp]
        pwp = np.array([0.0, 0.0, -np.mean([sv[2] for sv in suelas])])
        self.pies_mundo = [(Rwp @ R, pwp + Rwp @ p) for R, p in Tp]   # cada pie en el mundo, fijo
        self.reposo = (pwp, Rwp)

    def _pies_en_pelvis(self, q29):
        """(R, p) de cada pie en el marco de la pelvis, con las piernas en q29."""
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[3:7] = [1, 0, 0, 0]
        d.qpos[:3] = 0.0
        d.qpos[self.qadr] = np.asarray(q29, dtype=float)[:PIERNAS_Y_CINTURA]
        mujoco.mj_kinematics(self.m, d)
        Rp, pp = d.xmat[self.pelvis_id].reshape(3, 3), d.xpos[self.pelvis_id]
        return [(Rp.T @ d.xmat[b].reshape(3, 3), Rp.T @ (d.xpos[b] - pp)) for b in self.pies]

    def pelvis(self, q29):
        """(pos, quat) de la pelvis en el mundo con las piernas en q29 y los pies donde estaban en el reposo."""
        Rs, ps = [], []
        for (Rwf, pwf), (Rpf, ppf) in zip(self.pies_mundo, self._pies_en_pelvis(q29)):
            R = Rwf @ Rpf.T
            Rs.append(R)
            ps.append(pwf - R @ ppf)
        return np.mean(ps, axis=0), _quat(_media_rot(Rs))

    def desacuerdo(self, q29):
        """Cuanto difieren las poses de la pelvis que da cada pie (m, grados): si los pies no se movieron, ~0."""
        out = []
        for (Rwf, pwf), (Rpf, ppf) in zip(self.pies_mundo, self._pies_en_pelvis(q29)):
            R = Rwf @ Rpf.T
            out.append((pwf - R @ ppf, R))
        (p1, R1), (p2, R2) = out
        ang = np.degrees(np.arccos(np.clip((np.trace(R1.T @ R2) - 1) / 2, -1, 1)))
        return float(np.linalg.norm(p1 - p2)), float(ang)


def poner_pelvis(m, pos, quat):
    """La pelvis del modelo del bongo (cuerpo fijo, sin junta libre) en esa pose; despues, mj_kinematics."""
    m.body("pelvis").pos[:] = pos
    m.body("pelvis").quat[:] = quat
