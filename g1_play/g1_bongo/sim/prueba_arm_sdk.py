#!/usr/bin/env python3
"""Prueba del simulador con un cliente de rt/arm_sdk como el del bongo. SOLO contra el simulador (dominio 1, lo).

Hace lo que hara el codigo del robot, con las mismas ganancias y la misma entrada y salida que el teleop:
  1. espera rt/lowstate y toma la postura actual de cintura y brazos (la de Regular);
  2. el peso de arm_sdk sube de 0 a 1 en 2 s, con la consigna en esa postura y su par de gravedad;
  3. va a una postura de "listo" (antebrazos hacia delante, manos arriba) y da GOLPES golpes al aire,
     alternando las manos: baja el antebrazo (codo) y la mano (muñeca pitch) y vuelve a subir;
  4. vuelve a la postura inicial en 1.5 s y el peso baja a 0 en 2 s.
Publica a 500 Hz con CRC, como en el robot. El par de gravedad sale del mismo modelo MuJoCo (en el robot sera el
de Pinocchio). Al final: error de seguimiento maximo por fase y altura de las manos.

    python3 sim/prueba_arm_sdk.py [--golpes 6]          (con sim/sim_bongo.py en marcha)

Con el bongo a la distancia por defecto (0.30 m), la postura de "listo" y los golpes dan en los tambores por debajo:
para golpes al aire, sim_bongo.py --distancia 1.5. Para golpear los parches, prueba_parches.py.
"""
import argparse, os, sys, threading, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path.insert(0, BONGO)
import g1  # noqa: E402

DT = 0.002
JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]
IDX = {n[:-len("_joint")]: k for k, n in enumerate(JUNTAS)}   # nombre corto -> posicion en los 17


def suave(a, b, s):
    """Interpolacion de a a b con perfil coseno (velocidad 0 en los extremos), s en [0, 1]."""
    return a + (b - a) * 0.5 * (1 - np.cos(np.pi * np.clip(s, 0, 1)))


class Estado:
    def __init__(self):
        self.cerrojo, self.q, self.n = threading.Lock(), None, 0

    def __call__(self, msg):
        q = np.array([msg.motor_state[i].q for i in g1.ARM_SDK])
        with self.cerrojo:
            self.q, self.n = q, self.n + 1

    def leer(self):
        with self.cerrojo:
            return self.q


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--golpes", type=int, default=6)
    a = ap.parse_args()

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    ChannelFactoryInitialize(1, "lo")          # el simulador; el robot es el dominio 0 y aqui no se puede elegir
    estado = Estado()
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(estado, 10)
    pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
    pub.Init()
    t_lim = time.monotonic() + 3.0
    while estado.leer() is None:
        if time.monotonic() > t_lim:
            sys.exit("no llega rt/lowstate: ¿esta sim/sim_bongo.py en marcha?")
        time.sleep(0.01)

    # modelo para el par de gravedad
    m = mujoco.MjModel.from_xml_path(os.path.join(BONGO, "modelo", "escena.xml"))
    dm = mujoco.MjData(m)
    qadr = np.array([m.joint(n).qposadr[0] for n in JUNTAS])
    vadr = np.array([m.joint(n).dofadr[0] for n in JUNTAS])
    sitios = [m.site("mano_izq").id, m.site("mano_der").id]

    def gravedad(q):
        dm.qpos[qadr] = q
        dm.qvel[:] = 0
        mujoco.mj_forward(m, dm)
        return dm.qfrc_bias[vadr].copy(), [dm.site_xpos[s].copy() for s in sitios]

    msg, crc = unitree_hg_msg_dds__LowCmd_(), CRC()
    kp, kd = g1.KP_ARM_SDK[g1.ARM_SDK], g1.KD_ARM_SDK[g1.ARM_SDK]

    def enviar(q_des, peso):
        tau, _ = gravedad(q_des)
        for k, i in enumerate(g1.ARM_SDK):
            c = msg.motor_cmd[i]
            c.mode, c.q, c.dq, c.kp, c.kd, c.tau = 1, float(q_des[k]), 0.0, float(kp[k]), float(kd[k]), float(tau[k])
        msg.motor_cmd[g1.PESO].q = float(peso)
        msg.crc = crc.Crc(msg)
        pub.Write(msg)

    q0 = estado.leer().copy()
    listo = q0.copy()
    for lado, s in (("left", 1), ("right", -1)):
        listo[IDX[f"{lado}_shoulder_pitch"]] = -0.2
        listo[IDX[f"{lado}_shoulder_roll"]] = 0.25 * s
        listo[IDX[f"{lado}_elbow"]] = 0.35
        listo[IDX[f"{lado}_wrist_roll"]] = 0.0
        listo[IDX[f"{lado}_wrist_pitch"]] = -0.3
    golpe = {"left": listo.copy(), "right": listo.copy()}
    for lado in golpe:
        golpe[lado][IDX[f"{lado}_elbow"]] = 0.85
        golpe[lado][IDX[f"{lado}_wrist_pitch"]] = 0.25

    # fases: (nombre, duracion, funcion s -> (q_des, peso))
    fases = [("peso 0 -> 1", 2.0, lambda s: (q0, s)),
             ("a listo", 1.5, lambda s: (suave(q0, listo, s), 1.0))]
    for k in range(a.golpes):
        lado = ("right", "left")[k % 2]
        fases += [(f"golpe {k + 1} ({'der' if lado == 'right' else 'izq'})", 0.15,
                   lambda s, l=lado: (suave(listo, golpe[l], s), 1.0)),
                  ("subir", 0.3, lambda s, l=lado: (suave(golpe[l], listo, s), 1.0))]
    fases += [("a Regular", 1.5, lambda s: (suave(listo, q0, s), 1.0)),
              ("peso 1 -> 0", 2.0, lambda s: (q0, 1.0 - s))]

    print(f"prueba: {len(fases)} fases, {sum(f[1] for f in fases):.1f} s", flush=True)
    t_sig = time.monotonic()
    for nombre, dur, f in fases:
        err, zmin = 0.0, [9.0, 9.0]
        n = max(1, round(dur / DT))
        for paso in range(n + 1):
            q_des, peso = f(paso / n)
            enviar(q_des, peso)
            q = estado.leer()
            if peso > 0.999:
                err = max(err, float(np.abs(q - q_des).max()))
            _, manos = gravedad(q)
            zmin = [min(zmin[i], manos[i][2]) for i in range(2)]
            t_sig += DT
            espera = t_sig - time.monotonic()
            if espera > 0:
                time.sleep(espera)
        print(f"  {nombre:18s} {dur:4.2f} s  error max {np.degrees(err):5.2f} grados  "
              f"z min manos izq {zmin[0]:.3f} der {zmin[1]:.3f} m", flush=True)
    for _ in range(25):        # el peso se queda en 0 un momento, como al salir del teleop
        enviar(q0, 0.0)
        time.sleep(DT)
    q = estado.leer()
    print(f"final: peso 0, cintura y brazos a {np.degrees(np.abs(q - q0).max()):.2f} grados de la postura inicial",
          flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
