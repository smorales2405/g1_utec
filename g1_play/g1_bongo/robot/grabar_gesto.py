#!/usr/bin/env python3
"""SOLO LECTURA: graba rt/lowstate mientras el G1 hace un gesto. No publica nada en DDS: no puede mover el robot.

El gesto se hace en el control normal de Unitree (R2+A), SIN la politica de piernas: doble A en el mando, o
robot/gesto_sdk.py en otra terminal. Empezar a grabar, lanzar el gesto y, cuando los brazos vuelvan al reposo,
Ctrl-C.

En el PC2 del robot, con el entorno del teleop (ssh -t, para que Ctrl-C llegue al programa):
    scp robot/grabar_gesto.py robot/gesto_sdk.py unitree@192.168.0.152:~/utec/bongo/
    ssh -t unitree@192.168.0.152 '~/utec/teleoperacion/env_tv/bin/python ~/utec/bongo/grabar_gesto.py'

    grabar_gesto.py [--iface eth1] [--segundos 60] [--salida ~/utec/bongo/gesto_aplauso_<fecha>.npz]

El .npz lleva, por muestra: t [s], q, dq y tau de los 29 motores (rad, orden de rt/lowstate; brazos y cintura son
12..28) y rpy de la IMU; ademas mode_machine.
"""
import argparse
import os
import sys
import threading
import time

import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

BRAZOS_CINTURA = slice(12, 29)
UMBRAL_QUIETO = 0.03    # rad respecto a la primera (o la ultima) muestra: por encima, el gesto esta en marcha
VEL_DEPLOY = 3.0        # rad/s: lo mas que deja pasar deploy.py por rt/arm_reference

p = argparse.ArgumentParser()
p.add_argument("--iface", default="eth1")
p.add_argument("--dominio", type=int, default=0)
p.add_argument("--segundos", type=float, default=60.0, help="tope de la grabacion; Ctrl-C la corta antes")
p.add_argument("--salida", default=None)
a = p.parse_args()
salida = os.path.expanduser(a.salida or f"~/utec/bongo/gesto_aplauso_{time.strftime('%Y%m%d_%H%M%S')}.npz")
os.makedirs(os.path.dirname(salida) or ".", exist_ok=True)

ChannelFactoryInitialize(a.dominio, a.iface)
filas, cerrojo, modos = [], threading.Lock(), set()


def recibir(m):
    f = ([time.monotonic()] + [m.motor_state[i].q for i in range(29)] + [m.motor_state[i].dq for i in range(29)]
         + [m.motor_state[i].tau_est for i in range(29)] + list(m.imu_state.rpy))
    with cerrojo:
        filas.append(f)
        modos.add(m.mode_machine)


s = ChannelSubscriber("rt/lowstate", LowState_)
s.Init(recibir, 10)
time.sleep(1.0)
if not filas:
    print(f"rt/lowstate NO LLEGA por {a.iface}", flush=True)
    os._exit(1)

print(f"GRABANDO (como mucho {a.segundos:.0f} s). Lanza el gesto ahora; Ctrl-C cuando los brazos vuelvan al reposo.",
      flush=True)
try:
    time.sleep(a.segundos)
except KeyboardInterrupt:
    pass
s.Close()
with cerrojo:
    x = np.array(filas)
t = x[:, 0] - x[0, 0]
q, dq, tau, rpy = x[:, 1:30], x[:, 30:59], x[:, 59:88], x[:, 88:91]
np.savez_compressed(salida, t=t, q=q, dq=dq, tau=tau, rpy=rpy, mode_machine=sorted(modos))
print(f"\nguardado {salida}: {len(t)} muestras, {t[-1]:.1f} s ({(len(t) - 1) / t[-1]:.0f} Hz)")

u = q[:, BRAZOS_CINTURA]
fuera = np.where((np.abs(u - u[0]).max(1) > UMBRAL_QUIETO) & (np.abs(u - u[-1]).max(1) > UMBRAL_QUIETO))[0]
if not len(fuera):
    print("AVISO: los brazos no se movieron: el gesto no quedo grabado")
    sys.stdout.flush()
    os._exit(1)
g = slice(fuera[0], fuera[-1] + 1)
vel = np.abs(dq[g][:, BRAZOS_CINTURA])
print(f"movimiento entre {t[g][0]:.2f} y {t[g][-1]:.2f} s ({t[g][-1] - t[g][0]:.2f} s)")
print(f"recorrido maximo {np.degrees(np.ptp(u[g], axis=0).max()):.0f} grados; velocidad maxima {vel.max():.2f} rad/s"
      f" (motor {12 + vel.max(0).argmax()}); deploy.py recorta a {VEL_DEPLOY:.0f} rad/s")
sys.stdout.flush()
os._exit(0)   # sin esperar a que cyclonedds cierre sus hilos
