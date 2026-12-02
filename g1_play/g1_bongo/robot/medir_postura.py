#!/usr/bin/env python3
"""SOLO LECTURA: postura del G1 en rt/lowstate durante N s. No publica nada en DDS: no puede mover el robot.

Guarda la media, la desviacion, el minimo y el maximo de q, la media de dq y de tau_est de los 29 motores, la IMU
(rpy, cuaternion, acelerometro), las temperaturas y mode_machine. Asi se midio modelo/postura_regular_152.json.

En el PC2 del robot, con el entorno del teleop:
    scp robot/medir_postura.py unitree@192.168.0.152:/tmp/
    ssh unitree@192.168.0.152 '~/utec/teleoperacion/env_tv/bin/python /tmp/medir_postura.py eth1 6 /tmp/postura.json'

    medir_postura.py [IFACE=eth1] [SEGUNDOS=5] [SALIDA=/tmp/postura_regular.json]
"""
import json, os, sys, threading, time
import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

iface = sys.argv[1] if len(sys.argv) > 1 else "eth1"
seg = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
salida = sys.argv[3] if len(sys.argv) > 3 else "/tmp/postura_regular.json"
ChannelFactoryInitialize(0, iface)
filas, cerrojo, modos = [], threading.Lock(), set()


def recibir(m):
    f = ([m.motor_state[i].q for i in range(29)] + [m.motor_state[i].dq for i in range(29)]
         + [m.motor_state[i].tau_est for i in range(29)] + list(m.imu_state.rpy) + list(m.imu_state.quaternion)
         + list(m.imu_state.accelerometer) + [m.motor_state[i].temperature[0] for i in range(29)])
    with cerrojo:
        filas.append(f)
        modos.add((m.mode_machine, m.mode_pr))


s = ChannelSubscriber("rt/lowstate", LowState_)
s.Init(recibir, 10)
time.sleep(seg)
s.Close()
with cerrojo:
    a = np.array(filas)
if not len(a):
    print(f"rt/lowstate NO LLEGA por {iface} en {seg:.0f} s", flush=True)
    os._exit(1)
r = lambda x: [round(float(v), 5) for v in x]
d = {"muestras": len(a), "segundos": seg, "mode_machine/mode_pr": sorted(modos),
     "q_media": r(a[:, 0:29].mean(0)), "q_desv": r(a[:, 0:29].std(0)), "q_min": r(a[:, 0:29].min(0)),
     "q_max": r(a[:, 0:29].max(0)), "dq_media": r(a[:, 29:58].mean(0)), "tau_media": r(a[:, 58:87].mean(0)),
     "tau_desv": r(a[:, 58:87].std(0)), "rpy_media": r(a[:, 87:90].mean(0)), "quat_media": r(a[:, 90:94].mean(0)),
     "acc_media": r(a[:, 94:97].mean(0)), "temp": r(a[:, 97:126].mean(0)),
     "fecha": time.strftime("%Y-%m-%d %H:%M:%S")}
with open(salida, "w") as f:
    json.dump(d, f, indent=1)
print(json.dumps(d), flush=True)
os._exit(0)   # sin esperar a que cyclonedds cierre sus hilos
