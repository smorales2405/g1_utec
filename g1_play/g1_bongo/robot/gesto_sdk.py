#!/usr/bin/env python3
"""MUEVE EL ROBOT: lanza el aplauso de Unitree (accion "clap", id 17) con G1ArmActionClient.

Solo con el control normal de Unitree (R2+A), de pie y SIN la politica de piernas. Despejar el espacio delante del
robot (sin el bongo). Pide [Enter] antes de moverse. A los --espera segundos manda "release arm" (99), que devuelve
los brazos al reposo.

En el PC2 del robot:
    ssh -t unitree@192.168.0.152 '~/utec/teleoperacion/env_tv/bin/python ~/utec/bongo/gesto_sdk.py'

    gesto_sdk.py [--iface eth1] [--espera 6] [--sin-soltar] [--listar]
"""
import argparse
import os
import sys
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map

p = argparse.ArgumentParser()
p.add_argument("--iface", default="eth1")
p.add_argument("--espera", type=float, default=6.0, help="s entre el aplauso y soltar los brazos")
p.add_argument("--sin-soltar", action="store_true", help="no mandar 'release arm' al final")
p.add_argument("--listar", action="store_true", help="solo pedir la lista de acciones del robot; no mueve nada")
a = p.parse_args()

ChannelFactoryInitialize(0, a.iface)
cliente = G1ArmActionClient()
cliente.SetTimeout(10.0)
cliente.Init()


def ejecutar(nombre):
    codigo = cliente.ExecuteAction(action_map[nombre])
    print(f"{nombre} ({action_map[nombre]}): codigo {codigo}" + ("" if codigo == 0 else "  <-- ERROR"), flush=True)
    return codigo


if a.listar:
    print(cliente.GetActionList(), flush=True)
    os._exit(0)

input("El robot va a APLAUDIR. Espacio despejado y alguien con el mando. [Enter] para seguir, Ctrl-C para salir: ")
codigo = ejecutar("clap")
if codigo == 0 and not a.sin_soltar:
    try:
        time.sleep(a.espera)
    finally:                       # tambien con Ctrl-C: que no se quede con los brazos arriba
        codigo = ejecutar("release arm")
sys.stdout.flush()
os._exit(0 if codigo == 0 else 1)
