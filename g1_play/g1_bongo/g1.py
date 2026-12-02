"""Constantes del G1 EDU-U6 (29 DOF) para rt/arm_sdk y rt/lowstate: las usan el simulador y el codigo del robot.

Sin dependencias fuera de numpy, para que valga igual en este PC (python3 del sistema) y en el PC2 del robot
(env_tv, Python 3.10).
"""
import numpy as np

# Orden de los 29 motores en rt/lowcmd, rt/arm_sdk y rt/lowstate (unitree_mujoco/unitree_robots/g1/
# g1_joint_index_dds.md). El nombre es el de la junta en el URDF/MJCF.
MOTORES = ([f"{l}_{j}_joint" for l in ("left", "right")
            for j in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
           + ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
           + [f"{l}_{j}_joint" for l in ("left", "right")
              for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                        "wrist_roll", "wrist_pitch", "wrist_yaw")])
N_MOTORES = 29

PIERNAS = list(range(0, 12))
CINTURA = [12, 13, 14]                  # yaw, roll, pitch
BRAZO_IZQ = list(range(15, 22))         # hombro pitch, roll, yaw, codo, muneca roll, pitch, yaw
BRAZO_DER = list(range(22, 29))
BRAZOS = BRAZO_IZQ + BRAZO_DER
ARM_SDK = CINTURA + BRAZOS              # lo que mezcla la locomocion con rt/arm_sdk (12..28)
PESO = 29                               # motor_cmd[29].q: peso de arm_sdk, 0 = locomocion, 1 = arm_sdk
MUNECAS = [19, 20, 21, 26, 27, 28]

# Ganancias de xr_teleoperate (G1_29_ArmController, commit 817fb00) en --motion: las del teleop que funciona en
# los dos G1. Cintura kp 300, hombros y codos 80, munecas 40.
KP_ARM_SDK = np.zeros(N_MOTORES)
KD_ARM_SDK = np.zeros(N_MOTORES)
KP_ARM_SDK[CINTURA], KD_ARM_SDK[CINTURA] = 300.0, 3.0
KP_ARM_SDK[BRAZOS], KD_ARM_SDK[BRAZOS] = 80.0, 3.0
KP_ARM_SDK[MUNECAS], KD_ARM_SDK[MUNECAS] = 40.0, 1.5

# Postura de la locomocion en modo Regular (R1+Y, FSM 501), medida en el G1 .152 el 2026-12-01 de pie, quieto,
# 6256 muestras de rt/lowstate en 6 s (desviacion < 0.01 grados). Radianes, orden de MOTORES.
# Fuente: modelo/postura_regular_152.json (robot/medir_postura.py).
POSTURA_REGULAR = np.array([
    -0.33102, -0.01108, 0.01106, 0.61511, -0.30846, 0.00791,             # pierna izquierda
    -0.36588, 0.01444, -0.01501, 0.62471, -0.27790, -0.02460,            # pierna derecha
    -0.00097, -0.00206, -0.03147,                                        # cintura
    0.28946, 0.21737, -0.00841, 0.98368, 0.17745, 0.02490, -0.01466,     # brazo izquierdo
    0.29183, -0.22651, 0.02199, 0.97999, -0.23954, 0.03832, -0.00447,    # brazo derecho
])
# IMU de rt/lowstate (en la pelvis) en esa postura: roll, pitch, yaw en radianes. El yaw no importa.
RPY_REGULAR = np.array([0.00578, 0.04254, 0.0])

MODE_MACHINE_REAL = 5   # lo que publican los dos G1 en rt/lowstate (la app dice 15; el modelo es el del 15)
