#!/usr/bin/env python3
"""Prueba del bongo en el simulador: la mano derecha golpea el parche grande y la izquierda el pequeño. SOLO simulador.

Con sim/sim_bongo.py en marcha y el bongo en el mismo sitio (los mismos --distancia, --lateral, --altura e
--inclinacion en los dos):
  1. IK de posicion (minimos cuadrados amortiguados, sin colisiones) en el modelo de la escena: el centro de cada mano
     ARRIBA m por encima del centro de su parche (a lo largo de su normal) y, para el golpe, BAJO m por debajo, para
     que la mano llegue al parche y el contacto la pare. El brazo izquierdo arranca del espejo del derecho.
  2. Por rt/arm_sdk, como prueba_arm_sdk.py: el peso sube en 2 s, los brazos van a la postura de arriba, GOLPES golpes
     alternando las manos (bajar en 0.18 s, subir en 0.35 s), vuelta a Regular y el peso baja en 2 s.
sim_bongo.py escribe cada contacto: aqui tienen que salir right_rubber_hand - parche_grande y left_rubber_hand -
parche_pequeno. Es un punto de partida para buscar la distancia y la inclinacion buenas, no el control del bongo.

    python3 sim/prueba_parches.py [--golpes 4] [--distancia 0.30] [--lateral 0] [--altura 0] [--inclinacion 0]

Con --posturas analisis/resultados/colocacion.json usa en cambio las posturas de analisis/colocacion.py para esa
distancia e inclinacion (tienen que estar en su rejilla, con la altura y el lateral en 0): golpes con las puntas de
los 4 dedos, cada mano alternando el centro y la parte baja del parche (der centro, izq centro, der borde, izq
borde, ...), cada golpe desde la alzada del analisis (6 cm por encima del parche a lo largo de su normal): bajar en
BAJAR s, quieto QUIETO s y subir en SUBIR s. Para que llegue, la consigna del golpe pasa un poco del parche (PASAR,
de la alzada al contacto): con kp 80, a 0.18 s el brazo se queda corto. De Regular a la espera (la alzada sobre el
centro) y de vuelta, por dos puntos de paso (las manos delante del pecho y sobre la espera), para no pasar por
debajo de los tambores.
"""
import argparse, os, sys, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path.insert(0, BONGO)
sys.path.insert(0, os.path.join(BONGO, "modelo"))
import g1  # noqa: E402
import escena  # noqa: E402

DT = 0.002
ARRIBA, BAJO = 0.12, 0.02          # m sobre y bajo el parche, a lo largo de su normal
ATRAS = 0.02                       # m: el centro de la mano, algo mas cerca del robot que el del parche
JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]
ESPEJO = np.array([1, -1, -1, 1, -1, 1, -1])   # brazo izquierdo = espejo del derecho (roll y yaw cambian de signo)
MANO = {"right": ("mano_der", "grande"), "left": ("mano_izq", "pequeno")}
PASAR = 0.25             # con --posturas: la consigna del golpe pasa del contacto un 25 % del camino de la alzada
BAJAR, QUIETO, SUBIR = 0.25, 0.10, 0.30    # s: duracion del golpe con --posturas
PASO_PECHO = (0.12, 1.00)                   # m: 1er punto de paso de cada mano (x, z), delante del pecho
PASO_ARRIBA = np.array([-0.10, 0.0, 0.12])  # m: 2o punto de paso, sobre la espera: de Regular a la espera, y vuelta


def suave(a, b, s):
    return a + (b - a) * 0.5 * (1 - np.cos(np.pi * np.clip(s, 0, 1)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--golpes", type=int, default=4)
    ap.add_argument("--distancia", type=float)
    ap.add_argument("--lateral", type=float)
    ap.add_argument("--altura", type=float, default=0.0)
    ap.add_argument("--inclinacion", type=float, default=0.0)
    ap.add_argument("--posturas", help="colocacion.json de analisis/colocacion.py: golpes con las puntas de los dedos")
    a = ap.parse_args()

    m = escena.cargar(a.distancia, a.lateral, a.altura, a.inclinacion)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    parches = escena.parches(m, d)
    qadr = np.array([m.joint(n).qposadr[0] for n in JUNTAS])
    vadr = np.array([m.joint(n).dofadr[0] for n in JUNTAS])
    lim = m.jnt_range[[m.joint(n).id for n in JUNTAS]]
    jac = np.zeros((3, m.nv))

    def ik(q, lado, objetivo, iteraciones=400):
        q = q.copy()
        idx = [k for k, n in enumerate(JUNTAS) if n.startswith(lado)]
        sitio = m.site(MANO[lado][0]).id
        for _ in range(iteraciones):
            d.qpos[qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            e = objetivo - d.site_xpos[sitio]
            if np.linalg.norm(e) < 1e-4:
                break
            mujoco.mj_jacSite(m, d, jac, None, sitio)
            Jr = jac[:, vadr[idx]]
            q[idx] = np.clip(q[idx] + Jr.T @ np.linalg.solve(Jr @ Jr.T + 1e-4 * np.eye(3), e), lim[idx, 0], lim[idx, 1])
        return q, float(np.linalg.norm(e))

    def objetivo(lado, sobre):
        c, n = parches[MANO[lado][1]]
        return c + sobre * n + np.array([-ATRAS, 0.0, 0.0])

    q0 = g1.POSTURA_REGULAR[g1.ARM_SDK].copy()
    der = slice(JUNTAS.index("right_shoulder_pitch_joint"), JUNTAS.index("right_wrist_yaw_joint") + 1)
    izq = slice(JUNTAS.index("left_shoulder_pitch_joint"), JUNTAS.index("left_wrist_yaw_joint") + 1)
    print(f"bongo: {escena.describir(m, d)}")
    golpes = []                       # (texto, postura de espera, postura arriba, consigna del golpe), 17 juntas
    if a.posturas:
        import json
        datos = json.load(open(a.posturas))
        dist = escena.DISTANCIA if a.distancia is None else a.distancia
        fila = next((f for f in datos["filas"] if abs(f["distancia"] - dist) < 1e-6
                     and abs(f["inclinacion"] - a.inclinacion) < 1e-6), None)
        if fila is None or a.altura or (a.lateral or 0.0):
            sys.exit(f"{a.posturas} no tiene la distancia {dist} con la inclinacion {a.inclinacion} (altura y lateral 0)")
        if not fila["ok"]:
            sys.exit(f"con distancia {dist} e inclinacion {a.inclinacion} no hay solucion: "
                     + "; ".join(f"{k}: {v.get('motivo', 'ok')}" for k, v in fila["tareas"].items()) + "; ".join(fila["pares"]))
        T = fila["tareas"]
        espera = q0.copy()
        espera[der], espera[izq] = T["der_centro"]["q_alzada"], T["izq_centro"]["q_alzada"]
        # puntos de paso para ir de Regular a la espera sin pasar por debajo de los tambores: las manos suben
        # delante del pecho y despues van por encima de su espera
        pecho, paso = q0.copy(), espera.copy()
        for lado in ("right", "left"):            # el brazo izquierdo, desde el espejo del derecho
            if lado == "left":
                pecho[izq] = pecho[der] * ESPEJO
            d.qpos[qadr] = espera
            mujoco.mj_kinematics(m, d)
            sobre = d.site(MANO[lado][0]).xpos.copy()
            pecho, _ = ik(pecho, lado, np.array([PASO_PECHO[0], sobre[1], PASO_PECHO[1]]))
            paso, _ = ik(paso, lado, sobre + PASO_ARRIBA)
        for k in range(a.golpes):
            mano, punto = ("der", "izq")[k % 2], ("centro", "borde")[(k // 2) % 2]
            sl = der if mano == "der" else izq
            arriba, golpe = espera.copy(), espera.copy()
            qa, qc = np.array(T[f"{mano}_{punto}"]["q_alzada"]), np.array(T[f"{mano}_{punto}"]["q"])
            arriba[sl], golpe[sl] = qa, qc + PASAR * (qc - qa)
            R = m.geom(f"parche_{'grande' if mano == 'der' else 'pequeno'}").size[0]
            esperado = "(0, 0)" if punto == "centro" else f"(+{(R - datos['parametros']['BORDE']) * 1000:.0f}, 0)"
            golpes.append((f"mano {'derecha' if mano == 'der' else 'izquierda'} -> parche "
                           f"{'grande' if mano == 'der' else 'pequeno'}, {punto}: las puntas en {esperado} mm",
                           espera, arriba, golpe))
        print(f"posturas de {os.path.basename(a.posturas)}: distancia {dist}, inclinacion {a.inclinacion:+.0f}", flush=True)
    else:
        arriba, e = ik(q0, "right", objetivo("right", ARRIBA))
        arriba[izq] = arriba[der] * ESPEJO
        arriba, e2 = ik(arriba, "left", objetivo("left", ARRIBA))
        golpe = {l: ik(arriba, l, objetivo(l, -BAJO))[0] for l in MANO}
        print(f"IK arriba: error {e * 1000:.1f} mm (der), {e2 * 1000:.1f} mm (izq)", flush=True)
        for k in range(a.golpes):
            lado = ("right", "left")[k % 2]
            golpes.append((f"mano {'derecha' if lado == 'right' else 'izquierda'} -> parche {MANO[lado][1]}",
                           arriba, arriba, golpe[lado]))
    espera = golpes[0][1] if golpes else q0
    if not a.posturas:
        pecho = paso = None

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC
    ChannelFactoryInitialize(1, "lo")           # el simulador
    pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
    pub.Init()
    msg, crc = unitree_hg_msg_dds__LowCmd_(), CRC()
    kp, kd = g1.KP_ARM_SDK[g1.ARM_SDK], g1.KD_ARM_SDK[g1.ARM_SDK]

    def gravedad(q):
        d.qpos[qadr] = q
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        return d.qfrc_bias[vadr].copy()

    t_sig = [time.monotonic()]

    def enviar(q, peso):
        tau = gravedad(q)
        for k, i in enumerate(g1.ARM_SDK):
            c = msg.motor_cmd[i]
            c.mode, c.q, c.dq, c.kp, c.kd, c.tau = 1, float(q[k]), 0.0, float(kp[k]), float(kd[k]), float(tau[k])
        msg.motor_cmd[g1.PESO].q = float(peso)
        msg.crc = crc.Crc(msg)
        pub.Write(msg)
        t_sig[0] += DT
        time.sleep(max(0.0, t_sig[0] - time.monotonic()))

    def tramo(qa, qb, T, peso=1.0):
        n = max(1, round(T / DT))
        for i in range(n + 1):
            enviar(suave(qa, qb, i / n), peso)

    time.sleep(0.3)
    t_sig[0] = time.monotonic()
    for i in range(1001):
        enviar(q0, i / 1000)
    if paso is None:
        tramo(q0, espera, 2.0)
    else:
        tramo(q0, pecho, 1.5)
        tramo(pecho, paso, 1.0)
        tramo(paso, espera, 1.0)
    for k, (texto, esp, arr, gol) in enumerate(golpes):
        print(f"golpe {k + 1}: {texto}", flush=True)
        if paso is None:
            tramo(arr, gol, 0.18)
            tramo(gol, arr, 0.35)
            continue
        tramo(esp, arr, 0.4)
        tramo(arr, gol, BAJAR)
        tramo(gol, gol, QUIETO)
        tramo(gol, arr, SUBIR)
        tramo(arr, esp, 0.4)
    if paso is None:
        tramo(espera, q0, 2.0)
    else:
        tramo(espera, paso, 1.0)
        tramo(paso, pecho, 1.0)
        tramo(pecho, q0, 1.5)
    for i in range(1001):
        enviar(q0, 1 - i / 1000)
    for _ in range(25):
        enviar(q0, 0.0)
    print("fin: peso 0", flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
