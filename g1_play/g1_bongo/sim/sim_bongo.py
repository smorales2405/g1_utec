#!/usr/bin/env python3
"""G1 .152 (manos de goma) en MuJoCo para el bongo: cuerpo fijo en Regular, brazos por rt/arm_sdk como el robot.

Lo que ve el codigo de control (el que correra en el PC2) es lo mismo que en el robot, por DDS:
  - escucha rt/arm_sdk (unitree_hg LowCmd_): cintura y brazos, motores 12..28, y el peso en motor_cmd[29].q;
  - publica rt/lowstate (unitree_hg LowState_) a 500 Hz: los 29 motores (las piernas, fijas en la postura medida),
    la IMU de la pelvis y mode_machine 5, el que publica el G1 real.
Solo cambian el dominio y la interfaz: aqui el dominio 1 en lo (como unitree_mujoco); en el robot, el 0 en eth1.

El robot (modelo/escena.xml, de generar_modelo.py): la pelvis fija al mundo y las piernas rigidas en la postura de
Regular medida en el .152, con los pies en el suelo. Solo se mueven la cintura y los brazos.

La locomocion de Unitree NO esta: en su lugar, un PD a la postura de Regular con las ganancias del teleop (cintura
kp 300, brazos 80, muñecas 40) mas el par de gravedad, de modo que con el peso en 0 el robot se queda quieto en la
postura medida. Con rt/arm_sdk, en cada motor de 12..28 y con w = motor_cmd[29].q recortado a [0, 1]:
        q_des = w q + (1 - w) q_loco     dq_des = w dq      kp, kd = w kp + (1 - w) kp_loco, ...
        tau   = kp (q_des - q) + kd (dq_des - dq) + w tau + (1 - w) par_gravedad
y el par se recorta al limite del motor (el del URDF). Es lo que se sabe de arm_sdk; como mezcla de verdad la
locomocion no se sabe. Si rt/arm_sdk deja de llegar, se mantiene el ultimo mensaje (el robot real: sin probar).

El bongo en su stand, delante del robot (modelo/escena.py): --distancia (x del eje del stand), --lateral, --altura
(junta del stand, 0 a 0.30 m), --inclinacion (grados, positivo hacia el robot, de -21 a 90) y --giro (grados, sobre
el suelo). Con --medido analisis/resultados/bongo_medido.json, donde se midio el bongo real con la camara.

Con --real, el brazo responde como el del G1 .152 (robot/tocar_bongo.py --etapa identificar, 2026-12-03): un retraso
de RETRASO_REAL s en rt/arm_sdk y AMORTIGUAMIENTO_REAL N m s/rad mas en cada junta de los brazos. Con eso la constante
de tiempo con kp 40, 80 y 120 sale 0.22, 0.11 y 0.07 s (medido: 0.17-0.28, 0.10-0.12 y 0.08-0.09 s).

Con contactos: los brazos chocan con el suelo, el bongo, el cuerpo y el otro brazo. Cada contacto nuevo de un brazo
se escribe en la terminal con su fuerza normal (los del bongo, por pieza: parche_grande, tambor_pequeno, ...), y al
final hay un resumen.

    python3 sim/sim_bongo.py [--sin-visor] [--segundos N] [--log sim.csv] [--escena modelo/escena.xml]
                             [--distancia 0.30] [--lateral 0] [--altura 0] [--inclinacion 0] [--giro 0]
                             [--medido analisis/resultados/bongo_medido.json]
                             [--dominio 1] [--iface lo] [--hz-estado 500]

Usa el python3 del sistema (mujoco 3.x + unitree_sdk2py). Se termina con Ctrl-C, cerrando el visor o con SIGTERM.
"""
import argparse, os, signal, sys, threading, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path.insert(0, BONGO)
sys.path.insert(0, os.path.join(BONGO, "modelo"))
import g1  # noqa: E402
import escena  # noqa: E402

ESCENA = os.path.join(BONGO, "modelo", "escena.xml")
JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]          # las 17 que se mueven, en el orden de rt/arm_sdk
Q_LOCO = g1.POSTURA_REGULAR[g1.ARM_SDK]
KP_LOCO = g1.KP_ARM_SDK[g1.ARM_SDK]
KD_LOCO = g1.KD_ARM_SDK[g1.ARM_SDK]
GRUPO_BRAZOS = 2 | 8                                   # contype de los brazos (generar_modelo.py)
AVISO_SIN_ARM_SDK_S = 0.5
RETRASO_REAL = 0.10                                    # s, de rt/arm_sdk al movimiento, en el robot
AMORTIGUAMIENTO_REAL = 6.0                             # N m s/rad, en las 14 juntas de los brazos


class ArmSdk:
    """El ultimo rt/arm_sdk, ya como arrays: lo llena el hilo de DDS."""

    def __init__(self):
        self.cerrojo = threading.Lock()
        self.cmd, self.peso, self.t, self.n = None, 0.0, None, 0

    def recibir(self, msg):
        c = msg.motor_cmd
        cmd = np.array([[c[i].q, c[i].dq, c[i].kp, c[i].kd, c[i].tau] for i in g1.ARM_SDK])
        with self.cerrojo:
            self.cmd, self.peso, self.t = cmd, float(c[g1.PESO].q), time.monotonic()
            self.n += 1

    def ultimo(self):
        with self.cerrojo:
            return self.cmd, self.peso, self.t, self.n


class Contactos:
    """Contactos de los brazos: avisa de cada par nuevo y lleva la fuerza maxima de cada uno."""

    def __init__(self, m):
        self.m = m
        self.activos, self.resumen = set(), {}
        self.f6 = np.zeros(6)
        self.mano = {m.body("left_rubber_hand").id: 0, m.body("right_rubber_hand").id: 1}
        # parches del bongo: geom -> sitio de su centro, para decir donde cae cada golpe
        self.parche = {m.geom(f"parche_{t}").id: m.site(f"centro_parche_{t}").id for t in ("grande", "pequeno")
                       if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"parche_{t}") >= 0}

    def nombre(self, g):
        b = self.m.geom_bodyid[g]
        return self.m.geom(g).name or (self.m.body(b).name if b else "world")   # el bongo: parche_grande, ...

    def revisar(self, d):
        """Devuelve la fuerza normal total sobre cada mano (izq, der) en N."""
        ahora, f_manos, punto = {}, np.zeros(2), {}
        for i in range(d.ncon):
            c = d.contact[i]
            if not ((self.m.geom_contype[c.geom1] | self.m.geom_contype[c.geom2]) & GRUPO_BRAZOS):
                continue
            mujoco.mj_contactForce(self.m, d, i, self.f6)
            par = tuple(sorted((self.nombre(c.geom1), self.nombre(c.geom2))))
            ahora[par] = ahora.get(par, 0.0) + self.f6[0]
            sitio = self.parche.get(c.geom1, self.parche.get(c.geom2))
            if sitio is not None:                      # en el marco del parche: x hacia el robot si esta inclinado
                rel = d.site_xmat[sitio].reshape(3, 3).T @ (c.pos - d.site_xpos[sitio])
                s, f0 = punto.get(par, (np.zeros(2), 0.0))
                punto[par] = (s + self.f6[0] * rel[:2], f0 + self.f6[0])
            for g in (c.geom1, c.geom2):
                lado = self.mano.get(self.m.geom_bodyid[g])
                if lado is not None:
                    f_manos[lado] += self.f6[0]
        for par, f in ahora.items():
            n, fmax = self.resumen.get(par, (0, 0.0))
            self.resumen[par] = (n + (par not in self.activos), max(fmax, f))
            if par not in self.activos:
                donde = ""
                if par in punto and punto[par][1] > 0:
                    xy = punto[par][0] / punto[par][1] * 1000
                    donde = f", a {np.hypot(*xy):.0f} mm del centro del parche ({xy[0]:+.0f}, {xy[1]:+.0f})"
                print(f"{d.time:8.3f} s  contacto: {par[0]} - {par[1]} ({f:.1f} N{donde})", flush=True)
        self.activos = set(ahora)
        return f_manos


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--escena", default=ESCENA, help="MJCF de la escena (por defecto modelo/escena.xml)")
    ap.add_argument("--distancia", type=float, help=f"x del eje del stand del bongo, m (por defecto {escena.DISTANCIA})")
    ap.add_argument("--lateral", type=float, help=f"y del eje del stand, m (por defecto {escena.LATERAL})")
    ap.add_argument("--altura", type=float, default=0.0,
                    help=f"junta de altura del stand, m, de {escena.LIMITE_ALTURA[0]} a {escena.LIMITE_ALTURA[1]}")
    ap.add_argument("--inclinacion", type=float, default=0.0,
                    help="inclinacion del bongo, grados: positivo hacia el robot, de "
                         f"{escena.LIMITE_INCLINACION[0]:.0f} a {escena.LIMITE_INCLINACION[1]:.0f}")
    ap.add_argument("--giro", type=float, default=0.0, help="giro del stand sobre el suelo, grados")
    ap.add_argument("--medido", help="bongo_medido.json de analisis/medir_bongo.py: el bongo donde se midio "
                                     "(sustituye a --distancia, --lateral, --altura, --inclinacion y --giro)")
    ap.add_argument("--real", action="store_true", help="el brazo como el del robot: retraso y amortiguamiento medidos")
    ap.add_argument("--sin-visor", action="store_true", help="sin la ventana de MuJoCo")
    ap.add_argument("--segundos", type=float, default=0, help="terminar tras N s simulados (0 = hasta Ctrl-C)")
    ap.add_argument("--log", help="CSV a 100 Hz: peso, q, q_des y par de los 17 motores, fuerza y posicion de manos")
    ap.add_argument("--dominio", type=int, default=1, help="dominio DDS (1 = simulador, como unitree_mujoco)")
    ap.add_argument("--iface", default="lo", help="interfaz de red de DDS")
    ap.add_argument("--hz-estado", type=float, default=500, help="frecuencia de rt/lowstate")
    a = ap.parse_args()

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_

    if a.medido:
        import json
        c = json.load(open(a.medido))["colocacion"]
        a.distancia, a.lateral, a.inclinacion, a.giro = c["distancia"], c["lateral"], c["inclinacion"], c["giro"]
        a.altura = max(0.0, c["altura"])
    m = escena.cargar(a.distancia, a.lateral, a.altura, a.inclinacion, giro=a.giro, escena=a.escena)
    d = mujoco.MjData(m)                                # qpos0 = postura de Regular (ref de las juntas)
    qadr = np.array([m.joint(n).qposadr[0] for n in JUNTAS])
    vadr = np.array([m.joint(n).dofadr[0] for n in JUNTAS])
    act = np.array([m.actuator(n[:-len("_joint")]).id for n in JUNTAS])
    lim = m.actuator_ctrlrange[act, 1]
    sitio = [m.site("mano_izq").id, m.site("mano_der").id]
    pelvis = m.body("pelvis").id
    mujoco.mj_forward(m, d)
    assert np.allclose(d.qpos[qadr], Q_LOCO, atol=1e-6), "el modelo no arranca en la postura de Regular"

    retraso = 0.0
    if a.real:
        brazos = [k for k, n in enumerate(JUNTAS) if not n.startswith("waist")]
        m.dof_damping[vadr[brazos]] += AMORTIGUAMIENTO_REAL
        retraso = RETRASO_REAL
        print(f"--real: retraso {retraso:.2f} s en rt/arm_sdk y {AMORTIGUAMIENTO_REAL:.0f} N m s/rad mas en los brazos")
    pendientes = []                                    # (tiempo simulado en que se aplica, cmd, peso)
    ChannelFactoryInitialize(a.dominio, a.iface)
    arm_sdk = ArmSdk()
    sub = ChannelSubscriber("rt/arm_sdk", LowCmd_)
    sub.Init(arm_sdk.recibir, 10)
    pub = ChannelPublisher("rt/lowstate", LowState_)
    pub.Init()
    estado = unitree_hg_msg_dds__LowState_()
    estado.mode_machine = g1.MODE_MACHINE_REAL
    estado.imu_state.quaternion = [float(x) for x in d.xquat[pelvis]]
    estado.imu_state.rpy = [float(x) for x in g1.RPY_REGULAR]
    estado.imu_state.accelerometer = [float(x) for x in d.xmat[pelvis].reshape(3, 3).T @ -m.opt.gravity]
    for i in g1.PIERNAS:
        estado.motor_state[i].q = float(g1.POSTURA_REGULAR[i])
    cada_estado = max(1, round(1.0 / (a.hz_estado * m.opt.timestep)))

    contactos = Contactos(m)
    log = open(a.log, "w") if a.log else None
    if log:
        cortos = [n[:-len("_joint")] for n in JUNTAS]
        log.write("t,peso,edad_arm_sdk," + ",".join(f"q_{n}" for n in cortos) + ","
                  + ",".join(f"qdes_{n}" for n in cortos) + "," + ",".join(f"tau_{n}" for n in cortos)
                  + ",f_mano_izq,f_mano_der,x_mano_izq,y_mano_izq,z_mano_izq,x_mano_der,y_mano_der,z_mano_der\n")

    visor = None
    if not a.sin_visor:
        from mujoco import viewer
        visor = viewer.launch_passive(m, d)
        visor.cam.lookat[:] = (0.25, 0, 0.75)
        visor.cam.distance, visor.cam.azimuth, visor.cam.elevation = 2.2, 200, -15
    print(f"sim G1 bongo: {m.nu} motores (cintura y brazos), {m.body_subtreemass[m.body('pelvis').id]:.2f} kg, cuerpo fijo en Regular. "
          f"DDS dominio {a.dominio} en {a.iface}: rt/arm_sdk -> cintura y brazos; rt/lowstate a "
          f"{1.0 / (cada_estado * m.opt.timestep):.0f} Hz", flush=True)
    print(f"bongo: stand en x = {m.body('bongo_base').pos[0]:.3f}, y = {m.body('bongo_base').pos[1]:+.3f} m, altura "
          f"{a.altura:.3f} m, inclinacion {a.inclinacion:+.0f} grados; {escena.describir(m, d)}", flush=True)

    def terminar(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminar)
    signal.signal(signal.SIGINT, terminar)

    paso, t0, n_visto, sin_aviso, f_manos = 0, time.monotonic(), 0, False, np.zeros(2)
    q_des = Q_LOCO.copy()
    try:
        while not a.segundos or d.time < a.segundos:
            q, dq = d.qpos[qadr], d.qvel[vadr]
            grav = d.qfrc_bias[vadr]                     # gravedad (y Coriolis) del paso anterior
            cmd, peso, t_msg, n = arm_sdk.ultimo()
            if retraso and cmd is not None:            # se aplica el mensaje de hace RETRASO_REAL s
                if n != n_visto:
                    pendientes.append((d.time + retraso, cmd, peso))
                while len(pendientes) > 1 and pendientes[1][0] <= d.time:
                    pendientes.pop(0)
                if pendientes[0][0] <= d.time:
                    _, cmd, peso = pendientes[0]
                else:
                    cmd = None
            if cmd is None:
                w, edad = 0.0, -1.0
                q_des, dq_des, kp, kd, tau = Q_LOCO, 0.0, KP_LOCO, KD_LOCO, grav
            else:
                w, edad = float(np.clip(peso, 0.0, 1.0)), time.monotonic() - t_msg
                q_des = w * cmd[:, 0] + (1 - w) * Q_LOCO
                dq_des = w * cmd[:, 1]
                kp = w * cmd[:, 2] + (1 - w) * KP_LOCO
                kd = w * cmd[:, 3] + (1 - w) * KD_LOCO
                tau = w * cmd[:, 4] + (1 - w) * grav
                if n_visto == 0:
                    print(f"{d.time:8.3f} s  rt/arm_sdk: llega (peso {peso:.2f})", flush=True)
                if edad > AVISO_SIN_ARM_SDK_S and not sin_aviso:
                    print(f"{d.time:8.3f} s  rt/arm_sdk: " + (
                        f"AVISO: nada desde hace {edad:.1f} s con el peso en {w:.2f}; se mantiene el ultimo mensaje"
                        if w > 0 else "ya no llega (peso 0: manda la locomocion)"), flush=True)
                    sin_aviso = True
                elif edad < AVISO_SIN_ARM_SDK_S and sin_aviso:
                    print(f"{d.time:8.3f} s  rt/arm_sdk: vuelve a llegar (peso {peso:.2f})", flush=True)
                    sin_aviso = False
                n_visto = n
            d.ctrl[act] = np.clip(kp * (q_des - q) + kd * (dq_des - dq) + tau, -lim, lim)
            mujoco.mj_step(m, d)
            paso += 1

            if paso % cada_estado == 0:
                ms = estado.motor_state
                for k, i in enumerate(g1.ARM_SDK):
                    ms[i].q = float(d.qpos[qadr[k]])
                    ms[i].dq = float(d.qvel[vadr[k]])
                    ms[i].tau_est = float(d.actuator_force[act[k]])
                estado.tick = paso
                pub.Write(estado)
            if paso % 10 == 0:
                f_manos = contactos.revisar(d)
                if log:
                    log.write(f"{d.time:.3f},{w:.4f},{edad:.3f}," + ",".join(f"{x:.5f}" for x in d.qpos[qadr]) + ","
                              + ",".join(f"{x:.5f}" for x in np.broadcast_to(q_des, (17,))) + ","
                              + ",".join(f"{x:.3f}" for x in d.actuator_force[act]) + ","
                              + f"{f_manos[0]:.2f},{f_manos[1]:.2f},"
                              + ",".join(f"{x:.4f}" for s in sitio for x in d.site_xpos[s]) + "\n")
            if visor is not None and paso % 16 == 0:
                if not visor.is_running():
                    break
                visor.sync()
            espera = t0 + d.time - time.monotonic()
            if espera > 0:
                time.sleep(espera)
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
        retraso = time.monotonic() - t0 - d.time
        print(f"sim: {d.time:.1f} s simulados, {retraso:+.2f} s de retraso sobre el tiempo real; "
              f"{arm_sdk.n} mensajes de rt/arm_sdk", flush=True)
        if contactos.resumen:
            print("contactos de los brazos (veces, fuerza normal maxima):")
            for par, (n, fmax) in sorted(contactos.resumen.items()):
                print(f"  {par[0]} - {par[1]}: {n}, {fmax:.1f} N")
        sys.stdout.flush()
        if visor is not None:
            visor.close()
        os._exit(0)   # sin esperar a que cyclonedds cierre sus hilos


if __name__ == "__main__":
    main()
