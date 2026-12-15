#!/usr/bin/env python3
"""El G1 .152 toca el bongo con la politica de piernas: los brazos por rt/arm_reference (deploy.py --arms none
--arm_input), con las posturas de analisis/plan_bongo.py --cuerpo. Por defecto, SOLO el simulador (sim/sim_politica.py).

Las etapas y la vuelta segura son las de robot/tocar_bongo.py (espera, toques, golpes, ritmo, identificar; ver alli). Cambia
el mensaje y como se entra y se sale:
  - rt/arm_reference (unitree_hg LowCmd_, el arm_reference.py del paquete de la politica): motor_cmd[i].q = posicion
    deseada y mode = 1 en los 17 motores de la cintura y los brazos (12 a 28); kp / kd de los brazos (15 a 28) como
    --kp / --kd veces los del entrenamiento (0 en el mensaje = los del entrenamiento: kp 60 hombros, 40 codo, 20
    muñecas; kd 1.5 / 1 / 0.5). Sin par: deploy.py suma la compensacion de gravedad. Se publica a HZ;
  - deploy.py lee a 50 Hz, limita cada junta a 3 rad/s y a sus limites, y entra con una transicion de 1 s desde su
    pose de reposo: aqui la entrada es la pose de reposo de la politica (inicio_politica del plan) durante ENTRADA_S;
  - salida: por el camino de ida hasta la pose de reposo, ahi SALIDA_S, y se deja de publicar (deploy.py se queda en
    su reposo: no se mueve nada);
  - si este programa deja de publicar 0.25 s (se cae), deploy.py lleva los brazos a su reposo EN LINEA RECTA: desde
    los parches, las manos pasan por ellos (aceptado: opcion a, 2026-12-04). Con una segunda señal durante la vuelta,
    se deja de publicar a proposito (lo mismo).

Comprobaciones antes de publicar (con --comprobar, solo esto): deploy.py corriendo con --arm_input y --arms none
(pgrep, en esta maquina), rt/lowcmd a ~50 Hz (deploy.py), nadie publicando en rt/arm_reference, los brazos cerca de la
pose de reposo, la pelvis a menos de 8 grados de la vertical; con --robot, ademas, robot.conf de este robot (MAC) con
MANOS=goma y el registro de deploy.py en "Policies running" (la politica activa, no colgado en la grua).

    python3 robot/tocar_bongo_politica.py --etapa espera --plan <plan --cuerpo> [--lento 1.5] [--kp 1 --kd 1]
En el PC2 (~/utec/bongo, con tocar_bongo.py, g1.py y el plan al lado):
    ~/utec/teleoperacion/env_tv/bin/python tocar_bongo_politica.py --robot --etapa espera --plan plan_politica.json
ANTES, en el robot: de pie con la politica (./lanzar.sh brazos, start, grua, A, cuerda floja), en el arnes, alguien
con el mando ([select]: amortiguado; de pie, el robot cae al arnes), nadie cerca de los brazos, el bongo donde se midio.
"""
import argparse, collections, glob, json, os, subprocess, sys, time
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.dirname(AQUI)]
import g1                      # noqa: E402
import tocar_bongo as TB       # noqa: E402
from tocar_bongo import aviso  # noqa: E402

HZ = 100.0                     # deploy.py lee a 50 Hz
ENTRADA_S = 1.5                # deploy.py mezcla la consigna externa en 1 s
SALIDA_S = 0.5
INCLINACION_MAX = np.radians(8.0)
# ritmo: deploy.py solo mantiene el rumbo caminando; de pie, en la simulacion la pelvis giro 11 grados en una cancion de
# 126 s (los pies de su modelo, 4 esferas sin friccion de giro, resbalan con los golpes; en el robot, 0,2-0,4 grados en
# 10 golpes). Se registra el giro y, si pasa de GIRO_VUELTA, se vuelve. Con --compensar-giro la cintura gira lo contrario
# (yaw = -giro desde el primer golpe), pero en la simulacion el giro de la pelvis se duplico (20 grados): no por defecto
GIRO_COMPENSA_MAX = np.radians(15.0)        # como mucho
GIRO_TAU = 1.0                              # s: filtro (los golpes balancean la pelvis)
GIRO_VUELTA = np.radians(20.0)              # si la pelvis gira mas que esto, se vuelve
TEMP_VUELTA = 75                            # C: si un motor de los brazos pasa de esto, se vuelve (en reposo, tras
                                            # una tarde de pruebas, el mas caliente estaba a 60)
PAQUETE_ROBOT = os.path.expanduser("~/utec/g1_split_goma_*")
# ganancias del entrenamiento de un brazo (hombro pitch, roll, yaw, codo, muñeca roll, pitch, yaw): las de deploy.py
KP_ENTRENO = np.array([60.0, 60.0, 60.0, 40.0, 20.0, 20.0, 20.0])
KD_ENTRENO = np.array([1.5, 1.5, 1.5, 1.0, 0.5, 0.5, 0.5])
RANGO_KP, RANGO_KD = (0.25, 3.0), (0.2, 4.0)        # lo que acepta deploy.py (veces las del entrenamiento)


class EstadoPolitica(TB.Estado):
    """Ademas la orientacion de la pelvis (IMU) y la temperatura de los motores, del ultimo mensaje, al pedirlas."""

    @property
    def rpy(self):
        with self.cerrojo:
            m = self.msg
        if m is None:
            return None
        w, x, y, z = m.imu_state.quaternion              # el simulador no llena imu_state.rpy
        return np.array([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                         np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0)),
                         np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])

    @property
    def temp(self):
        with self.cerrojo:
            m = self.msg
        return None if m is None else np.array([np.max(m.motor_state[i].temperature) for i in range(g1.N_MOTORES)])


class BongoPolitica(TB.Bongo):
    KPS_IDENTIFICAR = (1.0, 2.0, 3.0)                 # veces el kp del entrenamiento, en hombros y codos
    PREFIJO_REGISTRO = "tocar_bongo_politica"
    GOLPE = dict(TB.GOLPE, forma="acelera", asentar=0.25)
    """La mano llega al parche a su velocidad maxima (--golpe-suave: como en tocar_bongo.py, que frena al final) y,
    despues de cambiar de punto, espera 0.25 s (x --lento) en la alzada: con el retraso del brazo real (0.11 s), si no,
    el golpe empieza con la mano aun moviendose y llega flojo (en la simulacion, a 0.03-0.18 m/s)."""

    def __init__(self, a, plan):                      # sin TB.Bongo.__init__: ni rt/arm_sdk ni Pinocchio
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        self.a, self.plan, self.hz = a, plan, HZ
        self.iface = TB.comprobar_robot_conf() if a.robot else "lo"
        ChannelFactoryInitialize(0 if a.robot else 1, self.iface)
        self.estado = EstadoPolitica()
        self.sub = ChannelSubscriber("rt/lowstate", LowState_)
        # sin cola: con la del SDK (10), si este hilo se atrasa, se descartan los mensajes NUEVOS y se procesan los viejos
        # (2026-12-10: rt/lowcmd llegaba ~245 ms tarde y se contaban 20-34/s de 50; deploy.py nuevo hace lo mismo)
        self.sub.Init(self.estado.recibir)
        self.n_ref, self.n_cmd = [0], [0]
        self.sub_ref = ChannelSubscriber("rt/arm_reference", LowCmd_)      # para ver si publica alguien mas
        self.sub_ref.Init(lambda m: self.n_ref.__setitem__(0, self.n_ref[0] + 1))
        self.sub_cmd = ChannelSubscriber("rt/lowcmd", LowCmd_)             # deploy.py
        self.cmd_q = np.full(len(g1.ARM_SDK), np.nan)   # lo ultimo que deploy.py mando a la cintura y los brazos
        self._cola_sim = collections.deque()
        self.sub_cmd.Init(self._on_cmd)
        self._LowCmd, self._ChannelPublisher = LowCmd_, ChannelPublisher
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.parar, self.volviendo, self.urgente = False, False, False
        self.golpeando = False
        self.q_des = self.q_des_antes = None
        self.historia = []
        self.fase = "inicio"
        self.registro, self._t_reg, self._fuera = [], 0.0, None
        self.dt_registro = 1.0 / a.registro_hz
        self.peso = 0.0                                # aqui: 1 mientras se publica (para el registro)
        self.publicando = False
        self.kp_factor, self.kd_factor = a.kp, a.kd
        self.giro_ref, self.giro, self.giro_comp, self.giro_max = None, 0.0, 0.0, 0.0
        self.temp_max = None

    def _on_cmd(self, m):
        """rt/lowcmd de deploy.py: se cuenta y se guarda su consigna de cintura y brazos (para el registro: lo que
        tarda deploy.py en recoger rt/arm_reference y lo que tarda el motor en seguir su orden, por separado)."""
        self.n_cmd[0] += 1
        self.cmd_q = np.array([m.motor_cmd[i].q for i in g1.ARM_SDK])

    # --- comprobaciones ---
    def preparar(self):
        t0 = time.monotonic()
        while self.estado.ultimo()[0] is None:
            if time.monotonic() - t0 > 3.0:
                sys.exit(f"no llega rt/lowstate (dominio {0 if self.a.robot else 1}, {self.iface})")
            time.sleep(0.05)
        if self.plan.get("interfaz") != "arm_reference" or self.plan.get("inicio_politica") is None:
            sys.exit("el plan no es para la politica: hazlo con analisis/plan_bongo.py --cuerpo")
        if list(self.plan["juntas"]) != TB.JUNTAS:
            sys.exit("el plan no tiene las juntas de la cintura y los brazos en el orden de g1.py")
        comprobar_deploy(self.a.robot)
        t0 = time.monotonic()                          # el suscriptor tarda en encontrar a deploy.py (DDS): hasta
        while self.n_cmd[0] == 0 and time.monotonic() - t0 < 4.0:    # el primer mensaje no se cuenta (2026-12-08:
            time.sleep(0.05)                           # contando desde el principio salian 12-34 Hz; de verdad, 50)
        time.sleep(0.5)
        n0r, n0c = self.n_ref[0], self.n_cmd[0]
        time.sleep(2.0)
        if self.n_ref[0] - n0r:
            sys.exit(f"alguien mas publica en rt/arm_reference ({self.n_ref[0] - n0r} mensajes en 2 s): la pagina de "
                     "control del simulador, el ejemplo u otro programa. Paralo antes.")
        # deploy.py publica a 50 Hz (un suscriptor aparte cuenta 50), pero en este proceso, con rt/lowstate a 500 Hz, se
        # cuentan 12-34: solo se comprueba que este publicando (sus pasos lentos los avisa su registro)
        hz_cmd = (self.n_cmd[0] - n0c) / 2.0
        if hz_cmd < 5:
            sys.exit(f"rt/lowcmd a {hz_cmd:.0f} Hz: deploy.py no esta mandando al robot (esperaba ~50)")
        aviso(f"rt/lowcmd: {hz_cmd:.0f} mensajes por segundo contados aqui (deploy.py publica); nadie en "
              "rt/arm_reference")
        q, _, _, _ = self.estado.ultimo()
        rpy = self.estado.rpy
        if np.abs(rpy[:2]).max() > INCLINACION_MAX:
            sys.exit(f"la pelvis esta inclinada {np.degrees(rpy[:2]).round(1)} grados: el robot no esta de pie")
        self.inicio = np.array(self.plan["inicio_politica"])
        d = np.abs(q[g1.ARM_SDK] - self.inicio)[TB.BRAZOS]
        if d.max() > TB.LIMITE_INICIO:
            k = int(d.argmax()) + 3
            sys.exit(f"los brazos no estan en la pose de reposo de la politica: {TB.JUNTAS[k]} a "
                     f"{np.degrees(d.max()):.0f} grados (como mucho {np.degrees(TB.LIMITE_INICIO):.0f})")
        aviso(f"brazos a {np.degrees(d.max()):.1f} grados como mucho de la pose de reposo; pelvis roll / pitch "
              f"{np.degrees(rpy[:2]).round(2)} grados; cintura {np.degrees(q[12:15]).round(2)}")
        if self.a.comprobar:
            return False
        for i in range(g1.N_MOTORES):
            c = self.msg.motor_cmd[i]
            c.mode, c.q, c.dq, c.kp, c.kd, c.tau = 0, 0.0, 0.0, 0.0, 0.0, 0.0
        for i in g1.ARM_SDK:
            self.msg.motor_cmd[i].mode = 1
        self.poner_kp(self.kp_factor)
        self.pub = self._ChannelPublisher("rt/arm_reference", self._LowCmd)
        self.pub.Init()
        self.q_des = self.inicio.copy()
        self.t_sig = time.monotonic()
        return True

    # --- publicar ---
    def poner_kp(self, kp):
        """kp de hombros y codos (veces el del entrenamiento; None: --kp); muñecas a --kp, kd a --kd. 1 = 0 en el
        mensaje (deploy.py usa los del entrenamiento)."""
        kp = self.kp_factor if kp is None else kp
        for lado in (g1.BRAZO_IZQ, g1.BRAZO_DER):
            for k, i in enumerate(lado):
                fkp = kp if k < 4 else self.kp_factor
                self.msg.motor_cmd[i].kp = 0.0 if fkp == 1.0 else float(fkp * KP_ENTRENO[k])
                self.msg.motor_cmd[i].kd = 0.0 if self.kd_factor == 1.0 else float(self.kd_factor * KD_ENTRENO[k])

    def enviar(self):
        q29, tau29, t_est, _ = self.estado.ultimo()
        ahora = time.monotonic()
        qm = q29[g1.ARM_SDK]
        if not self.volviendo:
            if self.parar:
                raise TB.Vuelta("señal")
            if ahora - t_est > TB.SIN_ESTADO_S:
                raise TB.Vuelta(f"no llega rt/lowstate desde hace {ahora - t_est:.2f} s")
            referencia = self.q_des
            if self.golpeando:
                self.historia.append((ahora, self.q_des.copy()))
                while len(self.historia) > 1 and self.historia[1][0] <= ahora - TB.RETRASO_BRAZO:
                    self.historia.pop(0)
                referencia = self.historia[0][1]
            err = np.abs(qm - referencia)[TB.BRAZOS]
            if err.max() > TB.LIMITE_SEGUIMIENTO and self.peso > 0.99:
                self._fuera = self._fuera or ahora
                if ahora - self._fuera > TB.T_SEGUIMIENTO:
                    raise TB.Vuelta(f"{TB.JUNTAS[int(err.argmax()) + 3]} a {np.degrees(err.max()):.0f} grados de su "
                                    "consigna")
            else:
                self._fuera = None
        elif self.urgente:
            raise TB.Urgente()
        temp = self.estado.temp
        if temp is not None:
            tb = temp[15:29]                            # los brazos
            self.temp_max = tb if self.temp_max is None else np.maximum(self.temp_max, tb)
            if tb.max() > self.a.temp_max and not self.volviendo:
                raise TB.Vuelta(f"{g1.MOTORES[15 + int(tb.argmax())]} a {tb.max():.0f} C")
        q = self.q_des.copy()
        rpy = self.estado.rpy
        if self.golpeando and self.giro_ref is None and rpy is not None:   # el primer golpe del ritmo
            self.giro_ref = rpy[2]
        if self.giro_ref is not None:                   # compensar el giro de la pelvis con la cintura
            self.giro = float(np.angle(np.exp(1j * (rpy[2] - self.giro_ref))))
            self.giro_max = max(self.giro_max, abs(self.giro))
            if abs(self.giro) > GIRO_VUELTA and not self.volviendo:
                raise TB.Vuelta(f"la pelvis giro {np.degrees(self.giro):+.0f} grados")
            objetivo = 0.0 if (self.fase == "salida" or not self.a.compensar_giro) else \
                -float(np.clip(self.giro, -GIRO_COMPENSA_MAX, GIRO_COMPENSA_MAX))
            self.giro_comp += (objetivo - self.giro_comp) * min(1.0, 1.0 / (self.hz * GIRO_TAU))
            q[0] += self.giro_comp
        golpe = self.golpeando and not self.volviendo
        if golpe and self.a.adelanto > 0 and self.q_des_antes is not None:
            q[TB.BRAZOS] += self.a.adelanto * (self.q_des[TB.BRAZOS] - self.q_des_antes[TB.BRAZOS]) * self.hz
        self.q_des_antes = self.q_des.copy()
        if self.peso > 0.99:                       # en cada brazo, la consigna como mucho a MAX_ERROR de la medida
            q = TB.limitar(q, qm, self.a.max_error if golpe else TB.MAX_ERROR)
        if not self.a.robot and self.a.retraso_sim > 0:    # simulacion: el retraso de deploy.py en el robot
            self._cola_sim.append((time.monotonic(), q.copy()))
            while len(self._cola_sim) > 1 and self._cola_sim[1][0] <= time.monotonic() - self.a.retraso_sim / 1000:
                self._cola_sim.popleft()
            q = self._cola_sim[0][1]
        for k, i in enumerate(g1.ARM_SDK):
            self.msg.motor_cmd[i].q = float(q[k])
        self.pub.Write(self.msg)
        self.publicando = True
        if ahora - self._t_reg >= self.dt_registro - 1e-4:
            self._t_reg = ahora
            self.registro.append((ahora, self.fase, self.peso, self.q_des.copy(), qm.copy(), tau29[g1.ARM_SDK].copy(),
                                  q29[g1.PIERNAS].copy(), self.giro, self.giro_comp, self.cmd_q.copy()))
        self.t_sig += 1.0 / self.hz
        time.sleep(max(0.0, self.t_sig - time.monotonic()))
        if time.monotonic() - self.t_sig > 0.1:
            self.t_sig = time.monotonic()

    def entrar(self):
        aviso(f"rt/arm_reference: la pose de reposo de la politica {ENTRADA_S:.1f} s (deploy.py la mezcla en 1 s); "
              f"kp x{self.kp_factor:g}, kd x{self.kd_factor:g} los del entrenamiento")
        self.fase = "entrada"
        self.quieto(ENTRADA_S)
        self.peso = 1.0

    def salir(self):
        aviso(f"en la pose de reposo: {SALIDA_S:.1f} s y se deja de publicar (deploy.py se queda en su reposo)")
        if self.temp_max is not None:
            aviso(f"temperatura maxima de los brazos: {self.temp_max.max():.0f} C "
                  f"({g1.MOTORES[15 + int(self.temp_max.argmax())]}); se vuelve a {self.a.temp_max:g} C")
        if self.giro_ref is not None:
            aviso(f"giro de la pelvis desde el primer golpe: como mucho {np.degrees(self.giro_max):.1f} grados; al acabar "
                  f"{np.degrees(self.giro):+.1f}, la cintura compensaba {np.degrees(self.giro_comp):+.1f}")
        self.fase = "salida"
        self.quieto(SALIDA_S if abs(self.giro_comp) < np.radians(1.0) else max(SALIDA_S, 4 * GIRO_TAU))
        self.peso = 0.0

    def informe_comprobar(self):
        aviso("comprobaciones bien; no se publico nada")

    def guardar(self):
        """Como tocar_bongo.py, y al final de cada fila las 12 juntas de las piernas (med_<pierna>): con ellas,
        analisis/cuerpo_politica.py saca la postura del cuerpo (reposo y espera); despues, en el ritmo, el giro de la
        pelvis desde el primer golpe y lo que la cintura lo compensa (rad)."""
        os.makedirs(os.path.join(AQUI, "logs"), exist_ok=True)
        ruta = os.path.join(AQUI, "logs", time.strftime(f"{self.PREFIJO_REGISTRO}_{self.a.etapa}_%Y%m%d_%H%M%S.csv"))
        piernas = [g1.MOTORES[i] for i in g1.PIERNAS]
        with open(ruta, "w") as f:
            f.write("t,fase,peso," + ",".join(f"{p}_{n}" for p in ("des", "med", "tau") for n in TB.JUNTAS) + ","
                    + ",".join(f"med_{n}" for n in piernas) + ",giro_pelvis,giro_cintura,"
                    + ",".join(f"cmd_{n}" for n in TB.JUNTAS) + "\n")
            t0 = self.registro[0][0] if self.registro else 0.0
            for t, fase, w, qd, qm, tau, qp, gp, gc, qc in self.registro:
                f.write(f"{t - t0:.3f},{fase},{w:.4f},"
                        + ",".join(f"{x:.5f}" for x in np.r_[qd, qm, tau, qp, gp, gc, qc]) + "\n")
        err = [np.degrees(np.abs(qm - qd)[TB.BRAZOS].max()) for _, _, w, qd, qm, *_ in self.registro if w > 0.99]
        aviso(f"registro: {ruta}" + (f"; mayor error de seguimiento {max(err):.1f} grados" if err else ""))

    def soltar_ya(self):
        aviso("URGENTE: se deja de publicar; deploy.py lleva los brazos a su reposo en linea recta")
        self.urgente, self.volviendo, self.peso = False, True, 0.0


def comprobar_deploy(robot):
    """deploy.py corriendo en esta maquina con --arm_input y --arms none; en el robot, ademas, su registro en
    'Policies running' (la politica activa)."""
    try:
        lineas = subprocess.run(["pgrep", "-af", r"[d]eploy\.py"], capture_output=True, text=True).stdout.splitlines()
    except FileNotFoundError:
        sys.exit("no hay pgrep: no puedo comprobar deploy.py")
    lineas = [l for l in lineas if "deploy.py" in l and "pgrep" not in l]
    if len(lineas) != 1:
        sys.exit(f"deploy.py: {len(lineas)} procesos (tiene que haber uno): " + " | ".join(lineas))
    args = lineas[0].split()
    if "--arm_input" not in args or "--arms" not in args or args[args.index("--arms") + 1] != "none":
        sys.exit(f"deploy.py no esta con --arm_input --arms none (lanzar.sh brazos): {lineas[0]}")
    if "--palm_mass" in args:                      # el paquete de la pandereta (.151) pasa 0 0.4: aqui no hay pandereta
        masas = args[args.index("--palm_mass") + 1:args.index("--palm_mass") + 3]
        if any(abs(float(x)) > 1e-6 for x in masas):
            sys.exit(f"deploy.py con --palm_mass {' '.join(masas)}: en el .152 (manos de goma, sin pandereta) tiene que ser "
                     "0 0 (./lanzar.sh brazos de g1_split_bongo152_*)")
    camino = next(a for a in args if a.endswith("deploy.py"))
    aviso(f"deploy.py: {' '.join(args[args.index(camino):])}")
    if not robot:
        return
    # el paquete de la politica es el del deploy.py que corre (<paquete>/scripts/sim2real/deploy.py): el de la goma
    # (g1_split_goma_*) o, desde 2026-12-10, g1_split_bongo152_* (piernas legsimp10000)
    paquete = os.path.dirname(os.path.dirname(os.path.dirname(camino))) if os.path.isabs(camino) else PAQUETE_ROBOT
    registros = sorted(glob.glob(os.path.join(paquete, "logs", "*.log")), key=os.path.getmtime)
    if not registros:
        sys.exit(f"no encuentro el registro de deploy.py en {paquete}/logs")
    texto = open(registros[-1]).read()
    corriendo = texto.rfind("Policies running")
    # parado despues de la politica: el paquete viejo dice "Damping mode. Exit." o "...: stopping."; el nuevo vuelve a
    # "Damping (as in debug mode)" (L2+B) o "Zero torque" y su limite de inclinacion termina en ": damping."
    parado = max(texto.rfind(m) for m in ("Damping mode", ": stopping.", "Tilt limit", "Damping (as in debug mode)",
                                          "Zero torque"))
    if corriendo < 0 or parado > corriendo:
        sys.exit(f"{registros[-1]}: la politica no esta activa (falta 'Policies running' o se detuvo despues)")
    aviso(f"registro de deploy.py: {os.path.basename(registros[-1])}, politica activa")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--etapa", choices=("espera", "toques", "golpes", "ritmo", "identificar"), required=True)
    ap.add_argument("--robot", action="store_true", help="el G1 real (dominio 0, IFACE de robot.conf), no el simulador")
    ap.add_argument("--plan", required=True, help="plan de analisis/plan_bongo.py --cuerpo")
    ap.add_argument("--comprobar", action="store_true", help="solo las comprobaciones: no publica nada")
    ap.add_argument("--lento", type=float, default=1.0, help="multiplica las duraciones (>= 1: mas despacio)")
    ap.add_argument("--quieto", type=float, default=10.0, help="espera: s con las manos sobre los parches")
    ap.add_argument("--pausa", type=float, default=1.0, help="toques: s con las puntas en el parche")
    ap.add_argument("--golpes", type=int, default=8)
    ap.add_argument("--tempo", type=float, default=1.0, help="golpes: golpes por segundo, como mucho")
    ap.add_argument("--periodo", type=float, default=0.5, help="ritmo: s entre un golpe y el siguiente")
    ap.add_argument("--patron", help="ritmo: G (derecha, parche grande) y P (izquierda, pequeño), p. ej. GGGG; por "
                    "defecto --golpes alternando desde G")
    ap.add_argument("--punto", choices=("centro", "borde"), default="centro", help="ritmo: donde golpean las dos manos")
    ap.add_argument("--partitura", help="ritmo: JSON con los golpes (robots.unitree_g1_bongo: time_s, hand, action)")
    ap.add_argument("--desde", type=float, default=0.0, help="ritmo con --partitura: s de la partitura desde")
    ap.add_argument("--hasta", type=float, default=None, help="ritmo con --partitura: s de la partitura hasta")
    ap.add_argument("--dinamica", action="store_true", help="ritmo con --partitura: cada golpe baja en --bajar / "
                    "velocity (mas lento, mas suave)")
    ap.add_argument("--martillo", action="store_true", help="ritmo con --partitura: las manos en los dos tambores, con "
                    "las posturas del plan de analisis/martillo.py")
    ap.add_argument("--retraso-sim", type=float, default=0.0, help="solo en la simulacion: ms que se retrasa la consigna "
                    "de los brazos antes de publicarla (en el robot, deploy.py la aplica ~90 ms mas tarde que en la "
                    "simulacion: 2026-12-10, piernas legsimp10000)")
    ap.add_argument("--estirar", type=float, default=1.0, help="ritmo con --partitura: los tiempos de la partitura por "
                    "este factor (2: a la mitad de tempo; los golpes son los mismos)")
    ap.add_argument("--solo-alzadas", type=float, default=0.0, help="ritmo: ir a las alzadas del primer golpe de cada "
                    "mano, quedarse tantos s sin golpear y volver")
    ap.add_argument("--esperar-inicio", metavar="ARCHIVO", help="ritmo: en las alzadas, antes del primer golpe, quietas "
                    "hasta que exista ARCHIVO (version.sh lo crea al pulsar Enter en la laptop); lo borra al empezar")
    ap.add_argument("--esperar-max", type=float, default=TB.ESPERAR_INICIO_MAX, help="s: con --esperar-inicio, como "
                    "mucho esto en las alzadas; si no aparece el archivo, vuelta sin golpear")
    ap.add_argument("--descanso", type=float, default=TB.RITMO_DESCANSO, help="ritmo: s minimos quieta en la alzada "
                    "entre dos golpes de la misma mano")
    ap.add_argument("--dinamica-exp", type=float, default=1.0, help="con --dinamica: la bajada es --bajar / "
                    "velocity^esto (mas de 1: mas diferencia entre golpes suaves y fuertes)")
    ap.add_argument("--temp-max", type=float, default=TEMP_VUELTA, help="C: si un motor de los brazos pasa de esto, "
                    "se vuelve (2026-12-04: el hombro izquierdo leia 72 C sin estar caliente al tacto)")
    ap.add_argument("--compensar-giro", action="store_true", help="ritmo: girar la cintura para compensar el giro de "
                    "la pelvis (en la simulacion, el giro de la pelvis se duplico)")
    ap.add_argument("--subida", choices=("suave", "rebote"), default="suave", help="ritmo: la subida de cada golpe empieza "
                    "despacio (suave) o deprisa (rebote: la mano deja antes el parche, para que resuene)")
    ap.add_argument("--registro-hz", type=float, default=50.0, help="frecuencia del registro (como mucho 100)")
    ap.add_argument("--adelanto", type=float, default=0.0, help="s: consigna + adelanto * velocidad (0 = sin)")
    ap.add_argument("--max-error", type=float, default=TB.MAX_ERROR, help="rad: la consigna, como mucho a esto de "
                    "la posicion medida en los brazos (en los golpes)")
    ap.add_argument("--pasar", type=float, default=0.25, help="golpes: la consigna pasa del contacto esta fraccion "
                    "del camino de la alzada al contacto")
    ap.add_argument("--cambio-margen", type=float, default=TB.CAMBIO_MARGEN, help="--martillo: al cambiar de tambor, la "
                    "consigna llega a la alzada nueva este tiempo (s) antes de empezar a bajar (la subida, mas rapida)")
    ap.add_argument("--kp", type=float, default=1.0, help="kp de los brazos, veces el del entrenamiento (0.25-3)")
    ap.add_argument("--kd", type=float, default=1.0, help="kd de los brazos, veces el del entrenamiento (0.2-4)")
    ap.add_argument("--abajo", type=float, default=None, help="golpes: s que la consigna se queda abajo (x --lento; "
                    "por defecto 0.10): con el retraso del brazo, mas para que la mano llegue antes de que suba")
    ap.add_argument("--bajar", type=float, default=None, help="golpes y ritmo: s de la bajada de cada golpe (x --lento; "
                    "por defecto 0.25); deploy.py limita cada junta a 3 rad/s")
    ap.add_argument("--subir", type=float, default=None, help="golpes y ritmo: s de la subida (x --lento; por defecto 0.30)")
    ap.add_argument("--golpe-suave", action="store_true", help="la bajada del golpe frena al final (coseno), como "
                    "en tocar_bongo.py; por defecto acelera hasta el parche")
    ap.add_argument("--aplauso", action="store_true", help="ritmo: despues del ultimo golpe, aplaudir "
                    "(gesto_aplauso.json) antes de volver")
    a = ap.parse_args()
    if a.aplauso:
        if a.etapa != "ritmo":
            sys.exit("--aplauso: solo en la etapa ritmo")
        TB.cargar_aplauso()                                  # que falte antes de moverse, no despues de tocar
    if a.golpe_suave:
        BongoPolitica.GOLPE = dict(TB.GOLPE, asentar=0.25)
    if a.abajo is not None:
        if not 0.0 <= a.abajo <= 0.5:
            sys.exit("--abajo de 0 a 0.5 s")
        BongoPolitica.GOLPE = dict(BongoPolitica.GOLPE, quieto=a.abajo)
    for clave in ("bajar", "subir"):
        v = getattr(a, clave)
        if v is not None:
            if not 0.08 <= v <= 0.6:
                sys.exit(f"--{clave} de 0.08 a 0.6 s")
            BongoPolitica.GOLPE = dict(BongoPolitica.GOLPE, **{clave: v})
    if a.subida == "rebote":
        BongoPolitica.GOLPE = dict(BongoPolitica.GOLPE, subida="rebote")
    if not 50 <= a.temp_max <= 95:
        sys.exit("--temp-max de 50 a 95 C")
    if a.lento < 1.0:
        sys.exit("--lento no puede ser menor que 1")
    pasar_max = 1.0 if a.etapa == "ritmo" else 0.6       # ritmo: golpes cortos (plan --golpe giro), pocos grados
    if not 0.0 <= a.adelanto <= 0.3 or not 0.05 <= a.max_error <= 0.4 or not 0.0 <= a.pasar <= pasar_max:
        sys.exit(f"--adelanto de 0 a 0.3 s, --max-error de 0.05 a 0.4 rad y --pasar de 0 a {pasar_max}")
    if not RANGO_KP[0] <= a.kp <= RANGO_KP[1] or not RANGO_KD[0] <= a.kd <= RANGO_KD[1]:
        sys.exit(f"--kp de {RANGO_KP[0]} a {RANGO_KP[1]} y --kd de {RANGO_KD[0]} a {RANGO_KD[1]} (lo que acepta deploy.py)")
    if a.esperar_inicio and a.etapa != "ritmo":
        sys.exit("--esperar-inicio: solo en la etapa ritmo")
    if not 5 <= a.esperar_max <= 300:
        sys.exit("--esperar-max de 5 a 300 s")
    if a.etapa == "ritmo":
        TB.comprobar_ritmo(BongoPolitica.GOLPE, a)
    if a.etapa == "identificar" and a.kp != 1.0:
        sys.exit("identificar prueba kp x1, x2 y x3 en hombros y codos: sin --kp")
    plan = json.load(open(a.plan))
    c = plan["colocacion"]
    aviso(f"{'ROBOT' if a.robot else 'SIMULADOR'} con la politica, etapa {a.etapa}; plan {os.path.basename(a.plan)} "
          f"({plan['fecha']}): bongo a {c['distancia']:.3f} m, {c['inclinacion']:+.1f} grados, lateral "
          f"{c['lateral'] * 100:+.1f} cm")
    TB.ejecutar_programa(BongoPolitica(a, plan), a)


if __name__ == "__main__":
    main()
