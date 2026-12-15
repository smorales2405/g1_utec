#!/usr/bin/env python3
"""El G1 .152 toca el bongo por rt/arm_sdk con las posturas de analisis/plan_bongo.py. Por defecto, SOLO el simulador.

Etapas (--etapa), de menos a mas riesgo:
  espera  los brazos van de la postura de Regular a la espera (las dos manos 6 cm sobre el centro de su parche), se
          quedan quietos --quieto s y vuelven. No toca el bongo.
  toques  desde la espera, una mano cada vez y despacio, las puntas de los dedos bajan hasta tocar el parche y se
          quedan --pausa s: derecha centro, derecha borde, izquierda centro, izquierda borde.
  golpes  desde la espera, --golpes golpes alternando derecha centro, izquierda centro, derecha borde, izquierda
          borde..., a --tempo golpes/s como mucho.
  ritmo   desde la espera, golpes en los centros (o, con --punto borde, en la parte de abajo de los parches, a
          20 mm del borde), uno cada --periodo s, en el orden de --patron (G: mano
          derecha en el parche grande, P: izquierda en el pequeño; por defecto --golpes alternando, empezando por
          G): cada golpe dura (bajar + abajo + subir) x --lento, y puede ser mas que --periodo, asi que los de una
          mano se solapan con los de la otra (una baja mientras la otra sube). Entre dos golpes de la misma mano,
          esta se queda quieta en su alzada al menos RITMO_DESCANSO s (con una sola mano, --periodo mas largo).
          Con --partitura JSON (--desde / --hasta), los golpes de la partitura: cuando, que mano y que tambor.
  identificar  lejos del bongo, en el punto de paso delante del pecho: pequeños escalones (6 grados en 0.2 s) del
          codo y del hombro pitch de los dos brazos con kp 40, 80 y 120, para ver como responde el brazo real a
          rt/arm_sdk (registro a 250 Hz).
Siempre, antes y despues:
  - entrada: el peso de arm_sdk sube de 0 a 1 en RAMPA_PESO_S con la consigna en la postura medida al arrancar (los
    brazos no se mueven), y despues inicio -> pecho -> paso -> espera (los puntos de paso del plan, para no pasar por
    debajo de los tambores);
  - salida: el mismo camino al reves hasta la postura del inicio, y el peso baja de 1 a 0 en RAMPA_PESO_S.

El mensaje es el del teleop (G1_29_ArmController de xr_teleoperate, con lo que ya se movieron los dos G1): los 29
motores en mode 1 con la postura medida al arrancar, kp/kd de g1.py (cintura 300, brazos 80, muñecas 40); la
cintura (y las piernas, que arm_sdk no usa) se quedan en esa postura, y solo cambian los 14 motores de los brazos,
con el par de gravedad del modelo (Pinocchio, URDF de las manos de goma) en la consigna. Como en el teleop, en cada
brazo la consigna se queda como mucho a MAX_ERROR rad de la posicion medida: eso acota la fuerza si algo lo para.

Seguridad:
  - sin --robot: dominio 1 en lo (el simulador, sim/sim_bongo.py). Con --robot: dominio 0 en la IFACE de robot.conf
    y, antes de publicar nada: robot.conf de este robot (MAC) con MANOS=goma, CheckMode no en Debug, FSM 501
    (Regular), nadie publicando en rt/arm_sdk y los brazos cerca de la postura de Regular;
  - vuelta segura: con Ctrl-C, SIGTERM o SIGHUP, si rt/lowstate deja de llegar, o si una junta de los brazos se
    aparta mas de LIMITE_SEGUIMIENTO rad de la consigna durante mas de T_SEGUIMIENTO s: la mano que estuviera
    abajo sube y los brazos vuelven por el camino de ida, y el peso baja. Otra señal durante la vuelta baja el peso
    enseguida (1 s): los brazos vuelven a la locomocion en linea recta;
  - registro a 50 Hz en logs/ (consigna, posicion y par medidos de los 17 motores).

El brazo real sigue rt/arm_sdk como un filtro de primer orden (tau ~0.11 s con kp 80) con ~0.1 s de retraso
(--etapa identificar, analisis/identificar_brazo.py). Sin compensar, un golpe de 0.25 s no llega, y uno de 0.5 s
llega a ~0.1 m/s (en el robot, algunos no sonaron). Con --adelanto TAU la consigna de los brazos se adelanta:
q + TAU dq/dt (la inversa de ese filtro), y para eso tiene que poder alejarse mas de la posicion medida:
--max-error (rad). Las dos cosas SOLO en los golpes y en los cambios de punto de la etapa golpes; en los traslados,
toques y vuelta, nada de adelanto y la consigna a 0.12 rad (MAX_ERROR) como mucho, como el teleop.
En el simulador con --real (el brazo del robot): sin compensar, los golpes de --lento 2 tocan a 0.08 m/s (7-9 N);
con --adelanto 0.11 --max-error 0.35 y --lento 1, a 0.28-0.33 m/s (26-33 N), en su sitio. --pasar: cuanto pasa del
parche la consigna de cada golpe (fraccion del camino de la alzada al contacto).

    python3 robot/tocar_bongo.py --etapa espera [--plan analisis/resultados/plan_bongo.json] [--lento 1.5]
En el PC2 (~/utec/bongo, con g1.py y plan_bongo.json al lado):
    ~/utec/teleoperacion/env_tv/bin/python tocar_bongo.py --robot --etapa espera
    (con --comprobar, solo las comprobaciones, sin publicar nada)
ANTES, en el robot: de pie en Regular (R1+Y), en el arnes, alguien con el mando, nadie cerca de los brazos, el
bongo donde se midio.
"""
import argparse, json, os, signal, sys, threading, time
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.dirname(AQUI)]
import g1  # noqa: E402
try:
    import pinocchio as pin
except ImportError:                                   # en el PC, Pinocchio esta en /opt/openrobots
    sys.path.append("/opt/openrobots/lib/python3.10/site-packages")
    try:
        import pinocchio as pin
    except ImportError:                               # tocar_bongo_politica.py no lo necesita
        pin = None

TELEOP = os.path.expanduser("~/utec/teleoperacion")
URDFS = [os.path.join(TELEOP, "modelo", "g1_29dof_with_fake_hands.urdf"),
         os.path.join(os.path.dirname(AQUI), "..", "..", "ros2_g1_ws", "src", "g1_edu_inspire_rh56e2_description",
                      "urdf", "g1_29dof_with_fake_hands.urdf")]
PLAN = [os.path.join(AQUI, "plan_bongo.json"), os.path.join(os.path.dirname(AQUI), "analisis", "resultados",
                                                             "plan_bongo.json")]
JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]
BRAZOS = slice(3, 17)                    # en las 17 de arm_sdk: 0-2 cintura, 3-9 izquierdo, 10-16 derecho
LADO = {"der": slice(10, 17), "izq": slice(3, 10)}
NOMBRE = {"der": "derecha (parche grande)", "izq": "izquierda (parche pequeño)"}

HZ = 250.0                               # como el teleop
RAMPA_PESO_S = 2.0
VEL = 0.4                                # rad/s en la junta que mas se mueve, en los traslados (/ --lento): el
T_MIN = 1.5                              # brazo real va filtrado; a 0.6 se queda >20 grados atras (s: el mas corto)
MAX_ERROR = 0.12                         # rad: el teleop limita a 30 rad/s * 1/250 s
LIMITE_SEGUIMIENTO, T_SEGUIMIENTO = 0.35, 0.3
RETRASO_BRAZO = 0.10                     # s: en los golpes, el seguimiento se mide contra la consigna de hace esto
SIN_ESTADO_S = 0.25
LIMITE_INICIO = 0.35                     # rad: los brazos, al arrancar, tan cerca de la postura de Regular
FSM_REGULAR = 501
# toques (lentos) y golpes: duraciones en s; PASAR: la consigna pasa del contacto esa fraccion del camino de la
# alzada al contacto, para llegar pese al retraso del PD (alzada 6 cm: 0.10 ~ 6 mm, 0.25 ~ 15 mm)
TOQUE = dict(bajar=2.0, subir=1.5, cambio=1.5, pasar=0.10)
GOLPE = dict(bajar=0.25, quieto=0.10, subir=0.30, cambio=0.35)            # pasar: --pasar (0.25 por defecto)
PATRON = [("der", "centro"), ("izq", "centro"), ("der", "borde"), ("izq", "borde")]
RITMO_DESCANSO = 0.15                    # s: en la etapa ritmo, cada mano quieta en su alzada entre dos golpes suyos
                                         # (--descanso: en el martillo cada mano golpea cada 0.504 s)
PROPIO = {"der": "grande", "izq": "pequeno"}
TIPOS_GOLPE = ("ABIERTO", "SUAVE")       # de la partitura: SUAVE, la mano se queda QUIETO_SUAVE s en el parche
QUIETO_SUAVE = 0.05
CAMBIO_MARGEN = 0.03                     # s: al cambiar de tambor, la mano llega a la alzada nueva este tiempo antes
                                         # (--cambio-margen; en el robot el brazo va ~0.15 s detras: 2026-12-10, tras el
                                         # salto del grande al pequeño el hombro se pasaba 3 grados y el golpe rozaba)
CAMBIO_MAX = 0.35                        # s: y no tarda mas (mas lenta, sale del parche arrastrandose: otro contacto)
RITMO_ASENTAR = 1.0                      # s (x --lento): quietos en la espera antes del primer golpe del ritmo: el brazo
                                         # (0.11 s de retraso) y el cuerpo (con la politica, la pelvis se va atras) se
                                         # asientan; sin esto, en la simulacion el primer golpe no llego al parche
ESPERAR_INICIO_MAX = 120.0               # s: con --esperar-inicio, quietas en las alzadas como mucho esto; despues, vuelta


APLAUSO = os.path.join(AQUI, "gesto_aplauso.json")   # analisis/aplauso.py (en el PC2, al lado del programa)
T_APLAUSO = (2.5, 1.5)                   # s (x --lento): de las alzadas a la primera palmada, y de la ultima a "pecho"


def cargar_aplauso():
    """Las posturas (N x 17) del aplauso y su frecuencia."""
    try:
        g = json.load(open(APLAUSO))
    except OSError:
        sys.exit(f"--aplauso: falta {APLAUSO}")
    if g["juntas"] != JUNTAS:
        sys.exit("--aplauso: el gesto no tiene las juntas de la cintura y los brazos en el orden de g1.py")
    return np.array(g["q"]), float(g["hz"]), np.array(g["arco"])


def secuencia_ritmo(a):
    """Golpes de la etapa ritmo: lista de (t en s desde el primero, mano, intensidad, t en la partitura, tambor, tipo,
    clave de su postura en el plan del martillo, desfase en s: lo que ese golpe llega tarde, que se adelanta).
    Con --martillo (el plan de analisis/martillo.py), una mano puede tocar el tambor del otro lado: las posturas y el
    remapeo de golpes salen del plan (el martillo adaptado: la izquierda no va al grande).
    Con --partitura, los de un JSON (robots.unitree_g1_bongo, o una lista: time_s, hand RIGHT / LEFT, action HEMBRA /
    MACHO, velocity) con time_s entre --desde y --hasta; time_s es cuando debe sonar, y como todos los golpes tardan lo
    mismo en llegar (la misma postura y el mismo golpe en cada mano) se respetan los intervalos entre ellos. Sin
    --partitura, --patron (o --golpes alternando desde G), uno cada --periodo s."""
    martillo = None
    if getattr(a, "martillo", False):
        martillo = json.load(open(a.plan)).get("martillo")
        if martillo is None or not getattr(a, "partitura", None):
            sys.exit("--martillo: hace falta --partitura y un plan con 'martillo' (analisis/martillo.py --salida-plan)")
    if getattr(a, "partitura", None):
        datos = json.load(open(a.partitura))
        lista = datos["robots"]["unitree_g1_bongo"] if isinstance(datos, dict) else datos
        sel = []
        for g in lista:
            t = float(g["time_s"])
            if t < a.desde - 1e-9 or (a.hasta is not None and t > a.hasta + 1e-9):
                continue
            lado = {"RIGHT": "der", "LEFT": "izq"}.get(str(g.get("hand", "")).upper())
            tambor = {"HEMBRA": "grande", "MACHO": "pequeno"}.get(str(g.get("action", "")).upper())
            if lado is None or tambor is None:
                sys.exit(f"partitura: golpe en {t} s con hand={g.get('hand')} y action={g.get('action')}: se espera "
                         "RIGHT / LEFT y HEMBRA / MACHO")
            tipo = str(g.get("stroke", "ABIERTO")).upper()
            if tipo not in TIPOS_GOLPE:
                sys.exit(f"partitura: golpe en {t} s de tipo {tipo}: se esperan {', '.join(TIPOS_GOLPE)}")
            if martillo is not None:                    # --martillo: el remapeo del plan y sus posturas
                # el remapeo por <mano>_<tambor>@<posicion del compas> (opcion B, 2026-12-10: la derecha hace los
                # golpes 3 y 5 en el grande) o por <mano>_<tambor> (el martillo adaptado: la izquierda no va al grande)
                pos = int(round(t / martillo.get("paso_s", 60.0 / 119 / 2))) % martillo.get("compas", 8) + 1
                remapeo = martillo.get("remapeo", {})
                clave0 = f"{lado}_{tambor}"
                lado, tambor = remapeo.get(f"{clave0}@{pos}", remapeo.get(clave0, clave0)).split("_")
                if f"{lado}_{tambor}" not in martillo["posturas"]:
                    sys.exit(f"partitura: en {t} s la mano {lado} en el {tambor}: el plan del martillo no lo tiene")
            elif tambor != PROPIO[lado]:
                sys.exit(f"partitura: en {t} s la mano {g['hand']} toca el {g['action']}; sin --martillo cada mano "
                         "toca solo su tambor (derecha HEMBRA, izquierda MACHO)")
            clave, desfase = f"{lado}_{tambor}", 0.0
            if martillo is not None:                    # la postura y el desfase de su posicion en el compas
                pos = int(round(t / martillo.get("paso_s", 60.0 / 119 / 2))) % martillo.get("compas", 8) + 1
                if f"{clave}@{pos}" in martillo["posturas"]:
                    clave = f"{clave}@{pos}"
                desfase = martillo.get("desfase_ms", {}).get(str(pos), 0.0) / 1000
            sel.append((t, lado, float(g.get("velocity", 1.0)), tambor, tipo, clave, desfase))
        if not sel:
            sys.exit(f"partitura: ningun golpe con time_s entre {a.desde} y {a.hasta}")
        sel.sort()
        e = getattr(a, "estirar", 1.0)                  # --estirar: la partitura mas lenta (los golpes, iguales)
        return [((t - sel[0][0]) * e, lado, v, t, tambor, tipo, clave, dsf) for t, lado, v, tambor, tipo, clave, dsf in sel]
    return [(k * a.periodo, lado, 1.0, k * a.periodo, PROPIO[lado], "ABIERTO", f"{lado}_{PROPIO[lado]}", 0.0)
            for k, lado in enumerate(patron_ritmo(a))]


def patron_ritmo(a):
    """Las manos de la etapa ritmo, golpe a golpe: --patron (G / P) o --golpes alternando desde G."""
    patron = (a.patron or "GP" * ((a.golpes + 1) // 2))[:len(a.patron) if a.patron else a.golpes].upper()
    if not patron or set(patron) - set("GP"):
        sys.exit("--patron: solo G (mano derecha, parche grande) y P (izquierda, pequeño)")
    return ["der" if c == "G" else "izq" for c in patron]


def tiempos_ritmo(golpe, a, seq):
    """Bajada de cada golpe (s) y cuando empieza su consigna (s desde el primero). Con --dinamica, la bajada es --bajar /
    velocity^--dinamica-exp (en la simulacion la velocidad al tocar va como 1 / bajada: con 1, va como velocity; en
    el robot, con 1, el grande sono +2,7 dB en el estribillo y el pequeño igual), y como un golpe mas
    lento llega mas tarde, su consigna empieza antes: lo que tarda en llegar al parche (la fraccion 1 / (1 + --pasar)
    del camino) se iguala para todos."""
    tb = golpe["bajar"] * a.lento
    gamma = getattr(a, "dinamica_exp", 1.0)
    bajadas = [tb / max(s_[2], 0.3) ** gamma if getattr(a, "dinamica", False) else tb for s_ in seq]
    quietos = [max(golpe["quieto"], QUIETO_SUAVE) * a.lento if s_[5] == "SUAVE" else golpe["quieto"] * a.lento
               for s_ in seq]
    s = 1.0 / (1.0 + a.pasar)                                   # donde toca, en la bajada de la consigna
    frac = np.sqrt(s) if golpe.get("forma") == "acelera" else np.arccos(1.0 - 2.0 * s) / np.pi
    llegada = [frac * b for b in bajadas]
    inicios = [s_[0] + max(llegada) - l - s_[7] for s_, l in zip(seq, llegada)]
    return bajadas, quietos, inicios


def comprobar_ritmo(golpe, a):
    """Etapa ritmo: entre dos golpes de la misma mano, el golpe (x --lento) y RITMO_DESCANSO de descanso."""
    if not getattr(a, "partitura", None) and not 0.3 <= a.periodo <= 3.0:
        sys.exit("--periodo de 0.3 a 3 s")
    seq = secuencia_ritmo(a)
    bajadas, quietos, inicios = tiempos_ritmo(golpe, a, seq)
    descanso = getattr(a, "descanso", RITMO_DESCANSO)
    if max(bajadas) > 0.6:
        sys.exit(f"ritmo: con --dinamica la bajada mas lenta seria {max(bajadas):.2f} s (como mucho 0.6)")
    for lado in set(s[1] for s in seq):
        k = [i for i, s in enumerate(seq) if s[1] == lado]
        for i, j in zip(k, k[1:]):
            dur = bajadas[i] + quietos[i] + golpe["subir"] * a.lento
            if inicios[i] + dur + descanso > inicios[j] + 1e-9:
                sys.exit(f"ritmo: el golpe {i + 1} (mano {lado}, {seq[i][5].lower()}) dura {dur:.2f} s y el siguiente de "
                         f"esa mano empieza {inicios[j] - inicios[i]:.2f} s despues (hace falta {dur + descanso:.2f}): "
                         "--periodo mayor, otro --patron, --lento menor, --bajar / --subir menores o --descanso menor")
    return seq


def limitar(q, qm, maximo):
    """En cada brazo por separado, la consigna como mucho a maximo rad de la posicion medida (todo el brazo a escala,
    como el teleop): con los dos brazos moviendose a la vez (etapa ritmo), el retraso de uno no frena al otro."""
    q = q.copy()
    for s in LADO.values():
        delta = q[s] - qm[s]
        q[s] = qm[s] + delta / max(np.abs(delta).max() / maximo, 1.0)
    return q


def suave(s):
    s = min(max(s, 0.0), 1.0)
    return 0.5 - 0.5 * np.cos(np.pi * s)


def aviso(texto, t0=[None]):
    if t0[0] is None:
        t0[0] = time.monotonic()
    try:
        print(f"[{time.monotonic() - t0[0]:7.2f}] {texto}", flush=True)
    except OSError:
        pass


class Vuelta(Exception):
    """Hay que volver: señal, sin rt/lowstate o seguimiento perdido."""


class Urgente(Exception):
    """Otra señal durante la vuelta: bajar el peso ya."""


class Estado:
    """El ultimo rt/lowstate. recibir() corre en el hilo de DDS a 500 Hz y solo guarda el mensaje: convertirlo ahi (58
    lecturas de campos en Python por mensaje) atrasaba ese hilo y, con el, todo lo que se recibe (2026-12-10: rt/lowcmd
    llegaba ~200 ms tarde). Se convierte al pedirlo (ultimo(), a la frecuencia del programa)."""

    def __init__(self):
        self.cerrojo = threading.Lock()
        self.msg = self._convertido = None
        self.q = self.tau = None
        self.t, self.n, self.mode_machine = 0.0, 0, None

    def recibir(self, msg):
        with self.cerrojo:
            self.msg, self.t = msg, time.monotonic()
            self.n += 1

    def _convertir(self):
        """Con el cerrojo tomado."""
        m = self.msg
        if m is not None and m is not self._convertido:
            self.q = np.array([m.motor_state[i].q for i in range(g1.N_MOTORES)])
            self.tau = np.array([m.motor_state[i].tau_est for i in range(g1.N_MOTORES)])
            self.mode_machine = m.mode_machine
            self._convertido = m

    def ultimo(self):
        with self.cerrojo:
            self._convertir()
            return self.q, self.tau, self.t, self.n


class Bongo:
    KPS_IDENTIFICAR = (40.0, 80.0, 120.0)            # kp de hombros y codos en la etapa identificar
    PREFIJO_REGISTRO = "tocar_bongo"
    TOQUE, GOLPE = TOQUE, GOLPE

    def __init__(self, a, plan):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC
        self.a, self.plan = a, plan
        self.hz = HZ
        if pin is None:
            sys.exit("falta pinocchio (el par de gravedad de rt/arm_sdk)")
        self.iface = "lo"
        if a.robot:
            self.iface = comprobar_robot_conf()
        ChannelFactoryInitialize(0 if a.robot else 1, self.iface)
        self.estado = Estado()
        self.sub = ChannelSubscriber("rt/lowstate", LowState_)
        self.sub.Init(self.estado.recibir)          # sin cola (ver tocar_bongo_politica.py)
        self._otros = [0]
        self.sub_arm = ChannelSubscriber("rt/arm_sdk", LowCmd_)       # para ver si publica alguien mas
        self.sub_arm.Init(lambda m: self._otros.__setitem__(0, self._otros[0] + 1))
        self._LowCmd, self._ChannelPublisher = LowCmd_, ChannelPublisher
        self.msg, self.crc = unitree_hg_msg_dds__LowCmd_(), CRC()
        urdf = next((u for u in URDFS if os.path.exists(u)), None)
        if urdf is None:
            sys.exit(f"no encuentro el URDF de las manos de goma en {URDFS}")
        self.modelo = pin.buildModelFromUrdf(urdf)
        self.datos = self.modelo.createData()
        ids = [self.modelo.getJointId(n) for n in g1.MOTORES]
        self.iq = np.array([self.modelo.joints[i].idx_q for i in ids])
        self.iv = np.array([self.modelo.joints[i].idx_v for i in ids])
        self.parar, self.volviendo, self.urgente = False, False, False
        self.golpeando = False                         # adelanto y --max-error solo mientras
        self.q_des = None
        self.q_des_antes = None
        self.historia = []                             # (t, q_des) de los ultimos RETRASO_BRAZO s
        self.fase = "inicio"
        self.registro, self._t_reg, self._fuera = [], 0.0, None
        self.dt_registro = 1.0 / a.registro_hz

    # --- comprobaciones ---
    def preparar(self):
        t0 = time.monotonic()
        while self.estado.ultimo()[0] is None:
            if time.monotonic() - t0 > 3.0:
                sys.exit(f"no llega rt/lowstate (dominio {0 if self.a.robot else 1}, {self.iface})")
            time.sleep(0.05)
        if self.a.robot:
            comprobar_modo()
        time.sleep(1.0)
        if self._otros[0]:
            sys.exit(f"alguien mas publica en rt/arm_sdk ({self._otros[0]} mensajes en 1 s): el teleop u otro programa. "
                     "Paralo antes.")
        q, _, _, _ = self.estado.ultimo()
        d = np.abs(q[g1.ARM_SDK] - g1.POSTURA_REGULAR[g1.ARM_SDK])[BRAZOS]
        if d.max() > LIMITE_INICIO:
            k = int(d.argmax()) + 3
            sys.exit(f"los brazos no estan en la postura de Regular: {JUNTAS[k]} a {np.degrees(d.max()):.0f} grados "
                     f"(como mucho {np.degrees(LIMITE_INICIO):.0f})")
        if list(self.plan["juntas"]) != JUNTAS:
            sys.exit("el plan no tiene las juntas de arm_sdk en el orden de g1.py")
        self.q_inicio29 = q.copy()
        self.inicio = q[g1.ARM_SDK].copy()
        if self.a.comprobar:
            return False
        # el mensaje del teleop: los 29 motores en mode 1, en la postura medida, con sus kp y kd
        self.msg.mode_pr = 0
        self.msg.mode_machine = int(self.estado.mode_machine)
        for i in range(g1.N_MOTORES):
            c = self.msg.motor_cmd[i]
            c.mode, c.q, c.dq, c.tau = 1, float(q[i]), 0.0, 0.0
            if i in g1.BRAZOS:
                c.kp, c.kd = float(g1.KP_ARM_SDK[i]), float(g1.KD_ARM_SDK[i])
            elif i in (4, 10):                                        # tobillos pitch: los "debiles" del teleop
                c.kp, c.kd = 80.0, 3.0
            else:
                c.kp, c.kd = 300.0, 3.0
        self.msg.motor_cmd[g1.PESO].q = 0.0
        self.pub = self._ChannelPublisher("rt/arm_sdk", self._LowCmd)
        self.pub.Init()
        self.q_des, self.peso = self.inicio.copy(), 0.0
        self.t_sig = time.monotonic()
        return True

    # --- publicar ---
    def gravedad(self, q17):
        q = self.q_inicio29.copy()
        q[g1.ARM_SDK] = q17
        qp = pin.neutral(self.modelo)
        qp[self.iq] = q
        z = np.zeros(self.modelo.nv)
        tau = pin.rnea(self.modelo, self.datos, qp, z, z)
        return tau[self.iv][g1.ARM_SDK]

    def enviar(self):
        q29, tau29, t_est, _ = self.estado.ultimo()
        ahora = time.monotonic()
        qm = q29[g1.ARM_SDK]
        if not self.volviendo:
            if self.parar:
                raise Vuelta("señal")
            if ahora - t_est > SIN_ESTADO_S:
                raise Vuelta(f"no llega rt/lowstate desde hace {ahora - t_est:.2f} s")
            referencia = self.q_des
            if self.golpeando:                       # el brazo real va ~0.1 s por detras: se compara con aquella
                self.historia.append((ahora, self.q_des.copy()))
                while len(self.historia) > 1 and self.historia[1][0] <= ahora - RETRASO_BRAZO:
                    self.historia.pop(0)
                referencia = self.historia[0][1]
            err = np.abs(qm - referencia)[BRAZOS]
            if err.max() > LIMITE_SEGUIMIENTO and self.peso > 0.99:
                self._fuera = self._fuera or ahora
                if ahora - self._fuera > T_SEGUIMIENTO:
                    raise Vuelta(f"{JUNTAS[int(err.argmax()) + 3]} a {np.degrees(err.max()):.0f} grados de su consigna")
            else:
                self._fuera = None
        elif self.urgente:
            raise Urgente()
        q = self.q_des.copy()
        golpe = self.golpeando and not self.volviendo
        if golpe and self.a.adelanto > 0 and self.q_des_antes is not None:   # la inversa del filtro del brazo real
            q[BRAZOS] += self.a.adelanto * (self.q_des[BRAZOS] - self.q_des_antes[BRAZOS]) * self.hz
        self.q_des_antes = self.q_des.copy()
        # como el teleop: en los brazos, la consigna como mucho a MAX_ERROR (en los golpes, --max-error) de la medida
        q = limitar(q, qm, self.a.max_error if golpe else MAX_ERROR)
        tau = self.gravedad(self.q_des)
        for k, i in enumerate(g1.ARM_SDK):
            if i in g1.BRAZOS:
                c = self.msg.motor_cmd[i]
                c.q, c.dq, c.tau = float(q[k]), 0.0, float(tau[k])
        self.msg.motor_cmd[g1.PESO].q = float(self.peso)
        self.msg.crc = self.crc.Crc(self.msg)
        self.pub.Write(self.msg)
        if ahora - self._t_reg >= self.dt_registro - 1e-4:
            self._t_reg = ahora
            self.registro.append((ahora, self.fase, self.peso, self.q_des.copy(), qm.copy(), tau29[g1.ARM_SDK].copy()))
        self.t_sig += 1.0 / self.hz
        time.sleep(max(0.0, self.t_sig - time.monotonic()))
        if time.monotonic() - self.t_sig > 0.1:                     # si se quedo atras, que no intente recuperar
            self.t_sig = time.monotonic()

    def tramo(self, qb, duracion, forma=None):
        """De la consigna actual a qb en duracion s: suave (coseno, empieza y acaba parado) o, con forma "acelera",
        s = tau^2 (empieza parado y acaba a la velocidad maxima: para que el golpe llegue rapido al parche)."""
        qa = self.q_des.copy()
        n = max(1, int(round(duracion * self.hz)))
        for k in range(1, n + 1):
            s = (k / n) ** 2 if forma == "acelera" else suave(k / n)
            self.q_des = qa + (qb - qa) * s
            self.enviar()

    def quieto(self, duracion):
        for _ in range(max(1, int(round(duracion * self.hz)))):
            self.enviar()

    def trasladar(self, qb, nombre):
        dur = max(np.abs(qb - self.q_des).max() / VEL, T_MIN) * self.a.lento
        self.fase = nombre
        aviso(f"{nombre}: {dur:.1f} s")
        self.tramo(qb, dur)

    def poner_kp(self, kp):
        """kp de hombros y codos (las muñecas no cambian); kd, el de g1.py. None: el de g1.py."""
        kp = g1.KP_ARM_SDK[g1.BRAZOS[0]] if kp is None else kp
        for i in g1.BRAZOS:
            if i not in g1.MUNECAS:
                self.msg.motor_cmd[i].kp = float(kp)

    def rampa_peso(self, destino, duracion):
        p0 = self.peso
        n = max(1, int(round(duracion * self.hz)))
        for k in range(1, n + 1):
            self.peso = p0 + (destino - p0) * suave(k / n)
            self.enviar()

    # --- posturas del plan ---
    def con(self, base, lado, q7):
        q = np.array(base, dtype=float).copy()
        q[LADO[lado]] = q7
        return q

    def postura(self, lado, punto, que):
        return np.array(self.plan["manos"][lado][punto][que])

    def toque(self, base, lado, punto, p):
        """De la alzada de (lado, punto) al contacto, pasando un poco, y vuelta; base: la postura de alzada."""
        qa, qc = self.postura(lado, punto, "alzada"), self.postura(lado, punto, "q")
        abajo = self.con(base, lado, qc + p.get("pasar", self.a.pasar) * (qc - qa))
        self.fase = f"{lado}_{punto}_baja"
        self.tramo(abajo, p["bajar"] * self.a.lento, p.get("forma"))
        self.fase = f"{lado}_{punto}_abajo"
        if "quieto" not in p:                                # en los toques: aviso para la camara
            aviso(f"ABAJO: {lado} {punto}")
        self.quieto(p.get("quieto", self.a.pausa))
        self.fase = f"{lado}_{punto}_sube"
        self.tramo(base, p["subir"] * self.a.lento)

    # --- etapas ---
    def ejecutar(self):
        pl = self.plan
        pecho, paso, espera = np.array(pl["pecho"]), np.array(pl["paso"]), np.array(pl["espera"])
        subida = [np.array(q) for q in pl.get("subida", [])]  # (con la politica) del reposo al pecho en linea recta
        for q in [pecho, paso, espera] + subida:
            q[:3] = self.inicio[:3]                          # la cintura, donde estaba
        self.pila = [self.inicio.copy()]                      # el camino de vuelta
        self.entrar()
        ida = tuple((q, f"subida {k + 1}") for k, q in enumerate(subida)) + ((pecho, "pecho"),)
        if self.a.etapa != "identificar":
            ida += ((paso, "paso"), (espera, "espera"))
        for q, nombre in ida:
            self.trasladar(q, f"a {nombre}")
            self.pila.append(q.copy())
        if self.a.etapa == "identificar":
            self.identificar(pecho)
            self.volver("fin de la etapa")
            return
        aviso(f"EN ESPERA: las manos {100 * pl.get('alzada_m', 0.06):.0f} cm sobre el centro de los parches")
        aplaude = getattr(self.a, "aplauso", False) and not getattr(self.a, "solo_alzadas", 0)
        if self.a.etapa == "espera":
            self.fase = "espera"
            self.quieto(self.a.quieto)
        elif self.a.etapa == "ritmo":
            self.ritmo(espera)
        elif self.a.etapa == "toques":
            for lado in ("der", "izq"):
                for punto in ("centro", "borde"):
                    alzada = self.con(espera, lado, self.postura(lado, punto, "alzada"))
                    if punto == "borde":
                        self.trasladar(alzada, f"{lado}: alzada del borde")
                        self.pila.append(alzada)
                    aviso(f"toque: mano {NOMBRE[lado]}, {punto}; abajo {self.a.pausa:.1f} s")
                    self.toque(alzada, lado, punto, self.TOQUE)
                self.trasladar(espera, f"{lado}: vuelta a la espera")
                del self.pila[-1]
            self.fase = "espera"
            self.quieto(1.0)
        else:
            actual = espera.copy()
            periodo = 1.0 / self.a.tempo
            if self.a.adelanto > 0:
                aviso(f"golpes con adelanto {self.a.adelanto:.2f} s y la consigna hasta {self.a.max_error:.2f} rad "
                      "de la medida")
            self.golpeando = True
            for k in range(self.a.golpes):
                t0 = time.monotonic()
                lado, punto = PATRON[k % len(PATRON)]
                alzada = self.con(actual, lado, self.postura(lado, punto, "alzada"))
                if np.abs(alzada - actual).max() > 1e-9:
                    self.fase = f"{lado}_{punto}_cambio"
                    self.tramo(alzada, self.GOLPE["cambio"] * self.a.lento)
                    self.pila[-1] = actual = alzada
                    if self.GOLPE.get("asentar"):            # que el brazo llegue a la alzada antes de golpear
                        self.fase = f"{lado}_{punto}_asentar"
                        self.quieto(self.GOLPE["asentar"] * self.a.lento)
                aviso(f"golpe {k + 1}: mano {NOMBRE[lado]}, {punto}")
                self.toque(alzada, lado, punto, self.GOLPE)
                resto = periodo - (time.monotonic() - t0)
                if resto > 0:
                    self.fase = "pausa"
                    self.quieto(resto)
            self.golpeando = False
            if not aplaude:                                  # con aplauso, directo desde las alzadas
                self.trasladar(espera, "a la espera")
            self.pila[-1] = espera.copy()
        if aplaude:
            self.aplaudir(len(subida) + 1)                   # pila: inicio, subida..., pecho, paso, espera
        self.volver("fin de la etapa")

    def aplaudir(self, i_pecho):
        """Despues de tocar: de las alzadas del ultimo golpe directo a las palmadas del gesto grabado y despues a
        "pecho", desde donde sigue la vuelta de siempre (tambien si hay que volver a medias: recto a "pecho", sin paso
        ni espera). La entrada es un arco, sin paradas. Las distancias: analisis/aplauso.py."""
        gesto, hz, arco = cargar_aplauso()
        pecho = self.pila[i_pecho]
        gesto[:, :3] = pecho[:3]                             # la cintura, donde estaba
        del self.pila[i_pecho + 1:]
        aviso(f"APLAUSO: {len(gesto) / hz * self.a.lento:.1f} s")
        self.fase = "aplauso_entra"
        self.historia = []
        self.golpeando = True     # como en los golpes: la consigna hasta --max-error de la medida (con 0.12, se frena)
        p0, n = self.q_des.copy(), int(round(T_APLAUSO[0] * self.a.lento * self.hz))
        for k in range(1, n + 1):
            self.q_des = p0 + (gesto[0] - p0) * suave(k / n) + arco * np.sin(np.pi * k / n)
            self.enviar()
        self.fase = "aplauso"
        t = np.arange(len(gesto)) / hz * self.a.lento
        for k in range(1, int(round(t[-1] * self.hz)) + 1):
            self.q_des = np.array([np.interp(k / self.hz, t, gesto[:, j]) for j in range(gesto.shape[1])])
            self.enviar()
        self.fase = "aplauso_sale"
        self.tramo(pecho, T_APLAUSO[1] * self.a.lento)
        self.golpeando = False

    def ritmo(self, espera):
        """Golpes en --punto (centro o borde), en el orden de --patron (o de --partitura), uno cada --periodo s. Cada
        golpe baja de su alzada (acelerando si GOLPE lo dice), se queda abajo (los SUAVE, QUIETO_SUAVE s) y sube (rebote
        o suave) hacia la alzada del golpe siguiente de esa mano, que con --martillo puede ser del otro tambor; ahi
        espera. Los de una mano se solapan con los de la otra. La fase del registro es la de la mano que baja o esta
        abajo (si no, la que sube): <mano>_<punto o tambor>_<baja | abajo | sube>."""
        p, lento, hz = self.GOLPE, self.a.lento, self.hz
        ts = p["subir"] * lento
        seq = secuencia_ritmo(self.a)
        bajadas, quietos, t_inicio = tiempos_ritmo(p, self.a, seq)
        punto = self.a.punto
        martillo = self.plan.get("martillo") if getattr(self.a, "martillo", False) else None

        def posturas(lado, clave):
            if martillo is not None:
                x = martillo["posturas"][clave]
                qa, qc = np.array(x["alzada"]), np.array(x["q"])
            else:
                qa, qc = self.postura(lado, punto, "alzada"), self.postura(lado, punto, "q")
            return qa, qc + self.a.pasar * (qc - qa)
        alz, aba = zip(*[posturas(s[1], s[6]) for s in seq])
        etiqueta = [s[4] if martillo is not None else punto for s in seq]
        por_mano = {lado: [k for k, s in enumerate(seq) if s[1] == lado] for lado in LADO}
        siguiente = {}
        for ks in por_mano.values():
            for i, k in enumerate(ks):
                siguiente[k] = ks[i + 1] if i + 1 < len(ks) else k
        # al cambiar de tambor, la subida usa todo el tiempo libre (hasta --cambio-margen s antes de que empiece el golpe
        # siguiente de esa mano): menos aceleracion lateral, menos giro del torso (en la simulacion, sin esto, la otra
        # mano se desviaba 2 cm)
        subidas = []
        for k in range(len(seq)):
            j = siguiente[k]
            libre = t_inicio[j] - t_inicio[k] - bajadas[k] - quietos[k] - getattr(self.a, "cambio_margen", CAMBIO_MARGEN)
            subidas.append(max(ts, min(libre, CAMBIO_MAX)) if j != k and seq[j][4] != seq[k][4] else ts)
        base = espera.copy()
        for lado, ks in por_mano.items():
            if ks:
                base = self.con(base, lado, alz[ks[0]])
        if np.abs(base - espera).max() > 1e-6:          # la espera es la alzada del centro de las dos manos
            self.trasladar(base, "a las alzadas del ritmo")   # (centro <-> borde: camino comprobado en el plan)
            self.pila.append(base.copy())               # y a la vuelta, otra vez por la espera
        self.fase = "espera"
        self.quieto(RITMO_ASENTAR * lento)
        if getattr(self.a, "solo_alzadas", 0):         # sin golpear: quietas en las alzadas (capturas) y vuelta
            aviso(f"EN LAS ALZADAS DEL RITMO: {self.a.solo_alzadas:g} s quietas, sin golpear")
            self.fase = "alzadas"
            self.quieto(self.a.solo_alzadas)
            return
        archivo = getattr(self.a, "esperar_inicio", None)
        if archivo:                                    # quietas en las alzadas hasta que alguien diga que empiece
            if os.path.exists(archivo):                # (version.sh crea el archivo al pulsar Enter en la laptop)
                os.remove(archivo)
            maximo = getattr(self.a, "esperar_max", ESPERAR_INICIO_MAX)
            aviso(f"LISTO PARA GOLPEAR: las manos en las alzadas; los golpes empiezan cuando exista {archivo} (como "
                  f"mucho {maximo:g} s; si no, vuelta)")
            t0 = time.monotonic()
            while not os.path.exists(archivo):
                if time.monotonic() - t0 > maximo:
                    raise Vuelta(f"{maximo:g} s sin la señal para empezar")
                self.quieto(0.1)
            os.remove(archivo)
            aviso(f"EMPIEZA, tras {time.monotonic() - t0:.1f} s en las alzadas")
        inicios = [int(round(t * hz)) for t in t_inicio]
        donde = ("el martillo" if martillo is not None else
                 "los centros" if punto == "centro" else "el borde de abajo")
        golpe_txt = (f"bajar {p['bajar'] * lento:.2f}"
                     + (f" / velocity: de {min(bajadas):.3f} a {max(bajadas):.3f}" if getattr(self.a, "dinamica", False)
                        else "") + f", abajo {min(quietos):.2f}-{max(quietos):.2f}, subir {ts:.2f}"
                     + (", rebote" if p.get("subida") == "rebote" else "") + f", --pasar {self.a.pasar:g}")
        if getattr(self.a, "partitura", None):
            aviso(f"ritmo: partitura {os.path.basename(self.a.partitura)}, {len(seq)} golpes en {donde}, de "
                  f"{seq[0][3]:.3f} a {seq[-1][3]:.3f} s de la partitura; {golpe_txt}")
        else:
            aviso(f"ritmo: {len(seq)} golpes en {donde}, uno cada {self.a.periodo:g} s, "
                  f"{''.join('G' if s[1] == 'der' else 'P' for s in seq)}; {golpe_txt}")
        self.golpeando = True
        n_fin = max(n0 + int(round((b + qq + s_ + 0.3) * hz)) for n0, b, qq, s_ in zip(inicios, bajadas, quietos, subidas))
        actual = {lado: -1 for lado in LADO}            # el ultimo golpe empezado de cada mano (indice en por_mano)
        for n in range(1, n_fin + 1):
            q = base.copy()
            fases = {}
            for lado, ks in por_mano.items():
                if not ks:
                    continue
                while actual[lado] + 1 < len(ks) and inicios[ks[actual[lado] + 1]] < n:
                    actual[lado] += 1
                    k = ks[actual[lado]]
                    aviso(f"golpe {k + 1}: mano {NOMBRE[lado]}" + (f" en el {seq[k][4]}" if martillo is not None else "")
                          + (f"; partitura {seq[k][3]:.3f} s, {seq[k][5].lower()}, velocity {seq[k][2]:g}"
                             if self.a.partitura else ""))
                if actual[lado] < 0:
                    q = self.con(q, lado, alz[ks[0]])
                    continue
                k = ks[actual[lado]]
                tb, qq, ts = bajadas[k], quietos[k], subidas[k]
                tau = (n - inicios[k]) / hz
                destino = alz[siguiente[k]]
                if tau <= tb:
                    s = (tau / tb) ** 2 if p.get("forma") == "acelera" else suave(tau / tb)
                    q7, fases[lado] = alz[k] + (aba[k] - alz[k]) * s, "baja"
                elif tau <= tb + qq:
                    q7, fases[lado] = aba[k], "abajo"
                elif tau <= tb + qq + ts:                # rebote: sale rapido del parche (para que resuene)
                    u = (tau - tb - qq) / ts
                    s = 1.0 - (1.0 - u) ** 2 if p.get("subida") == "rebote" else suave(u)
                    q7, fases[lado] = aba[k] + (destino - aba[k]) * s, "sube"
                else:
                    q7 = destino
                if lado in fases:
                    fases[lado] = (etiqueta[k], fases[lado])
                q = self.con(q, lado, q7)
            golpeando = [l for l, f in fases.items() if f[1] != "sube"] or list(fases)
            self.fase = f"{golpeando[0]}_{fases[golpeando[0]][0]}_{fases[golpeando[0]][1]}" if golpeando else "pausa"
            self.q_des = q
            self.enviar()
        self.golpeando = False
        self.fase = "espera"
        self.quieto(0.5)

    def entrar(self):
        aviso(f"arm_sdk: el peso sube a 1 en {RAMPA_PESO_S:.0f} s; los brazos, quietos en la postura de Regular")
        self.fase = "peso_sube"
        self.rampa_peso(1.0, RAMPA_PESO_S)

    def salir(self):
        aviso(f"arm_sdk: el peso baja a 0 en {RAMPA_PESO_S:.0f} s")
        self.fase = "peso_baja"
        self.rampa_peso(0.0, RAMPA_PESO_S)
        self.quieto(0.2)

    def identificar(self, base):
        codos, hombros = [6, 13], [3, 10]
        try:
            for kp in self.KPS_IDENTIFICAR:
                self.poner_kp(kp)
                aviso(f"identificar: kp {kp:g} en hombros y codos")
                self.fase = f"id_kp{kp:g}_quieto"
                self.quieto(1.0)
                for k, signo in enumerate((-1.0, 1.0)):
                    q = base.copy()
                    q[codos] += np.radians(6.0)
                    q[hombros] += signo * np.radians(6.0)
                    self.fase = f"id_kp{kp:g}_ida{k}"
                    self.tramo(q, 0.2)
                    self.quieto(1.2)
                    self.fase = f"id_kp{kp:g}_vuelta{k}"
                    self.tramo(base, 0.2)
                    self.quieto(1.2)
        finally:
            self.poner_kp(None)

    def volver(self, motivo):
        """Por el camino de ida, al reves, hasta la postura del inicio; despues el peso a 0."""
        self.volviendo = True
        aviso(f"VUELTA ({motivo})")
        for k, q in enumerate(reversed(self.pila)):
            dur = max(np.abs(q - self.q_des).max() / VEL, 0.5 if k == 0 else T_MIN) * self.a.lento
            self.fase = "vuelta"
            self.tramo(q, dur)
        self.salir()

    def soltar_ya(self):
        aviso("URGENTE: el peso baja a 0 en 1 s")
        self.urgente, self.volviendo = False, True
        self.fase = "peso_baja_urgente"
        try:
            self.rampa_peso(0.0, 1.0)
            self.quieto(0.2)
        except Urgente:
            self.peso = 0.0
            for _ in range(10):
                self.enviar()

    def informe_comprobar(self):
        q = self.estado.ultimo()[0][g1.ARM_SDK]
        d = np.degrees(np.abs(q - g1.POSTURA_REGULAR[g1.ARM_SDK]))
        aviso(f"comprobaciones bien; no se publico nada. Brazos a {d[BRAZOS].max():.1f} grados como mucho de la "
              f"postura de Regular medida el 2026-12-01; cintura {np.degrees(q[:3]).round(2)} grados")

    def guardar(self):
        os.makedirs(os.path.join(AQUI, "logs"), exist_ok=True)
        ruta = os.path.join(AQUI, "logs", time.strftime(f"{self.PREFIJO_REGISTRO}_{self.a.etapa}_%Y%m%d_%H%M%S.csv"))
        with open(ruta, "w") as f:
            f.write("t,fase,peso," + ",".join(f"{p}_{n}" for p in ("des", "med", "tau") for n in JUNTAS) + "\n")
            t0 = self.registro[0][0] if self.registro else 0.0
            for t, fase, w, qd, qm, tau in self.registro:
                f.write(f"{t - t0:.3f},{fase},{w:.4f}," + ",".join(f"{x:.5f}" for x in np.r_[qd, qm, tau]) + "\n")
        err = [np.degrees(np.abs(qm - qd)[BRAZOS].max()) for _, _, w, qd, qm, _ in self.registro if w > 0.99]
        aviso(f"registro: {ruta}" + (f"; mayor error de seguimiento {max(err):.1f} grados" if err else ""))


def comprobar_robot_conf():
    sys.path.append(TELEOP)
    try:
        import config_robot
    except ImportError:
        sys.exit(f"no encuentro {TELEOP}/config_robot.py: con --robot, esto corre en el PC2 del G1")
    conf = config_robot.leer()
    manos = config_robot.manos(conf)                  # sale si robot.conf no es de este robot (MAC)
    if manos != "goma":
        sys.exit(f"robot.conf dice MANOS={manos}: esto es para el G1 de las manos de goma (.152)")
    aviso(f"{conf.get('NOMBRE', '?')}: MAC comprobada, MANOS=goma, IFACE={conf.get('IFACE', 'eth1')}")
    return conf.get("IFACE", "eth1")


def comprobar_modo():
    """Solo lectura: CheckMode (no Debug) y la FSM de la locomocion (501, Regular). Si no responden, no se sigue."""
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    msc = MotionSwitcherClient()
    msc.SetTimeout(2.0)
    msc.Init()
    codigo, modo = msc.CheckMode()
    aviso(f"CheckMode: {codigo} {modo}")
    if codigo != 0 or not isinstance(modo, dict) or not modo.get("name"):
        sys.exit("el robot no esta en la locomocion (CheckMode): ponlo de pie en Regular (R1+Y)")
    loco = LocoClient()
    loco.SetTimeout(2.0)
    loco.Init()
    codigo, fsm = loco.GetFsmId()
    aviso(f"FSM: {fsm} (GetFsmId {codigo})")
    if codigo != 0 or fsm != FSM_REGULAR:
        sys.exit(f"la FSM es {fsm}, no {FSM_REGULAR} (Regular, R1+Y)")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--etapa", choices=("espera", "toques", "golpes", "ritmo", "identificar"), required=True)
    ap.add_argument("--robot", action="store_true", help="el G1 real (dominio 0, IFACE de robot.conf), no el simulador")
    ap.add_argument("--plan", default=next((p for p in PLAN if os.path.exists(p)), PLAN[0]))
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
    ap.add_argument("--estirar", type=float, default=1.0, help="ritmo con --partitura: los tiempos de la partitura por "
                    "este factor (2: a la mitad de tempo; los golpes son los mismos)")
    ap.add_argument("--solo-alzadas", type=float, default=0.0, help="ritmo: ir a las alzadas del primer golpe de cada "
                    "mano, quedarse tantos s sin golpear y volver")
    ap.add_argument("--descanso", type=float, default=RITMO_DESCANSO, help="ritmo: s minimos quieta en la alzada entre "
                    "dos golpes de la misma mano")
    ap.add_argument("--dinamica-exp", type=float, default=1.0, help="con --dinamica: la bajada es --bajar / "
                    "velocity^esto (mas de 1: mas diferencia entre golpes suaves y fuertes)")
    ap.add_argument("--registro-hz", type=float, default=50.0, help="frecuencia del registro (como mucho 250)")
    ap.add_argument("--adelanto", type=float, default=0.0, help="s: consigna + adelanto * velocidad (0 = sin)")
    ap.add_argument("--max-error", type=float, default=MAX_ERROR, help="rad: la consigna, como mucho a esto de la "
                    "posicion medida en los brazos")
    ap.add_argument("--pasar", type=float, default=0.25, help="golpes: la consigna pasa del contacto esta fraccion "
                    "del camino de la alzada al contacto")
    ap.add_argument("--cambio-margen", type=float, default=CAMBIO_MARGEN, help="--martillo: al cambiar de tambor, la "
                    "consigna llega a la alzada nueva este tiempo (s) antes de empezar a bajar (la subida, mas rapida)")
    a = ap.parse_args()
    if a.lento < 1.0:
        sys.exit("--lento no puede ser menor que 1")
    if not 0.0 <= a.adelanto <= 0.3 or not 0.05 <= a.max_error <= 0.4 or not 0.0 <= a.pasar <= 0.6:
        sys.exit("--adelanto de 0 a 0.3 s, --max-error de 0.05 a 0.4 rad y --pasar de 0 a 0.6")
    if a.etapa == "ritmo":
        comprobar_ritmo(Bongo.GOLPE, a)
    plan = json.load(open(a.plan))
    c = plan["colocacion"]
    aviso(f"{'ROBOT' if a.robot else 'SIMULADOR'}, etapa {a.etapa}; plan {os.path.basename(a.plan)} ({plan['fecha']}): "
          f"bongo a {c['distancia']:.3f} m, {c['inclinacion']:+.1f} grados, lateral {c['lateral'] * 100:+.1f} cm")
    ejecutar_programa(Bongo(a, plan), a)


def ejecutar_programa(b, a):
    """Comprobaciones, la etapa y, pase lo que pase, la vuelta y el registro (tambien tocar_bongo_politica.py)."""
    if not b.preparar():
        b.informe_comprobar()
        os._exit(0)

    def señal(num, _):
        if b.volviendo:
            b.urgente = True
        b.parar = True
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, señal)
    try:
        try:
            b.ejecutar()
        except Vuelta as e:
            b.volver(str(e))
    except Urgente:
        b.soltar_ya()
    except Exception as e:                                    # un error del programa: volver igual
        aviso(f"ERROR: {e!r}")
        try:
            b.volviendo = False
            b.parar = False
            b.volver("error")
        except Urgente:
            b.soltar_ya()
    finally:
        aviso(f"fin: peso {b.peso:.2f}")
        b.guardar()
    os._exit(0)


if __name__ == "__main__":
    main()
