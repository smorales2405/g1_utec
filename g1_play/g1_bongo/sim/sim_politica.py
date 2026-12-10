#!/usr/bin/env python3
"""G1 .152 de pie con la politica de piernas (Loco-Split) y el bongo delante, en MuJoCo: los brazos por
rt/arm_reference, como en el robot con deploy.py --arms none --arm_input.

Es el simulador del paquete de la politica (G1_POLITICA, por defecto ~/Documents/g1_sim_goma_20261203_legs9500_
brazos2bc/...: scripts/sim2real/sim_robot_mujoco.py, el mismo deploy.py, las mismas politicas y la misma pose de reposo
que en el robot), sin cambiarlo, con lo mismo que su simular.sh (--quick_start --robot goma --measured_friction
--latency_ms 20 --max_cmd 0.3 0.2 0.3 --arms none). Solo cambia la escena, que se arma aqui (MjSpec) desde su modelo:
  - las manos de goma chocan con el bongo: un cuerpo <lado>_rubber_hand en el eslabon de la muñeca yaw, donde esta su
    malla, con la misma malla de colision (contype 2 / 8, como en modelo/g1_manos_goma.xml; no chocan con el cuerpo
    del robot, como en su modelo, para no cambiar su simulacion);
  - el stand con el bongo (modelo/bongo_stand.xml), con la altura y la inclinacion pedidas. Mientras el robot baja de
    la grua el bongo esta lejos; ESPERA_COLOCAR s despues de soltarlo, se pone donde se pidio respecto a la pelvis de
    pie (distancia, lateral y giro en su marco, como en el robot: el bongo se mide con la camara con el robot ya de
    pie con la politica).
El robot arranca y queda de pie solo (~8 s: modo debug, start, grua, A, soltar) y escribe "gantry released".

Cada contacto de una mano con el bongo se escribe al terminar: cuanto duro, su fuerza normal maxima, donde cayo
el centro de las puntas de los 4 dedos (r hacia el robot, t a lo ancho, en mm desde el centro del parche) y a que
velocidad llegaban las puntas al parche (en los 20 ms antes del contacto; en el robot, a 0.10 m/s algunos golpes no
sonaron). Los contactos que empiezan a menos de 0.2 s del anterior de la misma mano se juntan (la mano apoyada
rebota en el parche).
Con --log, cada 10 ms: la pelvis (posicion y roll / pitch / yaw), el torso, las 29 juntas (orden de rt/lowstate) y,
de cada mano, la altura minima de sus 4 puntas sobre su parche, (r, t) y la fuerza.

    ~/venvs/g1sim/bin/python sim/sim_politica.py --medido analisis/resultados/bongo_medido.json [--sin-visor]
                     [--distancia 0.56 --lateral 0 --altura 0 --inclinacion 35 --giro 0] [--log sim.csv]
                     [--segundos N] [--dominio 1] [--pagina] [--deploy-log deploy.npz]

Necesita el entorno de la politica (~/venvs/g1sim: mujoco 3.3.6, torch, unitree_sdk2py), no el python3 del sistema.
El programa que mueve los brazos (robot/tocar_bongo_politica.py) corre aparte, con el python3 del sistema, en el
dominio 1 en lo. No correr a la vez sim/sim_bongo.py (tambien usa el dominio 1).
"""
import argparse, json, os, sys, tempfile, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
MODELO = os.path.join(BONGO, "modelo")
sys.path[:0] = [BONGO, MODELO, os.path.join(BONGO, "analisis")]
import escena                  # noqa: E402
import colocacion as C         # noqa: E402

POLITICA = os.environ.get("G1_POLITICA", os.path.expanduser(
    "~/Documents/g1_sim_goma_20261203_legs9500_brazos2bc/g1_sim_goma_20261203_legs9500_brazos2bc"))
ESPERA_COLOCAR = 2.0            # s despues de soltar la grua
LEJOS = np.array([5.0, 0.0, 0.0])
TIPO_MANO = {"left": 2, "right": 8}            # contype de la mano: el bongo tiene conaffinity 11 (1 | 2 | 8)
MANOS = {"left": ("izq", "pequeno"), "right": ("der", "grande")}
NOMBRE = {"left": "mano izquierda", "right": "mano derecha"}


def absoluto(spec, carpeta):
    """Las rutas de mallas y texturas de un MjSpec, absolutas (la escena se escribe en otra carpeta)."""
    mallas = os.path.join(carpeta, spec.meshdir or "")
    texturas = os.path.join(carpeta, spec.texturedir or "")
    for me in spec.meshes:
        if me.file and not os.path.isabs(me.file):
            me.file = os.path.normpath(os.path.join(mallas, me.file))
    for tx in spec.textures:
        if tx.file and not os.path.isabs(tx.file):
            tx.file = os.path.normpath(os.path.join(texturas, tx.file))
    spec.meshdir = spec.texturedir = ""


def construir_escena(politica, altura, inclinacion, destino):
    """Su modelo del G1 (models/g1_utec_goma.xml) con las manos de goma que chocan y el bongo, en destino (xml)."""
    s = mujoco.MjSpec.from_file(os.path.join(politica, "models", "g1_utec_goma.xml"))
    absoluto(s, os.path.join(politica, "models"))
    for lado, signo in (("left", 1.0), ("right", -1.0)):
        mano = s.body(f"{lado}_wrist_yaw_link").add_body(name=f"{lado}_rubber_hand", pos=[0.041, 0.003 * signo, 0.0])
        mano.add_geom(name=f"{lado}_mano_colision", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"utec_{lado}_rubber_hand",
                      contype=TIPO_MANO[lado], conaffinity=0, group=3, density=0.0, rgba=[0.9, 0.5, 0.1, 0.35])
    b = mujoco.MjSpec.from_file(escena.MJCF_BONGO)
    b.default.name = "bongo"           # si no, su clase principal queda sin nombre en el xml y no se puede leer
    absoluto(b, MODELO)
    for cuerpo in b.bodies:           # sin masa: el stand esta fijo, y el simulador suma todas las masas como peso
        cuerpo.mass, cuerpo.inertia = 0.0, [0.0, 0.0, 0.0]   # del robot (grua, pies) y su centro de masas (correas)
    b.body("bongo_base").pos = LEJOS
    b.body("bongo_base").quat = escena._giro(0.0)
    b.body("bongo_link2").pos = [0.0, 0.0, escena.Z_EJE0 + altura]
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.array([0.0, 1.0, 0.0]), np.radians(inclinacion))
    b.body("bongo_link3").quat = q
    s.worldbody.add_frame().attach_body(b.body("bongo_base"), "", "")
    s.compile()
    with open(destino, "w") as f:
        f.write(s.to_xml())
    return destino


def rpy(R):
    return np.degrees([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])])


def preparar_clase(g1_sim, a, fin):
    """La clase del robot simulado de su g1_sim, con el bongo, los contactos de las manos y el registro."""

    class RobotBongo(g1_sim.SimRobotG1):
        def __init__(self, *args, **kw):
            self.listo = False
            super().__init__(*args, **kw)
            m = self.model
            self.base = m.body("bongo_base").id
            bongo = {self.base} | {i for i in range(m.nbody) if m.body_rootid[i] == self.base or
                                   m.body(i).name.startswith("bongo_")}
            self.bongo_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in bongo}
            self.mano_geom = {m.geom(f"{lado}_mano_colision").id: lado for lado in MANOS}
            self.parche = {t: (m.geom(f"parche_{t}").id, m.site(f"centro_parche_{t}").id) for t in escena.TAMBORES}
            mujoco.mj_kinematics(m, self.check)
            self.geo = {lado: C.geometria_mano(m, self.check, lado) for lado in MANOS}
            self.colocado, self.t_suelta, self.activos, self.resumen = False, None, {}, {}
            self.alturas = {lado: [] for lado in MANOS}       # (t, altura de las puntas) de los ultimos 20 ms
            self.ultimo = {}                                  # par -> fin del ultimo contacto (para juntarlos)
            self.inicio_reloj = time.monotonic()
            self.f_reg = None
            if a.log:
                self.f_reg = open(a.log, "w")
                cab = ["t", "colocado"] + [f"pelvis_{k}" for k in ("x", "y", "z", "roll", "pitch", "yaw")]
                cab += [f"torso_{k}" for k in ("x", "y", "z", "roll", "pitch", "yaw")]
                cab += [f"q_{n}" for n in g1_sim.MOTOR_JOINTS]
                for lado in MANOS:
                    cab += [f"{MANOS[lado][0]}_{k}" for k in ("altura_mm", "r_mm", "t_mm", "fuerza_N")]
                self.f_reg.write(",".join(cab) + "\n")
            self.n_paso = 0
            self.listo = True

        def reset(self):
            super().reset()
            if getattr(self, "listo", False):
                self.model.body_pos[self.base] = LEJOS
                self.colocado, self.t_suelta = False, None
                mujoco.mj_forward(self.model, self.data)

        def colocar_bongo(self):
            m, d = self.model, self.data
            x0, y0, yaw = d.qpos[0], d.qpos[1], self.yaw()
            c, s = np.cos(yaw), np.sin(yaw)
            m.body_pos[self.base] = [x0 + c * a.distancia - s * a.lateral, y0 + s * a.distancia + c * a.lateral, 0.0]
            m.body_quat[self.base] = escena._giro(a.giro + np.degrees(yaw))
            mujoco.mj_forward(m, d)
            self.colocado = True
            p = d.xpos[self.pelvis]
            r = rpy(d.xmat[self.pelvis].reshape(3, 3))
            print(f"t = {d.time:5.1f} s  bongo colocado a {a.distancia:.3f} m de la pelvis, lateral {a.lateral * 100:+.1f} "
                  f"cm, giro {a.giro:+.1f}, inclinacion {a.inclinacion:+.1f}, altura {a.altura * 1000:+.0f} mm; pelvis "
                  f"a {p[2]:.3f} m, roll {r[0]:+.2f} pitch {r[1]:+.2f} grados. " + escena.describir(m, d), flush=True)

        def puntas(self, lado):
            """Altura minima de las 4 puntas sobre el parche de esa mano (m) y (r, t) del centro de las puntas."""
            d, g = self.data, self.geo[lado]
            gid, sid = self.parche[MANOS[lado][1]]
            b = g["cuerpo"]
            P = d.xpos[b] + g["centros"] @ d.xmat[b].reshape(3, 3).T
            c, R = d.site_xpos[sid], d.site_xmat[sid].reshape(3, 3)
            n = R[:, 2]
            h = (P - c) @ n - g["radios"]
            yaw = self.yaw()
            hacia = -np.array([np.cos(yaw), np.sin(yaw), 0.0])          # hacia el robot
            er = hacia - (hacia @ n) * n
            er /= np.linalg.norm(er)
            et = np.cross(n, er)
            rel = (P - np.outer(g["radios"], n)).mean(0) - c
            return h.min(), rel @ er, rel @ et

        def step(self, push=np.zeros(2)):
            super().step(push)
            if not self.listo:
                return
            m, d = self.model, self.data
            self.n_paso += 1
            if a.segundos and time.monotonic() - self.inicio_reloj > a.segundos:
                fin()
                raise KeyboardInterrupt
            if not self.colocado:
                if self.cmd_received and not self.gantry:
                    self.t_suelta = d.time if self.t_suelta is None else self.t_suelta
                    if d.time - self.t_suelta > ESPERA_COLOCAR:
                        self.colocar_bongo()
                return
            fuerzas, f6 = {lado: 0.0 for lado in MANOS}, np.zeros(6)
            ahora = set()
            for lado in MANOS:
                hist = self.alturas[lado]
                hist.append((d.time, self.puntas(lado)[0]))
                while hist and hist[0][0] < d.time - 0.02:
                    hist.pop(0)
            for i in range(d.ncon):
                c = d.contact[i]
                for gm, go in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                    if gm in self.mano_geom and go in self.bongo_geoms:
                        lado = self.mano_geom[gm]
                        mujoco.mj_contactForce(m, d, i, f6)
                        par = (lado, m.geom(go).name or m.body(m.geom_bodyid[go]).name)
                        ahora.add(par)
                        fuerzas[lado] += abs(f6[0])
                        if par not in self.activos:
                            hist = self.alturas[lado]
                            v = (hist[0][1] - hist[-1][1]) / max(hist[-1][0] - hist[0][0], 1e-9)
                            previo = self.ultimo.pop(par, None)
                            if previo is not None and d.time - previo[0] < 0.2:
                                self.activos[par] = previo[1]        # la mano rebota: el mismo contacto
                            else:
                                self.activos[par] = dict(t0=d.time, fmax=0.0, donde=None, v=v)
                        act = self.activos[par]
                        if abs(f6[0]) >= act["fmax"]:
                            act["fmax"] = abs(f6[0])
                            act["donde"] = self.puntas(lado)
            for par in list(self.activos):
                if par not in ahora:
                    self.ultimo[par] = (d.time, self.activos.pop(par))
            for par in list(self.ultimo):
                fin_, act = self.ultimo[par]
                if d.time - fin_ >= 0.2:                     # el contacto termino de verdad
                    del self.ultimo[par]
                    h, r, t = act["donde"]
                    print(f"t = {d.time:6.2f} s  contacto {NOMBRE[par[0]]} - {par[1]}: {1000 * (fin_ - act['t0']):.0f} ms, "
                          f"{act['fmax']:.1f} N, llegando a {act['v']:.2f} m/s; puntas en r {1000 * r:+.0f} t "
                          f"{1000 * t:+.0f} mm ({1000 * np.hypot(r, t):.0f} mm del centro), la mas baja {1000 * h:+.1f} mm",
                          flush=True)
                    n, fm = self.resumen.get(par, (0, 0.0))
                    self.resumen[par] = (n + 1, max(fm, act["fmax"]))
            if self.f_reg is not None and self.n_paso % max(1, round(0.01 / self.dt)) == 0:
                fila = [d.time, 1.0]
                for cuerpo in (self.pelvis, self.torso):
                    fila += list(d.xpos[cuerpo]) + list(rpy(d.xmat[cuerpo].reshape(3, 3)))
                fila += list(d.qpos[self.qadr])
                for lado in MANOS:
                    h, r, t = self.puntas(lado)
                    fila += [1000 * h, 1000 * r, 1000 * t, fuerzas[lado]]
                self.f_reg.write(",".join(f"{v:.5g}" for v in fila) + "\n")
                if self.n_paso % 500 == 0:
                    self.f_reg.flush()

    return RobotBongo


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--politica", default=POLITICA, help="carpeta del paquete de simulacion de la politica")
    ap.add_argument("--medido", help="bongo_medido.json (analisis/medir_bongo.py): la colocacion medida")
    ap.add_argument("--distancia", type=float, default=0.56)
    ap.add_argument("--lateral", type=float, default=0.0)
    ap.add_argument("--altura", type=float, default=0.0)
    ap.add_argument("--inclinacion", type=float, default=35.0)
    ap.add_argument("--giro", type=float, default=0.0)
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--sin-visor", action="store_true")
    ap.add_argument("--pagina", action="store_true", help="abrir tambien su pagina de control en el navegador")
    ap.add_argument("--segundos", type=float, default=0.0, help="terminar a los N s (reloj); 0 = con Ctrl-C")
    ap.add_argument("--log", help="registro csv cada 10 ms")
    ap.add_argument("--deploy-log", help="--log de deploy.py (npz)")
    ap.add_argument("--latencia-ms", type=float, default=20.0, help="retraso de rt/lowcmd a los motores (su simular.sh: "
                    "20; con 70, el brazo va con el retraso medido en el robot, 0.11 s)")
    ap.add_argument("--deploy-args", default="", help="mas argumentos de deploy.py (p. ej. '--sin_voz --arm_speed 5' "
                    "con el paquete g1_split_*_legsimp10000)")
    a = ap.parse_args()
    if a.medido:
        col = json.load(open(a.medido))["colocacion"]
        a.distancia, a.lateral, a.inclinacion, a.giro = col["distancia"], col["lateral"], col["inclinacion"], col["giro"]
        a.altura = max(0.0, col["altura"])
    scripts = os.path.join(a.politica, "scripts", "sim2real")
    if not os.path.isfile(os.path.join(scripts, "sim_robot_mujoco.py")):
        sys.exit(f"no encuentro el simulador de la politica en {scripts} (--politica o G1_POLITICA)")
    xml = construir_escena(a.politica, a.altura, a.inclinacion,
                           os.path.join(tempfile.mkdtemp(prefix="g1_bongo_politica_"), "escena.xml"))
    print(f"escena: {xml}", flush=True)
    sys.path.insert(0, scripts)
    os.environ.setdefault("G1_HANDS", "goma")
    import g1_sim
    import sim_robot_mujoco as srm
    robots = []

    def fin():
        r = robots[0] if robots else None
        if r is None:
            return
        if r.f_reg is not None:
            r.f_reg.flush()
        print("contactos de las manos con el bongo (veces, fuerza maxima): " + (", ".join(
            f"{NOMBRE[l]} - {g} {n} ({f:.0f} N)" for (l, g), (n, f) in sorted(r.resumen.items())) or "ninguno"), flush=True)

    Clase = preparar_clase(g1_sim, a, fin)

    def crear(*args, **kw):
        robots.append(Clase(*args, **kw))
        return robots[-1]

    srm.MODELS["goma"] = xml
    srm.SimRobotG1 = crear
    sys.argv = ["sim_robot_mujoco.py", "--quick_start", "--robot", "goma", "--measured_friction", "--latency_ms", f"{a.latencia_ms:g}",
                "--rest_pose", os.path.join(a.politica, "data", "pose_reposo.json"), "--max_cmd", "0.3", "0.2", "0.3",
                "--domain", str(a.dominio), "--arms", "none"]
    sys.argv += [] if a.pagina else ["--no_browser"]
    sys.argv += ["--no_viewer"] if a.sin_visor else []
    sys.argv += ["--deploy_log", os.path.abspath(a.deploy_log)] if a.deploy_log else []
    sys.argv += [f"--deploy_args={a.deploy_args}"] if a.deploy_args else []   # con = (empieza por --)
    try:
        srm.main()
    finally:
        if not a.segundos:
            fin()


if __name__ == "__main__":
    main()
