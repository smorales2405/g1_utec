#!/usr/bin/env python3
"""Martillo: corrige el plan con lo que se midio al tocarlo (simulacion: el --log de sim/sim_politica.py).

Con el martillo, el golpe de una mano llega a otro sitio segun lo que hace la otra mano en ese momento (en la
simulacion, el golpe 6 de la izquierda caia 2 cm mas afuera, cerca del aro: la derecha arranca hacia el grande y el
torso gira). Aqui:
1. cada contacto de cada mano (la fuerza pasa de 0 a mas) se empareja con su golpe de la partitura (en orden, por
   mano; el retraso de la partitura a los contactos, la mediana) y se mide donde tocan las puntas (el centro de las 4,
   en el marco del parche que toca: r hacia el robot, t a lo ancho) con el cuerpo entero del registro;
2. por mano y tambor, el sitio de referencia es la mediana de todos sus golpes; los golpes del compas (posicion 1-8)
   que caen, de media, a mas de --umbral mm de el reciben su propia postura, apuntando lo que les falta (IK de
   colocacion.tarea con la postura del plan como semilla), en plan["martillo"]["posturas"]["<mano>_<tambor>@<pos>"];
3. tambien el desfase de tiempo de cada posicion del compas (media, ms), en plan["martillo"]["desfase_ms"], para que
   tocar_bongo.py adelante o atrase esos golpes (--martillo).

    python3 analisis/martillo_corregir.py --plan plan_martillo.json --sim sim.csv \\
        --partitura Am_blancas_extendida_119bpm.json --desde 0 --hasta 16.2 --cuerpo cuerpo.json --salida plan2.json
"""
import argparse, json, os, sys
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [AQUI, BONGO, os.path.join(BONGO, "modelo")]
import colocacion as C        # noqa: E402
import cuerpo as CU           # noqa: E402
import plan_bongo as PB       # noqa: E402
import analizar_golpes as AG  # noqa: E402

LADOS = {"RIGHT": "der", "LEFT": "izq"}
TAMBORES = {"HEMBRA": "grande", "MACHO": "pequeno"}
SALTO_MAX = 15.0        # grados: una postura corregida que cambia mas que esto salta a otra postura del brazo: no vale


def contactos(x, c, lado, separacion=0.12):
    """Indices de las filas donde empieza cada contacto de esa mano."""
    F = x[:, c[f"{lado}_fuerza_N"]]
    t = x[:, 0]
    on, ultimo = [], -1.0
    for i in range(1, len(t)):
        if F[i] > 0 and F[i - 1] <= 0 and t[i] - ultimo > separacion:
            on.append(i)
        if F[i] > 0:
            ultimo = t[i]
    return on


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--plan", required=True, help="plan con 'martillo' (analisis/martillo.py --salida-plan)")
    ap.add_argument("--sim", help="--log de sim/sim_politica.py (sin el: solo --alzada-lateral)")
    ap.add_argument("--partitura", help="la partitura que se toco (con --sim o --registro)")
    ap.add_argument("--registro", help="en vez de --sim: el registro del robot (tocar_bongo_politica.py --martillo); "
                    "donde tocan sale de las juntas medidas (la pelvis desde las piernas, --cuerpo) y --manos, en el "
                    "cruce de las puntas con el plano del parche")
    ap.add_argument("--estirar", type=float, default=1.0, help="con --registro: el --estirar con el que se toco (los "
                    "desfases solo se corrigen con 1)")
    ap.add_argument("--desde", type=float, default=0.0)
    ap.add_argument("--hasta", type=float, default=None)
    ap.add_argument("--cuerpo", required=True, help="el cuerpo de trabajo del plan (como martillo.py --cuerpo)")
    ap.add_argument("--medido", default=os.path.join(C.RESULTADOS, "bongo_medido.json"))
    ap.add_argument("--manos", help="correccion de las manos (como martillo.py --manos): cada mano con el bongo movido "
                    "lo que corrige su mano")
    ap.add_argument("--umbral", type=float, default=10.0, help="mm: corregir las posiciones del compas que se desvian "
                    "mas que esto")
    ap.add_argument("--despues-ms", type=float, default=10.0, help="donde se mide: este tiempo despues del contacto")
    ap.add_argument("--alzada-lateral", type=float, nargs="+", default=None, metavar=("DER", "IZQ"),
                    help="mm: en el tambor que comparten (el pequeño), la alzada de cada mano tanto mas hacia su lado "
                    "(la derecha hacia el puente, la izquierda hacia fuera; un valor: las dos); se rehacen todas sus "
                    "posturas")
    ap.add_argument("--como", help="otro plan del martillo ya corregido (el de la simulacion): sus posturas por "
                    "posicion del compas (con el mismo desvio) y sus desfases, sin medir aqui")
    ap.add_argument("--centrar", action="store_true", help="ademas, que cada mano en cada tambor caiga de media donde "
                    "apunta el plan: su postura y las de sus posiciones del compas, movidas lo que se desvia su mediana")
    ap.add_argument("--centrar-max", type=float, default=1e9, help="con --centrar: mover como mucho tantos mm")
    ap.add_argument("--centrar-lados", nargs="+", default=["der", "izq"], help="con --centrar: que manos")
    ap.add_argument("--resolver", action="store_true", help="rehacer todas las posturas (tambien las del grande) "
                    "apuntando a sus mismos puntos del parche, con el bongo de --medido: para pasar un plan a un bongo "
                    "recolocado")
    ap.add_argument("--dedos", type=float, nargs=2, metavar=("DER", "IZQ"), help="girar las manos en el pequeño: hacia "
                    "donde apuntan los dedos (grados, como martillo.py --dedos); se rehacen sus posturas desde las de "
                    "ahora (el brazo cambia lo minimo)")
    ap.add_argument("--apuntar", nargs="+", default=[], metavar="CLAVE=R,T", help="otro punto (mm) para esas posturas "
                    "(p. ej. izq_pequeno=50,-30) al rehacerlas")
    ap.add_argument("--salto-max", type=float, default=None, help="grados: una postura corregida que cambia mas "
                    "que esto (por defecto 15) salta a otra postura del brazo y no vale (con la mano girada, 2026-12-10, la izquierda "
                    "cambiaba 15-17 grados para 8-12 mm)")
    ap.add_argument("--salida", required=True)
    a = ap.parse_args()
    if a.salto_max is not None:
        globals()["SALTO_MAX"] = a.salto_max
    plan = json.load(open(a.plan))
    mt = plan["martillo"]
    paso, n_compas = mt.get("paso_s", 60.0 / 119 / 2), mt.get("compas", 8)
    for clave_d, ang in mt.get("dedos_grados", {}).items():    # la orientacion de los dedos del plan (martillo.py --dedos)
        C.DEDOS_HACIA[tuple(clave_d.split("_"))] = (np.cos(np.radians(ang)), np.sin(np.radians(ang)))
    remapeo = mt.get("remapeo", {})

    # la partitura, con el remapeo del plan
    datos = json.load(open(a.partitura)) if a.partitura else []
    lista = datos["robots"]["unitree_g1_bongo"] if isinstance(datos, dict) else datos
    golpes = []
    for g in lista:
        ts = float(g["time_s"])
        if ts < a.desde - 1e-9 or (a.hasta is not None and ts > a.hasta + 1e-9):
            continue
        clave = f"{LADOS[g['hand'].upper()]}_{TAMBORES[g['action'].upper()]}"
        pos = int(round(ts / paso)) % n_compas + 1
        lado, tambor = remapeo.get(f"{clave}@{pos}", remapeo.get(clave, clave)).split("_")
        golpes.append(dict(t=ts, lado=lado, tambor=tambor, pos=int(round(ts / paso)) % n_compas + 1))
    golpes.sort(key=lambda g: g["t"])

    # la escena del plan y el registro
    C.GOLPE = "giro"
    C.iniciar()
    cj = json.load(open(a.cuerpo))
    cu = CU.Cuerpo(cj["reposo"])
    C.poner_cuerpo(np.array(cj["trabajo"]), cu.pelvis(cj["trabajo"]))
    PB.colocar(json.load(open(a.medido))["colocacion"])
    m, d = C.E["m"], C.E["d"]
    q0 = C.E["q0"].copy()
    reposo17 = np.array(cj["reposo"])[12:29]

    correccion = {lado: np.zeros(3) for lado in ("der", "izq")}
    if a.manos:
        mm_ = json.load(open(a.manos))
        correccion = {lado: np.array(mm_["manos"][lado]["desplazamiento_mundo_mm"]) / 1000 for lado in correccion}

    def ik_cerca(lado, tambor, base, objetivo):
        """IK de lado en tambor hacia objetivo (mm) desde la postura base; si salta a otra postura del brazo (mas de
        SALTO_MAX), prueba el objetivo 5 y 10 mm mas hacia el centro en r (2026-12-08: la izquierda en r = 60 saltaba
        a otra solucion y en r = 55 cambiaba 1-2 grados). -> (res, objetivo usado, cambio en grados)"""
        ultimo = (dict(ok=False, motivo="sin solucion"), objetivo, None)
        for dr in (0.0, -5.0, -10.0):
            obj = np.array(objetivo, float) + np.array([dr, 0.0])
            preparar(lado, tambor, base["q"])
            res = C.tarea(lado, "punto", [np.array(base["q"])], tambor=tambor, rt=(obj[0] / 1000, obj[1] / 1000),
                          solo_previas=True)
            if not res["ok"]:
                ultimo = (res, obj, None)
                continue
            cambio = float(np.degrees(np.abs(np.array(res["q"]) - np.array(base["q"]))).max())
            if cambio <= SALTO_MAX:
                return res, obj, cambio
            ultimo = (dict(ok=False, motivo=f"cambia el brazo {cambio:.0f} grados"), obj, cambio)
        return ultimo

    def preparar(lado, tambor, q_base):
        """La escena para la IK de lado: la otra mano en su reposo (como martillo.py), el bongo movido lo que corrige
        esa mano y la IK tirando hacia q_base."""
        PB.colocar(json.load(open(a.medido))["colocacion"], -correccion[lado])
        C.E["q0"][:] = q0
        otra = "izq" if lado == "der" else "der"
        C.E["q0"][C.mano(otra)["qadr"]] = reposo17[3:10] if otra == "izq" else reposo17[10:17]
        C.E["q0"][C.mano(lado, tambor)["qadr"]] = q_base
    pelvis0 = (m.body("pelvis").pos.copy(), m.body("pelvis").quat.copy())
    if (a.sim or a.registro) and not a.partitura:
        sys.exit("--sim y --registro necesitan --partitura")
    if a.sim:
        f = open(a.sim)
        cab = f.readline().strip().split(",")
        x = np.loadtxt(f, delimiter=",", ndmin=2)
    else:
        cab, x = [], np.zeros((0, 1))
    c = {k: i for i, k in enumerate(cab)}
    nombres = {m.joint(i).name for i in range(m.njnt)}
    juntas = [(m.joint(k[2:]).qposadr[0], c[k]) for k in cab if k.startswith("q_") and k[2:] in nombres]
    marco = {}
    d.qpos[:] = q0
    mujoco.mj_kinematics(m, d)
    for tb in ("grande", "pequeno"):              # el marco del parche (el bongo no se mueve)
        sid = m.site(f"centro_parche_{tb}").id
        n = d.site_xmat[sid].reshape(3, 3)[:, 2].copy()
        er = np.array([-1.0, 0, 0]) - (np.array([-1.0, 0, 0]) @ n) * n
        er /= np.linalg.norm(er)
        marco[tb] = (d.site_xpos[sid].copy(), er, np.cross(n, er))

    # 1. cada contacto, con su golpe y donde tocan las puntas
    medidos = []
    retrasos = []
    on = {lado: contactos(x, c, lado) if a.sim else [] for lado in ("der", "izq")}
    k = {"der": 0, "izq": 0}
    for g in golpes:
        if k[g["lado"]] >= len(on[g["lado"]]):
            continue
        i = on[g["lado"]][k[g["lado"]]]
        k[g["lado"]] += 1
        retrasos.append(x[i, 0] - g["t"])
        i = min(len(x) - 1, i + int(round(a.despues_ms / 1000 / (x[1, 0] - x[0, 0]))))
        fila = x[i]
        q = Rotation.from_euler("xyz", [fila[c["pelvis_roll"]], fila[c["pelvis_pitch"]], fila[c["pelvis_yaw"]]],
                                degrees=True).as_quat()
        CU.poner_pelvis(m, np.array([fila[c["pelvis_x"]], fila[c["pelvis_y"]], fila[c["pelvis_z"]]]),
                        np.array([q[3], q[0], q[1], q[2]]))
        d.qpos[:] = q0
        for adr, j in juntas:
            d.qpos[adr] = fila[j]
        mujoco.mj_kinematics(m, d)
        h = C.mano(g["lado"], g["tambor"])
        P = (d.xpos[h["cuerpo"]] + h["centros"] @ d.xmat[h["cuerpo"]].reshape(3, 3).T).mean(0)
        Cp, er, et = marco[g["tambor"]]
        medidos.append(dict(g, sim_t=fila[0], r=1000 * (P - Cp) @ er, tt=1000 * (P - Cp) @ et))
    if a.registro:                                    # el robot: el cruce de las puntas con el plano del parche
        tr, fase, _, qm, _, piernas = AG.leer(a.registro, piernas=True)
        qadr17 = np.array([m.joint(n_).qposadr[0] for n_ in PB.JUNTAS])
        cu_r = CU.Cuerpo(cj["reposo"])
        bajadas = {"der": [], "izq": []}
        i = 0
        while i < len(fase):
            p_ = fase[i].split("_")
            if len(p_) == 3 and p_[0] in bajadas and p_[2] == "baja":
                j = i
                while j < len(fase) and fase[j].startswith(f"{p_[0]}_{p_[1]}_"):
                    j += 1
                bajadas[p_[0]].append((p_[1], i, min(j + 30, len(fase))))
                i = j
            else:
                i += 1
        k = {"der": 0, "izq": 0}
        for g in golpes:
            if k[g["lado"]] >= len(bajadas[g["lado"]]):
                continue
            tb_, i0, i1 = bajadas[g["lado"]][k[g["lado"]]]
            k[g["lado"]] += 1
            if tb_ != g["tambor"]:
                sys.exit(f"registro: el golpe de {g['t']} s de la mano {g['lado']} fue al {tb_}, no al {g['tambor']}")
            h = C.mano(g["lado"], g["tambor"])
            Cp, er, et = marco[g["tambor"]]
            sid = m.site(f"centro_parche_{g['tambor']}").id
            cruce = None
            for i in range(i0, i1):
                CU.poner_pelvis(m, *cu_r.pelvis(np.r_[piernas[i], qm[i]]))
                d.qpos[:] = q0
                d.qpos[qadr17] = qm[i]
                mujoco.mj_kinematics(m, d)
                n_ = d.site_xmat[sid].reshape(3, 3)[:, 2]
                P = (d.xpos[h["cuerpo"]] + h["centros"] @ d.xmat[h["cuerpo"]].reshape(3, 3).T).mean(0) + correccion[g["lado"]]
                if (P - d.site_xpos[sid]) @ n_ - h["radios"].mean() <= 0:
                    cruce = (tr[i], P - d.site_xpos[sid])
                    break
            if cruce is None:
                print(f"  el golpe de {g['t']:.3f} s ({g['lado']}, {g['tambor']}) no llega al plano del parche")
                continue
            retrasos.append(cruce[0] - g["t"] * a.estirar)
            medidos.append(dict(g, sim_t=cruce[0] + a.despues_ms / 1000, r=1000 * cruce[1] @ er,
                                tt=1000 * cruce[1] @ et))
    CU.poner_pelvis(m, *pelvis0)
    d.qpos[:] = q0
    retraso = float(np.median(retrasos)) if retrasos else 0.0
    if a.sim or a.registro:
        print(f"{len(medidos)} golpes medidos de {len(golpes)} de la partitura; retraso {retraso:.3f} s")

    # 2. por mano y tambor: la referencia (mediana) y las posiciones del compas que se desvian
    posturas = mt["posturas"]
    nuevas, desvios = {}, {}
    for lado, tambor in sorted({(g["lado"], g["tambor"]) for g in medidos}):
        sel = [g for g in medidos if (g["lado"], g["tambor"]) == (lado, tambor)]
        ref = np.median([[g["r"], g["tt"]] for g in sel], axis=0)
        plan_rt = np.array(mt["puntos_mm"].get(f"{lado}_{tambor}", [np.nan, np.nan]), float)
        print(f"  {lado} en el {tambor}: {len(sel)} golpes, caen en r {ref[0]:+.0f} t {ref[1]:+.0f} mm "
              f"({np.hypot(*ref):.0f} mm del centro; el plan apuntaba a {plan_rt.tolist()})")
        corre = (ref - plan_rt) if a.centrar and lado in a.centrar_lados and np.isfinite(plan_rt).all() else np.zeros(2)
        if np.hypot(*corre) > a.centrar_max:
            corre = corre * a.centrar_max / np.hypot(*corre)

        def apuntar(clave_p, base, objetivo):
            """IK de clave_p hacia objetivo (mm) desde base; -> texto"""
            res, objetivo, cambio = ik_cerca(lado, tambor, base, objetivo)
            if not res["ok"]:
                return f" -> NO se puede apuntar a r {objetivo[0]:+.0f} t {objetivo[1]:+.0f}: {res.get('motivo')}"
            nuevas[clave_p] = dict(base, q=list(map(float, res["q"])), alzada=list(map(float, res["q_alzada"])),
                                   apunta_mm=objetivo.tolist())
            return f" -> apunta a r {objetivo[0]:+.0f} t {objetivo[1]:+.0f} ({cambio:.1f} grados de cambio)"
        if np.hypot(*corre) > 5.0:                    # --centrar: la postura de la mano y la de sus posiciones
            base = posturas[f"{lado}_{tambor}"]
            print(f"    centrar: {np.hypot(*corre):.0f} mm" + apuntar(f"{lado}_{tambor}", base,
                                                                   np.array(base.get("apunta_mm", plan_rt)) - corre))
        for pos in sorted({g["pos"] for g in sel}):
            pg = np.array([[g["r"], g["tt"]] for g in sel if g["pos"] == pos])
            media = pg.mean(0)
            dv = media - ref
            desvios[f"{lado}_{tambor}@{pos}"] = dv.tolist()
            txt = (f"    golpe {pos}: r {media[0]:+.0f} t {media[1]:+.0f} mm ({np.hypot(*media):.0f} del centro), "
                   f"{np.hypot(*dv):.0f} mm de la referencia (dispersion {pg.std(0).max():.0f})")
            ya = posturas.get(f"{lado}_{tambor}@{pos}")       # si ya tenia su postura, se corrige esa
            if ya and np.hypot(*dv) <= a.umbral and np.hypot(*corre) > 5.0:     # solo lo de --centrar
                txt += apuntar(f"{lado}_{tambor}@{pos}", ya, np.array(ya.get("apunta_mm", plan_rt)) - corre)
            elif np.hypot(*dv) > a.umbral and np.isfinite(plan_rt).all():
                dv = dv + corre
                objetivo = (np.array(ya["apunta_mm"]) if ya and "apunta_mm" in ya else plan_rt) - dv
                base = ya or posturas[f"{lado}_{tambor}"]
                res, objetivo, _ = ik_cerca(lado, tambor, base, objetivo)
                if res["ok"]:
                    nuevas[f"{lado}_{tambor}@{pos}"] = dict(q=list(map(float, res["q"])),
                                                            alzada=list(map(float, res["q_alzada"])),
                                                            apunta_mm=objetivo.tolist(), desvio_mm=dv.tolist())
                    cambio = np.degrees(np.abs(np.array(res["q"]) - np.array(base["q"]))).max()
                    txt += f" -> apunta a r {objetivo[0]:+.0f} t {objetivo[1]:+.0f} ({cambio:.1f} grados de cambio)"
                else:
                    txt += f" -> NO se puede apuntar a r {objetivo[0]:+.0f} t {objetivo[1]:+.0f}: {res.get('motivo')}"
            print(txt)

    # 2a. lo aprendido en otro plan (--como): las mismas posiciones del compas, con su desvio, y sus desfases
    if a.como:
        otro = json.load(open(a.como))["martillo"]
        for clave_p, x_ in otro["posturas"].items():
            if "@" not in clave_p or "desvio_mm" not in x_ or clave_p in nuevas:
                continue
            lado, resto = clave_p.split("_", 1)
            tambor = resto.split("@")[0]
            base = posturas[f"{lado}_{tambor}"]
            objetivo = np.array(mt["puntos_mm"][f"{lado}_{tambor}"], float) - np.array(x_["desvio_mm"])
            preparar(lado, tambor, base["q"])
            res = C.tarea(lado, "punto", [np.array(base["q"])], tambor=tambor,
                          rt=(objetivo[0] / 1000, objetivo[1] / 1000), solo_previas=True)
            if not res["ok"]:
                print(f"  {clave_p} (de {os.path.basename(a.como)}): NO sale: {res.get('motivo')}")
                continue
            nuevas[clave_p] = dict(q=list(map(float, res["q"])), alzada=list(map(float, res["q_alzada"])),
                                   apunta_mm=objetivo.tolist(), desvio_mm=list(x_["desvio_mm"]))
            cambio = np.degrees(np.abs(np.array(res["q"]) - np.array(base["q"]))).max()
            print(f"  {clave_p} (de {os.path.basename(a.como)}): apunta a r {objetivo[0]:+.0f} t {objetivo[1]:+.0f} "
                  f"({cambio:.1f} grados de cambio)")
        if not a.sim:
            mt["desfase_ms"] = dict(otro.get("desfase_ms", {}))
            mt["paso_s"], mt["compas"] = otro.get("paso_s", paso), otro.get("compas", n_compas)

    # 2b. las alzadas en el tambor compartido, separadas
    if a.dedos:
        for lado, ang in zip(("der", "izq"), a.dedos):
            C.DEDOS_HACIA[(lado, "pequeno")] = (np.cos(np.radians(ang)), np.sin(np.radians(ang)))
        mt["dedos_grados"] = {"der_pequeno": a.dedos[0], "izq_pequeno": a.dedos[1]}
    for x_ in a.apuntar:
        clave_p, rt_ = x_.split("=")
        destino = nuevas if clave_p in nuevas else posturas
        destino[clave_p]["apunta_mm"] = [float(v) for v in rt_.split(",")]
        if "@" not in clave_p:
            mt["puntos_mm"][clave_p] = destino[clave_p]["apunta_mm"]
    if a.alzada_lateral or a.resolver or a.dedos:
        lat = {"der": 0.0, "izq": 0.0}
        if a.alzada_lateral:
            lat = dict(zip(("der", "izq"), a.alzada_lateral * 2 if len(a.alzada_lateral) == 1 else a.alzada_lateral))
        C.ALZADA_LATERAL.update({("der", "pequeno"): lat["der"] / 1000, ("izq", "pequeno"): -lat["izq"] / 1000})
        for clave_p, x_ in list(posturas.items()) + list(nuevas.items()):
            lado, resto = clave_p.split("_", 1)
            tambor = resto.split("@")[0]
            if tambor != "pequeno" and not a.resolver:
                continue
            apunta = x_.get("apunta_mm") or mt["puntos_mm"][f"{lado}_{tambor}"]
            preparar(lado, tambor, x_["q"])
            res = C.tarea(lado, "punto", [np.array(x_["q"])], tambor=tambor, rt=(apunta[0] / 1000, apunta[1] / 1000),
                          solo_previas=True)
            if not res["ok"]:
                sys.exit(f"{clave_p}: con la alzada {lat[lado]:g} mm hacia su lado no sale: {res.get('motivo')}")
            cambio = np.degrees(np.abs(np.array(res["q_alzada"]) - np.array(x_["alzada"]))).max()
            x_.update(q=list(map(float, res["q"])), alzada=list(map(float, res["q_alzada"])),
                      alzada_lateral_mm=lat[lado])
            print(f"  {clave_p}: alzada {lat[lado]:g} mm hacia su lado ({cambio:.1f} grados de cambio)")
        C.ALZADA_LATERAL.clear()

    # 3. desfase de tiempo de cada posicion del compas
    desfase, previo = dict(mt.get("desfase_ms", {})), mt.get("desfase_ms", {})   # si ya los compensaba, se suman
    for pos in range(1, n_compas + 1):
        if a.registro and a.estirar != 1.0:
            break                                       # a otro tempo los desfases no valen: se quedan los del plan
        e = [(g["sim_t"] - a.despues_ms / 1000 - g["t"] * (a.estirar if a.registro else 1.0) - retraso) * 1000
             for g in medidos if g["pos"] == pos]
        if e:
            desfase[str(pos)] = float(np.mean(e)) + previo.get(str(pos), 0.0)
    print("  desfase por golpe del compas (ms; + = tarde; acumulado con el del plan): " + ", ".join(f"{p}: {v:+.0f}" for p, v in desfase.items()))

    for k_, v in nuevas.items():
        posturas[k_] = v
    mt.update(paso_s=paso, compas=n_compas, desfase_ms=desfase)
    if a.sim:
        mt.update(desvios_mm=desvios, corregido_con=os.path.basename(a.sim))
    json.dump(plan, open(a.salida, "w"), indent=1)
    print(f"{a.salida}: {len(nuevas)} posturas por posicion del compas")


if __name__ == "__main__":
    main()
