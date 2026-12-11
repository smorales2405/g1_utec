#!/usr/bin/env python3
"""El martillo de bongo (partitura "extendida"): las dos manos tocan los dos tambores, alternando cada 0.252 s.
Geometria y plan.

1. Para cada mano (der, izq) y tambor (grande, pequeno), en una cuadricula de puntos del parche (r: desde el centro
   hacia el robot; t: a lo ancho, positivo hacia la derecha del robot), la postura de contacto y la de alzada
   (colocacion.tarea: las 4 puntas en el parche y dentro del disco, la palma levantada, sin choques; la alzada, como el
   golpe que gira). La otra mano, mientras, en su pose de reposo. Solo se llega al tambor del otro lado en su mitad del
   puente (2026-12-07).
2. Parejas en el mismo parche: la distancia entre las dos manos (y los dos brazos) en las fases en que coinciden.
3. Un compas del martillo, con las mejores parejas de cada tambor: cada mano baja de su alzada pasando el contacto
   (GOLPE["pasar"]) y sube hacia la alzada de su golpe siguiente. Al volver del grande al pequeño, las dos manos se
   cruzan (la derecha pasa sobre la izquierda, que toca el grande; luego la izquierda sobre la derecha, que ya toca el
   pequeño): esa vuelta pasa por un punto de paso ALTO_PASO mas arriba. En cada instante, la distancia entre manos y
   entre brazos, y los choques con el bongo o el cuerpo (salvo las puntas con los parches).
4. Con --plan, el plan del martillo (--salida-plan): el plan dado (caminos de ida y vuelta) y, en "martillo", las
   posturas de cada mano en cada tambor y los puntos de paso de la vuelta.

La escena es la del plan (plan_bongo.py): el bongo medido, el cuerpo de trabajo (--cuerpo) y, con --manos, cada mano
con el bongo movido lo que corrige su mano.

    python3 analisis/martillo.py --cuerpo analisis/resultados/cuerpo_robot_politica.json \\
        --manos analisis/resultados/correccion_manos_politica_noche.json [--reusar geometria.json] \\
        [--plan analisis/resultados/plan_politica.json --salida-plan analisis/resultados/plan_martillo.json]
"""
import argparse, itertools, json, os, sys, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [AQUI, BONGO, os.path.join(BONGO, "modelo")]
import colocacion as C        # noqa: E402
import cuerpo as CU           # noqa: E402
import plan_bongo as PB       # noqa: E402

# cuadricula de puntos (mm): r desde el centro hacia el robot, t a lo ancho (+ hacia la derecha del robot)
PUNTOS_R = {"pequeno": (0, 20, 40, 60), "grande": (20, 40, 60, 80)}
PUNTOS_T = (-60, -45, -30, -15, 0, 15, 30, 45, 60)
# el martillo, un compas (8 golpes, uno cada PASO s): mano y tambor de cada golpe
PASO = 60.0 / 119 / 2
COMPAS = [("der", "pequeno"), ("izq", "pequeno"), ("der", "pequeno"), ("izq", "pequeno"), ("der", "pequeno"),
          ("izq", "pequeno"), ("der", "grande"), ("izq", "grande")]
# adaptado (2026-12-07, elegido por el usuario): la izquierda no va al grande (las manos se cruzarian al volver); su
# golpe 8 suena en el pequeño. La derecha toca el pequeño (mitad del puente) y el grande (mitad del puente).
COMPAS_ADAPTADO = COMPAS[:7] + [("izq", "pequeno")]
REMAPEO_ADAPTADO = {"izq_grande": "izq_pequeno"}
# opcion B (2026-12-10): ademas, los golpes 3 y 5 de la derecha (suaves, en la partitura en el pequeño) van al grande;
# en el pequeño la derecha solo da el golpe 1 y la izquierda tiene el parche casi para ella
COMPAS_B = COMPAS[:2] + [("der", "grande"), ("izq", "pequeno"), ("der", "grande"), ("izq", "pequeno"),
                         ("der", "grande"), ("izq", "pequeno")]
REMAPEO_B = {"izq_grande": "izq_pequeno", "der_pequeno@3": "der_grande", "der_pequeno@5": "der_grande"}
# cada mano en su tambor (2026-12-10, elegido por el usuario): la derecha siempre en el grande y la izquierda siempre en
# el pequeño; sin saltos (con la opcion B, el golpe 1 de la derecha, que venia del grande, entraba de lado y no sonaba)
# ni parche compartido. Suenan 4 y 4 por compas (la partitura: 6 en el pequeño y 2 en el grande)
COMPAS_PROPIO = [("der", "grande"), ("izq", "pequeno")] * 4
REMAPEO_PROPIO = {"izq_grande": "izq_pequeno", "der_pequeno": "der_grande"}
# los golpes abiertos de la partitura (los demas, suaves), por mano y posicion del compas: con --punto mixto, en el borde
ABIERTOS = {"der": (1, 7), "izq": (8,)}
ABIERTOS_TXT = "1 y 7 de la derecha y 8 de la izquierda"
GOLPE = dict(bajar=0.15, subir=0.30, pasar=0.6)        # el golpe abierto de ahora: acelera al bajar, rebota al subir
MEJORES = 4                                            # parejas de cada tambor que se prueban en el compas
ALTO_PASO = 0.12                                       # m: el punto de paso de la vuelta, sobre la mitad del camino


def trayectoria(postura, via, lado, t, golpe=GOLPE):
    """Postura (7) de la mano lado en el instante t del compas (y el principio del siguiente). postura[(lado, tambor)]
    = (contacto, alzada); via[(lado, desde, hacia)] = punto de paso al cambiar de tambor (o nada: directo)."""
    golpes = [(k * PASO, tb) for k, (l_, tb) in enumerate(COMPAS + COMPAS[:2]) if l_ == lado]
    for j, (t0, tb) in enumerate(golpes):
        qc, qa = postura[(lado, tb)]
        abajo = qc + golpe["pasar"] * (qc - qa)
        sig_tb = golpes[j + 1][1] if j + 1 < len(golpes) else tb
        siguiente = postura[(lado, sig_tb)][1]
        u = t - t0
        if u < 0:
            return qa
        if u <= golpe["bajar"]:
            return qa + (abajo - qa) * (u / golpe["bajar"]) ** 2
        libre = (golpes[j + 1][0] - t0 if j + 1 < len(golpes) else 2 * PASO) - golpe["bajar"]
        w = u - golpe["bajar"]
        v = via.get((lado, tb, sig_tb))
        if v is None:
            if w <= golpe["subir"]:
                return abajo + (siguiente - abajo) * (1 - (1 - w / golpe["subir"]) ** 2)
        elif w <= libre:                                # por el punto de paso: subir rapido, bajar suave
            if w <= libre / 2:
                return abajo + (v - abajo) * (1 - (1 - w / (libre / 2)) ** 2)
            s = (w - libre / 2) / (libre / 2)
            return v + (siguiente - v) * (0.5 - 0.5 * np.cos(np.pi * s))
        if j + 1 == len(golpes) or t < golpes[j + 1][0]:
            return siguiente
    return postura[(lado, golpes[-1][1])][1]


def radio_puntas(m, d, q0, lado, tambor, q, centro=False):
    """La punta mas lejana del centro del parche (mm, en el plano del parche) con la mano lado en la postura q (con
    centro=True, tambien el centro de las 4 puntas)."""
    h = C.mano(lado, tambor)
    d.qpos[:] = q0
    d.qpos[h["qadr"]] = q
    mujoco.mj_kinematics(m, d)
    sid = m.site(f"centro_parche_{tambor}").id
    n = d.site_xmat[sid].reshape(3, 3)[:, 2]
    er = np.array([-1.0, 0, 0]) - (np.array([-1.0, 0, 0]) @ n) * n
    er /= np.linalg.norm(er)
    et = np.cross(n, er)
    P = d.xpos[h["cuerpo"]] + h["centros"] @ d.xmat[h["cuerpo"]].reshape(3, 3).T - d.site_xpos[sid]
    if centro:
        return float(np.hypot(P @ er, P @ et).max() * 1000), float(np.hypot((P @ er).mean(), (P @ et).mean()) * 1000)
    return float(np.hypot(P @ er, P @ et).max() * 1000)


def distancia_geoms(m, d, a, b, maximo=0.2):
    """Distancia minima entre dos listas de geoms (m; negativa si se penetran)."""
    ft = np.zeros(6)
    return min(mujoco.mj_geomDistance(m, d, i, j, maximo, ft) for i in a for j in b)


def compas(m, d, postura, via, hd, hi, golpe=GOLPE):
    """Un compas: distancia minima entre manos y entre brazos (m), cuando, y los choques con el bongo o el cuerpo."""
    parches = [m.geom("parche_grande").id, m.geom("parche_pequeno").id]
    mano_d, mano_i = hd["mano_geoms"], hi["mano_geoms"]
    brazo_d, brazo_i = C.E["manos"]["der"]["geoms"], C.E["manos"]["izq"]["geoms"]
    excepto = {frozenset((g, pc)) for g in mano_d + mano_i for pc in parches}
    dm = db = 1.0
    cuando, choques = None, []
    for tt in np.arange(0.0, 8 * PASO + 0.6, 0.01):
        d.qpos[:] = C.E["q0"]
        d.qpos[hd["qadr"]] = trayectoria(postura, via, "der", tt, golpe)
        d.qpos[hi["qadr"]] = trayectoria(postura, via, "izq", tt, golpe)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        x_m, x_b = distancia_geoms(m, d, mano_d, mano_i), distancia_geoms(m, d, brazo_d, brazo_i)
        if min(x_m, x_b) < min(dm, db):
            cuando = tt
        dm, db = min(dm, x_m), min(db, x_b)
        ch = C.comprobar_choques(excepto)
        if ch and len(choques) < 4:
            choques.append(f"{tt:.2f} s: {ch[0]}")
    return dm, db, cuando, choques


def punto_de_paso(m, d, lado, desde, hacia, q17_base):
    """La postura de lado con la mano ALTO_PASO por encima de la mitad entre sus alzadas desde y hacia."""
    qadr = np.array([m.joint(n).qposadr[0] for n in PB.JUNTAS])
    sl = PB.LADO[lado]
    pos = []
    for q7 in (desde, hacia):
        q = q17_base.copy()
        q[sl] = q7
        d.qpos[:] = C.E["q0"]
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        pos.append(d.site(PB.SITIO[lado]).xpos.copy())
    objetivo = (pos[0] + pos[1]) / 2 + np.array([0.0, 0.0, ALTO_PASO])
    q = q17_base.copy()
    q[sl] = (desde + hacia) / 2
    q, err = PB.ik_posicion(m, d, qadr, q, lado, objetivo)
    return q[sl], err


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--medido", default=os.path.join(C.RESULTADOS, "bongo_medido.json"))
    ap.add_argument("--cuerpo", required=True)
    ap.add_argument("--manos", help="correccion de las manos (como plan_bongo.py --manos)")
    ap.add_argument("--reusar", help="la geometria de una vez anterior (su --salida): no se rehace la cuadricula")
    ap.add_argument("--salida", default=os.path.join(C.RESULTADOS, "martillo_geometria.json"))
    ap.add_argument("--plan", help="plan de plan_bongo.py (los caminos de ida y vuelta) para --salida-plan")
    ap.add_argument("--salida-plan", help="el plan del martillo (con --plan)")
    ap.add_argument("--puntos", nargs="+", help="el martillo adaptado con estos puntos (r,t en mm): DER_PEQ IZQ_PEQ "
                    "DER_GRANDE (p. ej. 40,45 60,-45 20,-60) en vez del de mas espacio; con --variante propio, DER_GRANDE "
                    "IZQ_PEQ")
    ap.add_argument("--dedos", type=float, nargs=2, metavar=("DER", "IZQ"), help="en el pequeño, hacia donde apuntan "
                    "los dedos de cada mano (grados en el plano del parche: 0 hacia el robot, 180 hacia fuera, +90 hacia "
                    "+t); de mas de lado ocupan menos ancho (2026-12-08: der -115, izq 135)")
    ap.add_argument("--variante", choices=("adaptado", "b", "propio"), default="adaptado", help="el martillo adaptado "
                    "(la izquierda siempre en el pequeño), la opcion B (ademas, la derecha da los golpes 3 y 5 en el "
                    "grande) o propio (cada mano siempre en su tambor, en el punto con las puntas mas centradas)")
    ap.add_argument("--punto", choices=("centro", "borde", "mixto"), default="centro", help="--variante propio: "
                    "centro (las puntas mas centradas de la cuadricula), borde (las posturas del borde de abajo de --plan, "
                    "el de plan_bongo.py --borde: resuena mas; 2026-12-04, en el centro caia 20 dB en 32-39 ms, cerca del "
                    "borde en 54-80) o mixto (como la partitura: los abiertos, golpes %s, en el borde de --plan-borde; los "
                    "suaves en el centro)" % ABIERTOS_TXT)
    ap.add_argument("--plan-borde", help="--punto mixto: el plan de plan_bongo.py del que salen las posturas del borde "
                    "(hecho con el cuerpo y las manos de los golpes en el borde; por defecto --plan). Las del centro se "
                    "buscan desde su postura del centro (la misma familia de posturas del brazo: en el robot, el plan del "
                    "borde y el de la espera salian a 50-55 grados y el paso del centro al borde pedia 69); --plan, el de "
                    "la ida y la vuelta, conviene que sea este mismo")
    ap.add_argument("--exacto", action="store_true", help="el plan del martillo exacto (las dos manos en los dos "
                    "tambores; se cruzan), no el adaptado")
    a = ap.parse_args()
    if a.puntos and len(a.puntos) != (2 if a.variante == "propio" else 3):
        sys.exit("--puntos: DER_PEQ IZQ_PEQ DER_GRANDE (con --variante propio, DER_GRANDE IZQ_PEQ)")
    if a.puntos and a.variante == "propio":
        a.puntos = ["0,0", a.puntos[1], a.puntos[0]]     # el orden de siempre; DER_PEQ no se usa
    med = json.load(open(a.medido))
    col = med["colocacion"]
    print(f"bongo medido ({med['captura']}): {col['distancia']:.3f} m, {col['inclinacion']:+.1f} grados, lateral "
          f"{col['lateral'] * 100:+.1f} cm, giro {col['giro']:+.1f}")
    C.GOLPE = "giro"
    C.iniciar()
    if a.dedos:
        for lado, ang in zip(("der", "izq"), a.dedos):
            C.DEDOS_HACIA[(lado, "pequeno")] = (np.cos(np.radians(ang)), np.sin(np.radians(ang)))
    cj = json.load(open(a.cuerpo))
    cu = CU.Cuerpo(cj["reposo"])
    C.poner_cuerpo(np.array(cj["trabajo"]), cu.pelvis(cj["trabajo"]))
    correccion = {lado: np.zeros(3) for lado in ("der", "izq")}
    if a.manos:
        mm = json.load(open(a.manos))
        correccion = {lado: np.array(mm["manos"][lado]["desplazamiento_mundo_mm"]) / 1000 for lado in correccion}
    m, d = C.E["m"], C.E["d"]
    hd, hi = C.mano("der"), C.mano("izq")
    q0 = C.E["q0"].copy()
    qadr17 = np.array([m.joint(n).qposadr[0] for n in PB.JUNTAS])

    # 1. cada mano en cada tambor, en la cuadricula
    res = {}
    if a.variante == "propio" and a.punto == "borde":
        if not (a.plan and a.salida_plan):
            sys.exit("--punto borde: hacen falta --plan (sus posturas del borde) y --salida-plan")
        PB.colocar(col)
        return propio(a, m, d, q0, col, correccion, res, hd, hi)
    if a.reusar:
        for k, x in json.load(open(a.reusar))["puntos"].items():
            lado, tambor, r, t = k.split("_")
            res[(lado, tambor, int(r), int(t))] = x
        print(f"  la cuadricula de {a.reusar}")
    else:
        t0 = time.time()
        reposo17 = np.array(cj["reposo"])[12:29]
        solo = None                                    # con --puntos, solo esos puntos (mucho mas rapido)
        if a.puntos:
            dp, ip, dg = [tuple(int(v) for v in p.split(",")) for p in a.puntos]
            solo = {("izq", "pequeno", *ip), ("der", "grande", *dg)} | (set() if a.variante == "propio"
                                                                          else {("der", "pequeno", *dp)})
            for tb_, rr in (("pequeno", dp[0]), ("pequeno", ip[0]), ("grande", dg[0])):
                if rr not in PUNTOS_R[tb_]:
                    PUNTOS_R[tb_] = tuple(sorted(set(PUNTOS_R[tb_]) | {rr}))
            PUNTOS_T_ = set(PUNTOS_T) | {dp[1], ip[1], dg[1]}
            globals()["PUNTOS_T"] = tuple(sorted(PUNTOS_T_))
        semilla = {}                                   # --punto mixto: el centro, en la familia de posturas del borde
        if a.variante == "propio" and a.punto == "mixto":
            pb = json.load(open(a.plan_borde or a.plan))
            semilla = {lado: np.array(pb["manos"][lado]["centro"]["q"]) for lado in ("der", "izq")}
        for lado in ("der", "izq"):
            PB.colocar(col, -correccion[lado])
            otra = C.mano("izq" if lado == "der" else "der")
            C.E["q0"][:] = q0
            C.E["q0"][otra["qadr"]] = reposo17[3:10] if lado == "der" else reposo17[10:17]
            for tambor in ("grande", "pequeno"):
                if a.variante == "propio" and (lado, tambor) not in (("der", "grande"), ("izq", "pequeno")):
                    continue                           # cada mano solo en su tambor
                previas = [semilla[lado]] if semilla else []
                for r, t in itertools.product(PUNTOS_R[tambor], PUNTOS_T):
                    if solo is not None and (lado, tambor, r, t) not in solo:
                        continue
                    x = C.tarea(lado, "punto", previas, tambor=tambor, rt=(r / 1000, t / 1000),
                                solo_previas=bool(semilla))
                    res[(lado, tambor, r, t)] = x
                    if x["ok"] and not semilla:                # con semilla, cada punto desde ella (no en cadena)
                        previas = [np.array(x["q"])] + previas[:3]
                ok = [(r, t) for (l_, tb, r, t), x in res.items() if l_ == lado and tb == tambor and x["ok"]]
                hechos = sum(1 for k in res if k[:2] == (lado, tambor))
                print(f"  {lado} en el {tambor}: {len(ok)} de {hechos} puntos: "
                      + " ".join(f"({r},{t:+d})" for r, t in ok) + f"  [{time.time() - t0:.0f} s]", flush=True)
        C.E["q0"][:] = q0
    PB.colocar(col)

    # 2. las dos manos en el mismo parche: espacio entre ellas en las fases del martillo
    mano_d, mano_i = hd["mano_geoms"], hi["mano_geoms"]
    brazo_d, brazo_i = C.E["manos"]["der"]["geoms"], C.E["manos"]["izq"]["geoms"]
    parejas = []
    for tambor in ("pequeno", "grande"):
        for kd, ki in itertools.product([k for k in res if k[0] == "der" and k[1] == tambor and res[k]["ok"]],
                                        [k for k in res if k[0] == "izq" and k[1] == tambor and res[k]["ok"]]):
            xd, xi = res[kd], res[ki]
            qd_c, qd_a, qi_c, qi_a = (np.array(v) for v in (xd["q"], xd["q_alzada"], xi["q"], xi["q_alzada"]))
            fases = [(qd_c, qi_a), (qd_a, qi_c), (qd_a, qi_a), ((qd_c + qd_a) / 2, (qi_c + qi_a) / 2)]
            peor = 1.0
            for qd, qi in fases:
                d.qpos[:] = q0
                d.qpos[hd["qadr"]], d.qpos[hi["qadr"]] = qd, qi
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                peor = min(peor, distancia_geoms(m, d, mano_d, mano_i), distancia_geoms(m, d, brazo_d, brazo_i))
            parejas.append(dict(tambor=tambor, der=kd[2:], izq=ki[2:], mm=peor * 1000))
    mejores = {tb: sorted([p for p in parejas if p["tambor"] == tb], key=lambda p: -p["mm"])[:MEJORES]
               for tb in ("pequeno", "grande")}
    for tb in ("pequeno", "grande"):
        print(f"  las dos manos en el {tb}: {sum(p['tambor'] == tb for p in parejas)} parejas; las de mas espacio: "
              + "; ".join(f"der {tuple(p['der'])} izq {tuple(p['izq'])} {p['mm']:.0f} mm" for p in mejores[tb]))

    # 3. un compas, con los puntos de paso de la vuelta al pequeño
    q17_base = q0[qadr17].copy()
    compases = []
    for pp, pg in itertools.product(mejores["pequeno"], mejores["grande"]):
        postura = {}
        for tb, p in (("pequeno", pp), ("grande", pg)):
            for lado in ("der", "izq"):
                x = res[(lado, tb, *p[lado])]
                postura[(lado, tb)] = (np.array(x["q"]), np.array(x["q_alzada"]))
        via, err_via = {}, {}
        for lado in ("der", "izq"):
            v, e = punto_de_paso(m, d, lado, postura[(lado, "grande")][1], postura[(lado, "pequeno")][1], q17_base)
            via[(lado, "grande", "pequeno")], err_via[lado] = v, e
        for golpe in (GOLPE, dict(GOLPE, pasar=0.3)):
            dm, db, cuando, choques = compas(m, d, postura, via, hd, hi, golpe)
            compases.append(dict(pequeno=pp, grande=pg, pasar=golpe["pasar"], manos_mm=dm * 1000, brazos_mm=db * 1000,
                                 cuando_s=cuando, choques=choques, err_via_mm={k: v * 1000 for k, v in err_via.items()},
                                 postura={f"{l_}_{tb}": [x.tolist() for x in v] for (l_, tb), v in postura.items()},
                                 via={f"{l_}_{de}_{ha}": v.tolist() for (l_, de, ha), v in via.items()}))
    compases.sort(key=lambda c: (len(c["choques"]) > 0, -min(c["manos_mm"], c["brazos_mm"])))
    print(f"\n  un compas (bajar {GOLPE['bajar']} s, subir {GOLPE['subir']} s; la vuelta al pequeño por un punto de paso "
          f"{ALTO_PASO * 100:.0f} cm mas alto), las {MEJORES} mejores parejas de cada tambor:")
    for c in compases[:10]:
        print(f"    pequeno der {tuple(c['pequeno']['der'])} izq {tuple(c['pequeno']['izq'])}, grande der "
              f"{tuple(c['grande']['der'])} izq {tuple(c['grande']['izq'])}, pasar {c['pasar']}: manos a "
              f"{c['manos_mm']:4.0f} mm, brazos a {c['brazos_mm']:4.0f} mm (a los {c['cuando_s']:.2f} s)"
              + (f"; CHOCA {c['choques'][:2]}" if c["choques"] else ""))
    json.dump(dict(medido=os.path.basename(a.medido), cuerpo=os.path.basename(a.cuerpo),
                   manos=os.path.basename(a.manos) if a.manos else None, compases=compases,
                   puntos={f"{l_}_{tb}_{r}_{t}": dict(ok=x["ok"], motivo=x.get("motivo"), q=x.get("q"),
                                                       q_alzada=x.get("q_alzada"), margen=x.get("margen"))
                           for (l_, tb, r, t), x in res.items()},
                   parejas=parejas), open(a.salida, "w"), indent=1, default=float)
    print(f"\n{a.salida}")

    # 4. el martillo adaptado: la izquierda siempre en el pequeño (mitad de fuera); la derecha en el pequeño y en el
    #    grande, las dos en la mitad del puente (un salto corto). Sin cruces.
    global COMPAS
    if a.variante == "propio":
        return propio(a, m, d, q0, col, correccion, res, hd, hi)
    COMPAS = COMPAS_B if a.variante == "b" else COMPAS_ADAPTADO
    der_p = [k for k in res if k[:2] == ("der", "pequeno") and res[k]["ok"]]
    izq_p = [k for k in res if k[:2] == ("izq", "pequeno") and res[k]["ok"] and k[3] <= (0 if a.variante == "b" else -30)]
    der_g = [k for k in res if k[:2] == ("der", "grande") and res[k]["ok"] and k[3] <= -15]
    candidatos = []
    for kp, ki, kg in itertools.product(der_p, izq_p, der_g):
        post = {("der", "pequeno"): kp, ("izq", "pequeno"): ki, ("der", "grande"): kg, ("izq", "grande"): ki}
        post = {k: (np.array(res[v]["q"]), np.array(res[v]["q_alzada"])) for k, v in post.items()}
        salto = float(np.degrees(np.abs(post[("der", "grande")][1] - post[("der", "pequeno")][1])).max())
        candidatos.append((salto, (kp, ki, kg), post))
    candidatos.sort(key=lambda x: x[0])
    if a.puntos:
        quiero = [tuple(int(v) for v in p.split(",")) for p in a.puntos]
        candidatos = [c for c in candidatos if [k[2:] for k in c[1]] == quiero]
        if not candidatos:
            sys.exit(f"--puntos {a.puntos}: alguno no tiene postura en la cuadricula")
    adaptados = []
    for salto, claves, post in candidatos[:40]:
        for pasar in (0.6, 0.3):
            dm, db, cuando, choques = compas(m, d, post, {}, hd, hi, dict(GOLPE, pasar=pasar))
            adaptados.append(dict(claves=[list(c) for c in claves], salto_grados=salto, pasar=pasar, manos_mm=dm * 1000,
                                  brazos_mm=db * 1000, cuando_s=cuando, choques=choques,
                                  postura={f"{l_}_{tb}": [x.tolist() for x in v] for (l_, tb), v in post.items()
                                           if (l_, tb) != ("izq", "grande")}))
    adaptados.sort(key=lambda c: (len(c["choques"]) > 0, -min(c["manos_mm"], c["brazos_mm"]), c["salto_grados"]))
    print("\n  el martillo adaptado (la izquierda siempre en el pequeño; su golpe 8 en el pequeño):")
    for c in adaptados[:5]:
        kp, ki, kg = c["claves"]
        print(f"    der pequeno {tuple(kp[2:])}, izq pequeno {tuple(ki[2:])}, der grande {tuple(kg[2:])}, pasar "
              f"{c['pasar']}: salto de la derecha {c['salto_grados']:.0f} grados; manos a {c['manos_mm']:.0f} mm, brazos "
              f"a {c['brazos_mm']:.0f} mm" + (f"; CHOCA {c['choques'][:2]}" if c["choques"] else ""))

    # 5. el plan del martillo
    if a.plan and a.salida_plan:
        plan = json.load(open(a.plan))
        if a.exacto:
            mejor = compases[0]
            plan["martillo"] = dict(
                modo="exacto", puntos_mm=dict(pequeno=mejor["pequeno"], grande=mejor["grande"]), pasar=mejor["pasar"],
                alto_paso_m=ALTO_PASO, manos_mm=mejor["manos_mm"], brazos_mm=mejor["brazos_mm"],
                choques=mejor["choques"], remapeo={},
                posturas={k: dict(q=v[0], alzada=v[1]) for k, v in mejor["postura"].items()}, via=mejor["via"])
        else:
            mejor = adaptados[0]
            plan["martillo"] = dict(
                modo=a.variante, puntos_mm={f"{k[0]}_{k[1]}": k[2:] for k in mejor["claves"]}, pasar=mejor["pasar"],
                dedos_grados={"der_pequeno": a.dedos[0], "izq_pequeno": a.dedos[1]} if a.dedos else {},
                manos_mm=mejor["manos_mm"], brazos_mm=mejor["brazos_mm"], choques=mejor["choques"],
                remapeo=REMAPEO_B if a.variante == "b" else REMAPEO_ADAPTADO, salto_grados=mejor["salto_grados"],
                posturas={k: dict(q=v[0], alzada=v[1]) for k, v in mejor["postura"].items()}, via={})
        json.dump(plan, open(a.salida_plan, "w"), indent=1)
        print(f"plan del martillo ({plan['martillo']['modo']}): {a.salida_plan} (manos a {mejor['manos_mm']:.0f} mm, "
              f"brazos a {mejor['brazos_mm']:.0f} mm{', CHOCA' if mejor['choques'] else ''})")


def propio(a, m, d, q0, col, correccion, res, hd, hi):
    """Cada mano en su tambor: los puntos de la cuadricula con las puntas mas centradas (con la correccion de cada mano),
    un compas con cada pareja (espacio entre manos, choques) y el plan."""
    global COMPAS
    COMPAS = COMPAS_PROPIO
    limite = {tb: m.geom(f"parche_{tb}").size[0] * 1000 - 6 for tb in ("grande", "pequeno")}
    if a.punto == "borde":
        return propio_borde(a, m, d, q0, col, correccion, hd, hi, limite)
    radios = {}
    for k in res:
        if res[k]["ok"] and k[:2] in (("der", "grande"), ("izq", "pequeno")):
            PB.colocar(col, -correccion[k[0]])
            radios[k] = radio_puntas(m, d, q0, k[0], k[1], np.array(res[k]["q"]))
    PB.colocar(col)
    d.qpos[:] = q0
    elegidos = {}
    for lado, tb in (("der", "grande"), ("izq", "pequeno")):
        ks = sorted([k for k in radios if k[:2] == (lado, tb)], key=radios.get)
        if a.puntos:
            quiero = tuple(int(v) for v in a.puntos[2 if lado == "der" else 1].split(","))
            ks = [k for k in ks if k[2:] == quiero]
        if not ks:
            sys.exit(f"{lado} en el {tb}: ningun punto" + (f" en --puntos {a.puntos}" if a.puntos else ""))
        elegidos[lado] = ks[:MEJORES]
        print(f"  {lado} en el {tb}: las puntas mas centradas: " + "; ".join(
            f"({k[2]},{k[3]:+d}) {radios[k]:.0f} mm" for k in ks[:6]) + f" (el limite, {limite[tb]:.0f})")
    opciones = []
    for kd, ki in itertools.product(elegidos["der"], elegidos["izq"]):
        post = {("der", "grande"): kd, ("izq", "pequeno"): ki}
        post = {k: (np.array(res[v]["q"]), np.array(res[v]["q_alzada"])) for k, v in post.items()}
        for pasar in (0.6, 0.3):
            dm, db, cuando, choques = compas(m, d, post, {}, hd, hi, dict(GOLPE, pasar=pasar))
            opciones.append(dict(claves=[list(kd), list(ki)], pasar=pasar, manos_mm=dm * 1000, brazos_mm=db * 1000,
                                 cuando_s=cuando, choques=choques, radios_mm=[radios[kd], radios[ki]],
                                 postura={f"{l_}_{tb}": [x.tolist() for x in v] for (l_, tb), v in post.items()}))
    opciones.sort(key=lambda c: (len(c["choques"]) > 0, round(max(c["radios_mm"][0] / limite["grande"],
                                                                     c["radios_mm"][1] / limite["pequeno"]), 2),
                                 -min(c["manos_mm"], c["brazos_mm"])))
    print("\n  cada mano en su tambor (la derecha en el grande, la izquierda en el pequeño):")
    for c in opciones[:5]:
        kd, ki = c["claves"]
        print(f"    der grande {tuple(kd[2:])} (puntas a {c['radios_mm'][0]:.0f} mm), izq pequeno {tuple(ki[2:])} (puntas "
              f"a {c['radios_mm'][1]:.0f} mm), pasar {c['pasar']}: manos a {c['manos_mm']:.0f} mm, brazos a "
              f"{c['brazos_mm']:.0f} mm" + (f"; CHOCA {c['choques'][:2]}" if c["choques"] else ""))
    if a.plan and a.salida_plan:
        plan = json.load(open(a.plan))
        mejor = opciones[0]
        plan["martillo"] = dict(
            modo="propio", puntos_mm={f"{k[0]}_{k[1]}": k[2:] for k in mejor["claves"]}, pasar=mejor["pasar"],
            dedos_grados={}, manos_mm=mejor["manos_mm"], brazos_mm=mejor["brazos_mm"], choques=mejor["choques"],
            radios_mm=dict(zip(("der_grande", "izq_pequeno"), mejor["radios_mm"])), remapeo=REMAPEO_PROPIO,
            salto_grados=0.0, posturas={k: dict(q=v[0], alzada=v[1]) for k, v in mejor["postura"].items()}, via={},
            paso_s=PASO, compas=8, desfase_ms={})
        if a.punto == "mixto":                         # los abiertos, en el borde de --plan-borde
            borde = json.load(open(a.plan_borde or a.plan))
            mt = plan["martillo"]
            mt.update(punto="mixto", abiertos=ABIERTOS, plan_borde=os.path.basename(a.plan_borde or a.plan),
                      borde_m=borde["borde_m"], dedos_borde=borde.get("dedos_borde"))
            for lado, tb in (("der", "grande"), ("izq", "pequeno")):
                x = borde["manos"][lado]["borde"]
                for pos in ABIERTOS[lado]:
                    mt["posturas"][f"{lado}_{tb}@{pos}"] = dict(q=x["q"], alzada=x["alzada"])
                salto = np.degrees(np.abs(np.array(x["alzada"]) - np.array(mt["posturas"][f"{lado}_{tb}"]["alzada"])))
                print(f"  {lado}: los abiertos ({', '.join(map(str, ABIERTOS[lado]))}) en el borde de {mt['plan_borde']}; "
                      f"de la alzada del centro a la del borde, {salto.max():.0f} grados")
        json.dump(plan, open(a.salida_plan, "w"), indent=1)
        print(f"plan del martillo (propio{', mixto' if a.punto == 'mixto' else ''}): {a.salida_plan} (manos a "
              f"{mejor['manos_mm']:.0f} mm, brazos a {mejor['brazos_mm']:.0f} mm{', CHOCA' if mejor['choques'] else ''})")


def propio_borde(a, m, d, q0, col, correccion, hd, hi, limite):
    """Cada mano en su tambor, en el borde de abajo: las posturas "borde" del plan normal (plan_bongo.py --borde)."""
    plan = json.load(open(a.plan))
    post, radios = {}, []
    for lado, tb in (("der", "grande"), ("izq", "pequeno")):
        x = plan["manos"][lado]["borde"]
        post[(lado, tb)] = (np.array(x["q"]), np.array(x["alzada"]))
        PB.colocar(col, -correccion[lado])
        lejos, medio = radio_puntas(m, d, q0, lado, tb, post[(lado, tb)][0], centro=True)
        radios.append(lejos)
        r_ = m.geom(f"parche_{tb}").size[0] * 1000
        print(f"  {lado} en el {tb}, el borde del plan (a {plan['borde_m'][lado] * 1000:.0f} mm): el centro de las "
              f"puntas a {r_ - medio:.0f} mm del aro; la punta mas lejana a {lejos:.0f} mm del centro, {r_ - lejos:.0f} "
              f"mm del aro (el limite, {limite[tb]:.0f})")
    PB.colocar(col)
    d.qpos[:] = q0
    res = []
    for pasar in (0.6, 0.3):
        dm, db, cuando, choques = compas(m, d, post, {}, hd, hi, dict(GOLPE, pasar=pasar))
        res.append((pasar, dm, db, choques))
        print(f"    pasar {pasar}: manos a {dm * 1000:.0f} mm, brazos a {db * 1000:.0f} mm"
              + (f"; CHOCA {choques[:2]}" if choques else ""))
    pasar, dm, db, choques = res[0]
    plan["martillo"] = dict(
        modo="propio", punto="borde", borde_m=plan["borde_m"], pasar=pasar, dedos_grados={}, manos_mm=dm * 1000,
        brazos_mm=db * 1000, choques=choques, radios_mm=dict(zip(("der_grande", "izq_pequeno"), radios)),
        remapeo=REMAPEO_PROPIO, salto_grados=0.0,
        posturas={f"{l_}_{tb}": dict(q=v[0].tolist(), alzada=v[1].tolist()) for (l_, tb), v in post.items()}, via={},
        paso_s=PASO, compas=8, desfase_ms={})
    json.dump(plan, open(a.salida_plan, "w"), indent=1)
    print(f"plan del martillo (propio, en el borde): {a.salida_plan}")


if __name__ == "__main__":
    main()
