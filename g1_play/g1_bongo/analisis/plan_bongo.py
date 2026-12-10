#!/usr/bin/env python3
"""Posturas de los brazos para tocar el bongo real donde se midio (bongo_medido.json) -> plan_bongo.json.

Con el bongo del modelo en la colocacion medida con la camara (analisis/medir_bongo.py):
  1. las 4 tareas de colocacion.py: cada mano (la derecha en el parche grande, la izquierda en el pequeño), con las
     puntas de los 4 dedos en el centro y a 20 mm del borde de abajo. De cada una, la postura de contacto y la de
     alzada (ALZADA = 6 cm mas arriba a lo largo de la normal del parche);
  2. los puntos de paso para ir de Regular a la espera (las dos manos en la alzada del centro) sin pasar por debajo
     de los tambores: las manos suben delante del pecho (PASO_PECHO) y despues van por encima de su espera
     (PASO_ARRIBA). El brazo izquierdo arranca del espejo del derecho;
  3. se comprueba que no choca nada, con los dos brazos moviendose a la vez, en los caminos interpolados en las
     juntas: inicio -> pecho -> paso -> espera, y en cada mano centro <-> borde. El inicio es la postura medida en el
     robot (la de la captura), y tambien la del modelo.
El programa del robot (robot/tocar_bongo.py) solo reproduce estas posturas.

Con --cuerpo cuerpo.json, para la politica de piernas (deploy.py --arm_input, rt/arm_reference): el cuerpo ya no esta
fijo en Regular. cuerpo.json trae dos posturas de los 29 motores (rad, orden de rt/lowstate): "reposo" (los brazos en
la pose de reposo de la politica, cuando se midio el bongo) y "trabajo" (las manos sobre los parches). La pelvis sale
de las piernas con los pies quietos (modelo/cuerpo.py): las tareas y los caminos cerca del bongo, con la de trabajo;
el primer tramo (inicio -> pecho), con la de reposo. El inicio es la pose de reposo de la politica (su
data/pose_reposo.json: lo que manda deploy.py cuando no le llega nada), y la cintura del modelo, la de cada postura.

Con --manos analisis/resultados/manos_medidas.json (analisis/medir_manos.py) se corrige cada mano con lo que se
midio con la camara: si la mano real esta d mas alla de donde la pone el modelo, sus posturas se calculan con el
bongo del modelo movido -d (solo para esa mano), y asi la mano real llega al parche real. Los caminos se comprueban
con el bongo sin mover y movido con la correccion de cada mano.

    python3 analisis/plan_bongo.py [--medido analisis/resultados/bongo_medido.json] [--manos ...manos_medidas.json]
                                   [--cuerpo cuerpo.json]
"""
import argparse, json, os, sys, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [AQUI, BONGO, os.path.join(BONGO, "modelo")]
import colocacion as C        # noqa: E402
import g1                     # noqa: E402
import cuerpo as CU           # noqa: E402

JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]
LADO = {"der": slice(10, 17), "izq": slice(3, 10)}            # en el orden de las 17 de arm_sdk
SITIO = {"der": "mano_der", "izq": "mano_izq"}
ESPEJO = np.array([1, -1, -1, 1, -1, 1, -1])                  # brazo izquierdo = espejo del derecho
PASO_PECHO = (0.12, 1.00)                                     # m: x, z del centro de la mano delante del pecho
PASO_ARRIBA = np.array([-0.10, 0.0, 0.12])                    # m: sobre la espera
PECHO_SEMILLA = np.radians([51.7, -17.6, 11.4, -55.0, -15.4, -25.7, -9.2])
"""Brazo derecho en el punto de paso del pecho que hizo el robot (etapas 1 a 3, 2026-12-03): la semilla de su IK con
la politica. Desde su pose de reposo, la IK (solo posicion, 7 juntas) puede acabar con el codo en el torso."""
SUBIDA = 3
SUBIDA_AFUERA = 0.03          # m: en la subida, las manos se separan del cuerpo (a los lados) para no rozar las caderas
PASO_PECHO_POLITICA = (0.12, 1.05)      # con la politica, el pecho mas alto: el bongo va mas cerca
"""Con la politica (--cuerpo), puntos de paso entre el reposo y el pecho: la mano sube en linea recta hasta el pecho.
Con el bongo cerca (a menos de ~0.55 m), la linea recta en las juntas abomba la mano hasta x = 0.24 m a la altura de
los tambores, y el tambor grande empieza en x ~0.21 m."""
PASOS = 20                                                    # posturas que se comprueban en cada camino
MARGEN_PASO = np.radians(5)                                   # los puntos de paso, a 5 grados de los limites


def ik_posicion(m, d, qadr, q17, lado, objetivo, iteraciones=400):
    """IK de posicion del centro de la mano (sitio mano_der / mano_izq), solo con las 7 juntas de ese brazo."""
    q = q17.copy()
    idx = np.arange(17)[LADO[lado]]
    vadr = np.array([m.joint(JUNTAS[i]).dofadr[0] for i in idx])
    lim = m.jnt_range[[m.joint(JUNTAS[i]).id for i in idx]] + np.array([MARGEN_PASO, -MARGEN_PASO])
    sitio = m.site(SITIO[lado]).id
    jac = np.zeros((3, m.nv))
    for _ in range(iteraciones):
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        e = objetivo - d.site_xpos[sitio]
        if np.linalg.norm(e) < 1e-4:
            break
        mujoco.mj_jacSite(m, d, jac, None, sitio)
        J = jac[:, vadr]
        q[idx] = np.clip(q[idx] + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(3), e), lim[:, 0], lim[:, 1])
    return q, float(np.linalg.norm(e))


def colocar(col, d=np.zeros(3)):
    """El bongo del modelo en la colocacion medida, movido d (m, mundo)."""
    C.escena.colocar(C.E["m"], distancia=col["distancia"] + d[0], lateral=col["lateral"] + d[1],
                     altura=max(0.0, col["altura"]) + d[2], inclinacion=col["inclinacion"], giro=col["giro"])


def choques_camino(m, d, qadr, qa, qb, pasos=PASOS):
    """Choques de los brazos (sin excepciones) en el camino interpolado en las juntas, las dos manos a la vez."""
    for s in np.linspace(0, 1, pasos + 1):
        d.qpos[:] = C.E["q0"]
        d.qpos[qadr] = qa + s * (qb - qa)
        ch = C.comprobar_choques()
        if ch:
            return f"en s = {s:.2f}: " + ", ".join(ch[:3])
    return ""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--medido", default=os.path.join(C.RESULTADOS, "bongo_medido.json"))
    ap.add_argument("--manos", help="manos_medidas.json de analisis/medir_manos.py: corrige cada mano")
    ap.add_argument("--cuerpo", help="cuerpo.json (reposo y trabajo, q29): con la politica de piernas")
    ap.add_argument("--borde", type=float, nargs="+", default=None, help="m del aro al centro de las puntas en la "
                    "tarea borde: uno para las dos manos, o DER IZQ (por defecto colocacion.BORDE, 0.020)")
    ap.add_argument("--dedos-borde", type=float, nargs=2, metavar=("DER", "IZQ"), help="en la tarea borde, hacia donde "
                    "apuntan los dedos (grados en el plano del parche: 0 hacia el robot, 180 hacia el centro del "
                    "parche, +90 hacia la derecha del robot); con 180 las cuatro puntas quedan en fila a lo largo del aro")
    ap.add_argument("--golpe", choices=("traslacion", "giro"), default="traslacion", help="la alzada: la mano sube "
                    "sin girar, o las puntas suben con el menor movimiento de las juntas (colocacion.GOLPE)")
    ap.add_argument("--alzada", type=float, default=None, help="m sobre el parche en la espera y antes de cada golpe "
                    f"(por defecto {C.ALZADA}); mas, para la primera espera en el robot con la politica")
    ap.add_argument("--colocacion", type=float, nargs=2, metavar=("DISTANCIA", "INCLINACION"),
                    help="en vez de la medida: el bongo ahi (m, grados), centrado y sin giro (para la simulacion)")
    ap.add_argument("--salida", default=os.path.join(C.RESULTADOS, "plan_bongo.json"))
    a = ap.parse_args()
    med = json.load(open(a.medido))
    col = med["colocacion"]
    if a.colocacion:
        col = dict(distancia=a.colocacion[0], inclinacion=a.colocacion[1], lateral=0.0, giro=0.0, altura=0.0)
        med = dict(med, captura=f"colocacion dada: {a.colocacion[0]:.3f} m, {a.colocacion[1]:.1f} grados",
                   colocacion=col)
    print(f"bongo medido ({os.path.basename(a.medido)}, {med['captura']}): distancia {col['distancia']:.3f} m, lateral "
          f"{col['lateral'] * 100:+.1f} cm, giro {col['giro']:+.1f}, inclinacion {col['inclinacion']:+.1f}, altura "
          f"{col['altura'] * 1000:+.0f} mm")

    C.GOLPE = a.golpe
    if a.borde is not None:
        if len(a.borde) not in (1, 2) or not all(0.008 <= b <= 0.040 for b in a.borde):
            sys.exit("--borde: uno o dos valores (DER IZQ), de 0.008 a 0.040 m")
        C.BORDE_MANO = dict(zip(("der", "izq"), a.borde * 2 if len(a.borde) == 1 else a.borde))
    if a.alzada is not None:
        if not 0.04 <= a.alzada <= 0.20:
            sys.exit("--alzada de 0.04 a 0.20 m")
        C.ALZADA = a.alzada
    if a.dedos_borde:
        for lado, ang in zip(("der", "izq"), a.dedos_borde):
            C.DEDOS_HACIA_BORDE[lado] = (np.cos(np.radians(ang)), np.sin(np.radians(ang)))
    C.iniciar()
    cuerpos = None
    if a.cuerpo:
        cj = json.load(open(a.cuerpo))
        cu = CU.Cuerpo(cj["reposo"])
        cuerpos = {k: (np.array(cj[k]), cu.pelvis(cj[k])) for k in ("reposo", "trabajo")}
        for k, (q, (p, qt)) in cuerpos.items():
            print(f"  cuerpo {k} ({cj.get('fuente', '?')}): pelvis ({p[0] * 1000:+.0f}, {p[1] * 1000:+.0f}) mm, a "
                  f"{p[2]:.3f} m, roll / pitch {np.round(CU.rpy(CU._mat(qt))[:2], 2)} grados; cintura "
                  f"{np.round(np.degrees(q[12:15]), 2)}; desacuerdo de los pies {CU.Cuerpo.desacuerdo(cu, q)[0] * 1000:.1f} mm")
        C.poner_cuerpo(*cuerpos["trabajo"])
    r = C.evaluar(col["distancia"], col["inclinacion"], lateral=col["lateral"], altura=max(0.0, col["altura"]),
                  giro=col["giro"])
    if not r["ok"]:
        sys.exit("no se cumplen las 4 tareas: " + "; ".join(
            f"{k}: {v.get('motivo', 'ok')}" for k, v in r["tareas"].items()) + " ".join(r["pares"]))
    T = r["tareas"]
    T_nominal = dict(T)                  # sin corregir: de ella salen los puntos de paso
    correccion = {lado: np.zeros(3) for lado in LADO}
    if a.manos:
        mm = json.load(open(a.manos))
        for lado in LADO:
            correccion[lado] = np.array(mm["manos"][lado]["desplazamiento_mundo_mm"]) / 1000
            dd = -correccion[lado]
            r = C.evaluar(col["distancia"] + dd[0], col["inclinacion"], lateral=col["lateral"] + dd[1],
                          altura=max(0.0, col["altura"]) + dd[2], giro=col["giro"])
            malas = [k for k, v in r["tareas"].items() if k.startswith(lado) and not v["ok"]]
            malas += [p for p in r["pares"] if p.startswith(lado)]
            if malas:
                sys.exit(f"con la correccion de la mano {lado} no se cumple: {malas}")
            for p in C.PUNTOS:
                T[f"{lado}_{p}"] = r["tareas"][f"{lado}_{p}"]
            print(f"  mano {lado}: corregida {np.round(correccion[lado] * 1000, 1)} mm (la real esta ahi respecto al "
                  f"modelo): posturas con el bongo movido {np.round(dd * 1000, 1)} mm")
        colocar(col)
    m, d = C.E["m"], C.E["d"]
    qadr = np.array([m.joint(n).qposadr[0] for n in JUNTAS])
    q_modelo = C.E["q0"][qadr].copy()
    q_robot = np.array(med["q"])[g1.ARM_SDK]
    inicio_politica = None
    if cuerpos:                     # con la politica: el inicio, su pose de reposo; el robot, el reposo medido
        rp = json.load(open(os.path.join(CU.POLITICA, "data", "pose_reposo.json")))
        inicio_politica = np.array([dict(zip(rp["joints"], rp["reference"]))[n] for n in JUNTAS])
        q_modelo, q_robot = inicio_politica.copy(), cuerpos["reposo"][0][g1.ARM_SDK]

    espera = q_modelo.copy()
    for lado in LADO:
        espera[LADO[lado]] = T_nominal[f"{lado}_centro"]["q_alzada"]
    # los puntos de paso, con la espera sin corregir (los mismos que recorrio el robot en la etapa 1, si la
    # correccion se mide despues): la correccion solo cambia la espera y las posturas sobre los parches
    pecho, paso = q_modelo.copy(), espera.copy()
    for lado in ("der", "izq"):
        if lado == "izq":
            pecho[LADO["izq"]] = pecho[LADO["der"]] * ESPEJO
        elif cuerpos:               # con la politica: desde el reposo, la IK puede acabar con el codo en el torso
            pecho[LADO["der"]] = PECHO_SEMILLA
        d.qpos[qadr] = espera
        mujoco.mj_kinematics(m, d)
        sobre = d.site(SITIO[lado]).xpos.copy()
        xz = PASO_PECHO_POLITICA if cuerpos else PASO_PECHO
        pecho, e1 = ik_posicion(m, d, qadr, pecho, lado, np.array([xz[0], sobre[1], xz[1]]))
        paso, e2 = ik_posicion(m, d, qadr, paso, lado, sobre + PASO_ARRIBA)
        if max(e1, e2) > 0.005:
            sys.exit(f"IK de los puntos de paso ({lado}): error {max(e1, e2) * 1000:.0f} mm")
    for lado in LADO:
        espera[LADO[lado]] = T[f"{lado}_centro"]["q_alzada"]
    subida = []
    if cuerpos:                     # la mano sube en linea recta del reposo al pecho (IK de cada punto, en orden)
        C.poner_cuerpo(*cuerpos["reposo"])
        extremos = {}
        for q in (q_modelo, pecho):
            d.qpos[:] = C.E["q0"]
            d.qpos[qadr] = q
            mujoco.mj_kinematics(m, d)
            for lado in LADO:
                extremos.setdefault(lado, []).append(d.site(SITIO[lado]).xpos.copy())
        q = q_modelo.copy()
        for k in range(1, SUBIDA + 1):
            for lado in LADO:
                p0, p1 = extremos[lado]
                afuera = np.array([0.0, np.sign(p0[1]) * SUBIDA_AFUERA * np.sin(np.pi * k / (SUBIDA + 1)), 0.0])
                q, e = ik_posicion(m, d, qadr, q, lado, p0 + (p1 - p0) * k / (SUBIDA + 1) + afuera)
                if e > 0.005:
                    sys.exit(f"IK de la subida ({lado}, punto {k}): error {e * 1000:.0f} mm")
            subida.append(q.copy())
        C.poner_cuerpo(*cuerpos["trabajo"])

    malos = []
    desplazamientos = {"sin mover": np.zeros(3)}
    if a.manos:
        desplazamientos.update({f"movido como la mano {lado}": -correccion[lado] for lado in LADO})
    for nombre_d, dd in desplazamientos.items():
        colocar(col, dd)
        print(f"  bongo {nombre_d}:")
        for nombre, inicio in (("robot", q_robot), ("modelo", q_modelo)):
            cadena = [inicio] + subida + [pecho]
            tramos = [(f"inicio ({nombre}) -> subida 1" if k == 0 else f"subida {k} -> " + (
                f"subida {k + 1}" if k < len(subida) else "pecho"), cadena[k], cadena[k + 1])
                for k in range(len(cadena) - 1)] if subida else [(f"inicio ({nombre}) -> pecho", inicio, pecho)]
            for tramo, qa, qb in tramos + [("pecho -> paso", pecho, paso), ("paso -> espera", paso, espera)]:
                if cuerpos:                  # hasta el pecho con el cuerpo en reposo; el resto, en trabajo
                    C.poner_cuerpo(*cuerpos["trabajo" if tramo.startswith(("pecho", "paso")) else "reposo"])
                    colocar(col, dd)
                ch = choques_camino(m, d, qadr, qa, qb)
                print(f"    {tramo}: {ch or 'sin choques'}")
                if ch:
                    malos.append(f"{nombre_d}: {tramo}")
        for lado in LADO:                    # cada mano entre centro y borde, con la otra en su espera
            a_, b_ = espera.copy(), espera.copy()
            b_[LADO[lado]] = T[f"{lado}_borde"]["q_alzada"]
            ch = choques_camino(m, d, qadr, a_, b_)
            print(f"    {lado}: alzada centro -> alzada borde: {ch or 'sin choques'}")
            if ch:
                malos.append(f"{nombre_d}: {lado} centro -> borde")
    colocar(col)
    if malos:
        sys.exit("caminos con choques: " + ", ".join(malos))

    manos = {}
    for lado in LADO:
        manos[lado] = {p: dict(q=T[f"{lado}_{p}"]["q"], alzada=T[f"{lado}_{p}"]["q_alzada"], punto=T[f"{lado}_{p}"]["T"],
                               normal=T[f"{lado}_{p}"]["n"], margen=T[f"{lado}_{p}"]["margen"])
                       for p in C.PUNTOS}
    plan = dict(fecha=time.strftime("%Y-%m-%d %H:%M"), medido=os.path.basename(a.medido), captura=med["captura"],
                colocacion=col, juntas=JUNTAS, lados={k: [v.start, v.stop] for k, v in LADO.items()},
                alzada_m=C.ALZADA, golpe=C.GOLPE, borde_m=dict(der=C.BORDE_MANO.get("der", C.BORDE), izq=C.BORDE_MANO.get("izq", C.BORDE)), dedos_borde=a.dedos_borde, manos_medidas=os.path.basename(a.manos) if a.manos else None,
                correccion_manos_mm={k: (v * 1000).tolist() for k, v in correccion.items()},
                inicio_modelo=q_modelo.tolist(), subida=[q.tolist() for q in subida], pecho=pecho.tolist(),
                interfaz="arm_reference" if cuerpos else "arm_sdk",
                inicio_politica=None if inicio_politica is None else inicio_politica.tolist(),
                cuerpo=None if not cuerpos else dict(fuente=cj.get("fuente"), **{
                    k: dict(q29=q.tolist(), pelvis_pos=p.tolist(), pelvis_quat=qt.tolist())
                    for k, (q, (p, qt)) in cuerpos.items()}),
                paso=paso.tolist(), espera=espera.tolist(), manos=manos)
    with open(a.salida, "w") as f:
        json.dump(plan, f, indent=1)
    for lado in LADO:
        print(f"  {lado}: " + ", ".join(f"{p} {manos[lado][p]['margen']:.0f} grados de margen" for p in C.PUNTOS))
    print(a.salida)


if __name__ == "__main__":
    main()
