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

    python3 analisis/plan_bongo.py [--medido analisis/resultados/bongo_medido.json]
"""
import argparse, json, os, sys, time
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [AQUI, BONGO, os.path.join(BONGO, "modelo")]
import colocacion as C        # noqa: E402
import g1                     # noqa: E402

JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]
LADO = {"der": slice(10, 17), "izq": slice(3, 10)}            # en el orden de las 17 de arm_sdk
SITIO = {"der": "mano_der", "izq": "mano_izq"}
ESPEJO = np.array([1, -1, -1, 1, -1, 1, -1])                  # brazo izquierdo = espejo del derecho
PASO_PECHO = (0.12, 1.00)                                     # m: x, z del centro de la mano delante del pecho
PASO_ARRIBA = np.array([-0.10, 0.0, 0.12])                    # m: sobre la espera
PASOS = 20                                                    # posturas que se comprueban en cada camino


def ik_posicion(m, d, qadr, q17, lado, objetivo, iteraciones=400):
    """IK de posicion del centro de la mano (sitio mano_der / mano_izq), solo con las 7 juntas de ese brazo."""
    q = q17.copy()
    idx = np.arange(17)[LADO[lado]]
    vadr = np.array([m.joint(JUNTAS[i]).dofadr[0] for i in idx])
    lim = m.jnt_range[[m.joint(JUNTAS[i]).id for i in idx]]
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
    ap.add_argument("--salida", default=os.path.join(C.RESULTADOS, "plan_bongo.json"))
    a = ap.parse_args()
    med = json.load(open(a.medido))
    col = med["colocacion"]
    print(f"bongo medido ({os.path.basename(a.medido)}, {med['captura']}): distancia {col['distancia']:.3f} m, lateral "
          f"{col['lateral'] * 100:+.1f} cm, giro {col['giro']:+.1f}, inclinacion {col['inclinacion']:+.1f}, altura "
          f"{col['altura'] * 1000:+.0f} mm")

    C.iniciar()
    r = C.evaluar(col["distancia"], col["inclinacion"], lateral=col["lateral"], altura=max(0.0, col["altura"]),
                  giro=col["giro"])
    if not r["ok"]:
        sys.exit("no se cumplen las 4 tareas: " + "; ".join(
            f"{k}: {v.get('motivo', 'ok')}" for k, v in r["tareas"].items()) + " ".join(r["pares"]))
    T = r["tareas"]
    m, d = C.E["m"], C.E["d"]
    qadr = np.array([m.joint(n).qposadr[0] for n in JUNTAS])
    q_modelo = C.E["q0"][qadr].copy()
    q_robot = np.array(med["q"])[g1.ARM_SDK]

    espera = q_modelo.copy()
    for lado in LADO:
        espera[LADO[lado]] = T[f"{lado}_centro"]["q_alzada"]
    pecho, paso = q_modelo.copy(), espera.copy()
    for lado in ("der", "izq"):
        if lado == "izq":
            pecho[LADO["izq"]] = pecho[LADO["der"]] * ESPEJO
        d.qpos[qadr] = espera
        mujoco.mj_kinematics(m, d)
        sobre = d.site(SITIO[lado]).xpos.copy()
        pecho, e1 = ik_posicion(m, d, qadr, pecho, lado, np.array([PASO_PECHO[0], sobre[1], PASO_PECHO[1]]))
        paso, e2 = ik_posicion(m, d, qadr, paso, lado, sobre + PASO_ARRIBA)
        if max(e1, e2) > 0.005:
            sys.exit(f"IK de los puntos de paso ({lado}): error {max(e1, e2) * 1000:.0f} mm")

    malos = []
    for nombre, inicio in (("robot", q_robot), ("modelo", q_modelo)):
        for tramo, qa, qb in ((f"inicio ({nombre}) -> pecho", inicio, pecho), ("pecho -> paso", pecho, paso),
                              ("paso -> espera", paso, espera)):
            ch = choques_camino(m, d, qadr, qa, qb)
            print(f"  {tramo}: {ch or 'sin choques'}")
            if ch:
                malos.append(tramo)
    for lado in LADO:                    # cada mano entre centro y borde, con la otra en su espera
        a_, b_ = espera.copy(), espera.copy()
        b_[LADO[lado]] = T[f"{lado}_borde"]["q_alzada"]
        ch = choques_camino(m, d, qadr, a_, b_)
        print(f"  {lado}: alzada centro -> alzada borde: {ch or 'sin choques'}")
        if ch:
            malos.append(f"{lado} centro -> borde")
    if malos:
        sys.exit("caminos con choques: " + ", ".join(malos))

    manos = {}
    for lado in LADO:
        manos[lado] = {p: dict(q=T[f"{lado}_{p}"]["q"], alzada=T[f"{lado}_{p}"]["q_alzada"], punto=T[f"{lado}_{p}"]["T"],
                               normal=T[f"{lado}_{p}"]["n"], margen=T[f"{lado}_{p}"]["margen"])
                       for p in C.PUNTOS}
    plan = dict(fecha=time.strftime("%Y-%m-%d %H:%M"), medido=os.path.basename(a.medido), captura=med["captura"],
                colocacion=col, juntas=JUNTAS, lados={k: [v.start, v.stop] for k, v in LADO.items()},
                alzada_m=C.ALZADA, borde_m=C.BORDE, inicio_modelo=q_modelo.tolist(), pecho=pecho.tolist(),
                paso=paso.tolist(), espera=espera.tolist(), manos=manos)
    with open(a.salida, "w") as f:
        json.dump(plan, f, indent=1)
    for lado in LADO:
        print(f"  {lado}: " + ", ".join(f"{p} {manos[lado][p]['margen']:.0f} grados de margen" for p in C.PUNTOS))
    print(a.salida)


if __name__ == "__main__":
    main()
