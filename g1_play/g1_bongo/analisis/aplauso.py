#!/usr/bin/env python3
"""El aplauso grabado (robot/grabar_gesto.py) convertido en robot/gesto_aplauso.json, que toca_bongo_politica.py --aplauso
reproduce, y las distancias de ese camino al bongo, entre los brazos y al cuerpo, con los planes dados. No mueve nada.

Solo se usan las palmadas (de --desde a --hasta s de la grabacion, con las manos ya arriba): la subida y la bajada de
Unitree extienden los brazos por donde esta el bongo, asi que el programa entra y sale desde el punto "pecho" del plan.
La cintura no se usa (se queda donde estaba).

Con las posturas de Unitree las manos se cruzan y en el modelo se solapan 27 mm. Los ajustes de AJUSTE (grados,
constantes en todo el gesto; resueltos en el modelo el 2026-12-14) dejan, en el punto mas cerrado, las palmas
paralelas, los centros uno encima del otro (1 mm de desvio en el plano de la palma) y 6 mm de hueco, la derecha arriba.
El robot sigue esas posturas con 1 grado de desviacion como mucho.

El programa entra directo desde las alzadas del ultimo golpe (sin echar los hombros atras) y sale por el punto "pecho"
del plan.

    python3 analisis/aplauso.py analisis/resultados/gesto_aplauso_sdk_*.npz analisis/resultados/plan_*_20261211_*.json
"""
import argparse, json, os, sys
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [BONGO, os.path.join(BONGO, "modelo")]
import g1                      # noqa: E402
import cuerpo                  # noqa: E402
import escena                  # noqa: E402

HZ = 100.0
# la entrada: de las alzadas (p0) a la primera palmada (g0), p0 + (g0 - p0) suave(s) + ARCO sin(pi s); grados en las 14
# juntas de los brazos (indices 3 a 16 de las 17), resueltos en el modelo: a mitad de camino sube los brazos (pitch) y
# las manos no se cruzan ni se acercan al bongo
ARCO = dict(zip(range(3, 17), [-8.1, 0.2, 0.4, -2.5, 5.5, 3.2, -0.0, -12.6, -9.0, -5.0, -0.7, 2.7, -1.5, 0.6]))
SALIDA = os.path.join(BONGO, "robot", "gesto_aplauso.json")
# grados sumados a las 7 juntas de cada brazo (hombro pitch, roll, yaw, codo, muneca roll, pitch, yaw), por el indice de la
# primera en las 17
AJUSTE = {3: (0.0, 4.7, -9.1, -1.6, -10.2, 0.4, 3.6),
          10: (-5.2, -8.3, -0.1, 8.6, -5.4, 1.9, -35.9)}


def distancias(m, d, plan, camino):
    """Distancia minima (m) a lo largo del camino (posturas de 17) entre los brazos y el bongo, entre los dos brazos y
    de cada brazo (del codo a la mano) al torso, la pelvis y las piernas."""
    col = plan["colocacion"]
    escena.colocar(m, col["distancia"], col["lateral"], max(0.0, col["altura"]), col["inclinacion"], col["giro"])
    g = [i for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]]
    cuerpo_de = {i: m.body(m.geom_bodyid[i]).name for i in g}
    izq = [i for i in g if m.geom_contype[i] == 2]
    der = [i for i in g if m.geom_contype[i] == 8]
    bongo = [i for i in g if cuerpo_de[i].startswith("bongo")]
    tronco = [i for i in g if m.geom_contype[i] == 4]
    lejos = [i for i in izq + der if any(n in cuerpo_de[i] for n in ("elbow", "wrist", "hand"))]
    adr = [m.joint(g1.MOTORES[i]).qposadr[0] for i in g1.ARM_SDK]
    ref = [m.joint(g1.MOTORES[i]).qpos0[0] for i in g1.ARM_SDK]
    assert len(ref) == 17 and izq and der and bongo and tronco, "no encuentro las geometrias"
    minimo = {"bongo": 1.0, "entre brazos": 1.0, "cuerpo": 1.0}
    pares = {"bongo": (izq + der, bongo), "entre brazos": (izq, der), "cuerpo": (lejos, tronco)}
    for donde in ("reposo", "trabajo"):                      # el cuerpo de la politica se mueve entre estas dos
        b = plan["cuerpo"][donde]
        cuerpo.poner_pelvis(m, b["pelvis_pos"], b["pelvis_quat"])
        for q in camino:
            d.qpos[:] = m.qpos0
            d.qpos[adr] = q
            mujoco.mj_forward(m, d)
            for nombre, (a_, b_) in pares.items():
                for i in a_:
                    for j in b_:
                        minimo[nombre] = min(minimo[nombre], mujoco.mj_geomDistance(m, d, i, j, 0.3, None))
    return minimo


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("grabacion")
    ap.add_argument("planes", nargs="+")
    ap.add_argument("--desde", type=float, default=4.89)
    ap.add_argument("--hasta", type=float, default=6.15)
    a = ap.parse_args()
    x = np.load(a.grabacion)
    t = np.arange(a.desde, a.hasta, 1.0 / HZ)
    q = np.stack([np.interp(t, x["t"], x["q"][:, i]) for i in g1.ARM_SDK], axis=1)
    for base, grados in AJUSTE.items():
        q[:, base:base + 7] += np.radians(grados)
    arco = np.zeros(17)
    arco[list(ARCO)] = np.radians(list(ARCO.values()))
    json.dump({"arco": np.round(arco, 5).tolist(),
               "juntas": [g1.MOTORES[i] for i in g1.ARM_SDK], "hz": HZ,
               "fuente": f"{os.path.basename(a.grabacion)}, de {a.desde} a {a.hasta} s; ajuste {AJUSTE} grados",
               "q": np.round(q, 5).tolist()},
              open(SALIDA, "w"))
    print(f"{SALIDA}: {len(q)} posturas, {len(q) / HZ:.2f} s; como mucho "
          f"{np.abs(np.diff(q, axis=0)).max() * HZ:.2f} rad/s")
    m = escena.cargar()
    d = mujoco.MjData(m)
    for ruta in a.planes:
        plan = json.load(open(ruta))
        pecho = np.array(plan["pecho"])
        q2 = q.copy()
        q2[:, :3] = pecho[:3]
        # de donde puede entrar: las alzadas en las que acaban los golpes
        partidas = []
        if "martillo" in plan:
            pos = plan["martillo"]["posturas"]
            partidas = [np.r_[plan["espera"][:3], pos[i]["alzada"], pos[j]["alzada"]]
                        for i in pos if i.startswith("izq_pequeno") for j in pos if j.startswith("der_grande")]
        for punto in ("centro", "borde"):
            if all(punto in plan["manos"][l] for l in ("izq", "der")):
                partidas.append(np.r_[plan["espera"][:3], plan["manos"]["izq"][punto]["alzada"],
                                      plan["manos"]["der"][punto]["alzada"]])
        s = np.linspace(0.0, 1.0, 40)[:, None]
        camino = []
        for p0 in partidas:
            p0 = np.array(p0, dtype=float)
            p0[:3] = pecho[:3]
            entrada = p0 + (q2[0] - p0) * (0.5 - 0.5 * np.cos(np.pi * s)) + arco * np.sin(np.pi * s)
            camino += list(entrada)
            for x in entrada[::4]:                               # si hay que volver a media entrada: recto a "pecho"
                camino += list(x + (pecho - x) * s[::4])
        camino = np.vstack([camino, q2, q2[-1] + (pecho - q2[-1]) * s])
        r = distancias(m, d, plan, camino)
        print(f"{os.path.basename(ruta)}: minimo en mm: " + ", ".join(f"{k} {1000 * v:+.0f}" for k, v in r.items()))


if __name__ == "__main__":
    main()
