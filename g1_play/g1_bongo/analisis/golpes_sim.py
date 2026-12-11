#!/usr/bin/env python3
"""Los golpes en la simulacion, del registro de sim/sim_politica.py (--log): donde tocan y cuando.

En cada contacto de una mano (su fuerza pasa de 0 a mas, separado al menos 0,12 s del anterior), la distancia de las 4
puntas (indice a meñique) al centro del parche que toca (el mas cercano), con la pose del simulador (pelvis y juntas):
la media de cada punta, la mas lejana y cuantos golpes tienen alguna fuera (a mas del radio menos 6 mm: la esfera de
la punta). Con --partitura, la puntualidad: cada contacto de una mano con el golpe de esa mano en la partitura, en
orden, y la dispersion respecto a la mediana. Y el giro de la pelvis desde el primer contacto.

    python3 analisis/golpes_sim.py sim.csv --medido bongo.json [--partitura P.json --hasta 20]

--medido es el bongo con el que se lanzo la simulacion (sim_politica.py --medido), no el del robot.
"""
import argparse, collections, json, os, sys
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(os.path.dirname(AQUI), "modelo"), os.path.dirname(AQUI)]
import colocacion as C        # noqa: E402
import cuerpo as CU           # noqa: E402
import plan_bongo as PB       # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("registro", help="el --log de sim/sim_politica.py")
    ap.add_argument("--medido", required=True, help="el bongo de la simulacion (el --medido de sim_politica.py)")
    ap.add_argument("--partitura")
    ap.add_argument("--desde", type=float, default=0.0)
    ap.add_argument("--hasta", type=float, default=None)
    a = ap.parse_args()

    f = open(a.registro)
    cab = f.readline().strip().split(",")
    x = np.loadtxt(f, delimiter=",", ndmin=2)
    c = {k: i for i, k in enumerate(cab)}
    C.GOLPE = "giro"
    C.iniciar()
    PB.colocar(json.load(open(a.medido))["colocacion"])
    m, d = C.E["m"], C.E["d"]
    nombres = {m.joint(i).name for i in range(m.njnt)}
    juntas = [(m.joint(k[2:]).qposadr[0], c[k]) for k in cab if k.startswith("q_") and k[2:] in nombres]
    radio = {tb: m.geom(f"parche_{tb}").size[0] * 1000 for tb in ("grande", "pequeno")}

    def poner(fila):
        q = Rotation.from_euler("xyz", [fila[c["pelvis_roll"]], fila[c["pelvis_pitch"]], fila[c["pelvis_yaw"]]],
                                degrees=True).as_quat()
        CU.poner_pelvis(m, fila[[c["pelvis_x"], c["pelvis_y"], c["pelvis_z"]]], np.array([q[3], q[0], q[1], q[2]]))
        d.qpos[:] = C.E["q0"]
        for adr, j in juntas:
            d.qpos[adr] = fila[j]
        mujoco.mj_kinematics(m, d)

    def puntas(lado, tb):
        h = C.mano(lado, tb)
        sid = m.site(f"centro_parche_{tb}").id
        n = d.site_xmat[sid].reshape(3, 3)[:, 2]
        er = np.array([-1.0, 0, 0]) - (np.array([-1.0, 0, 0]) @ n) * n
        er /= np.linalg.norm(er)
        et = np.cross(n, er)
        P = d.xpos[h["cuerpo"]] + h["centros"] @ d.xmat[h["cuerpo"]].reshape(3, 3).T - d.site_xpos[sid]
        return np.hypot(P @ er, P @ et) * 1000

    t = x[:, 0]
    inicios, res = {}, collections.defaultdict(list)
    for lado in ("der", "izq"):
        F = x[:, c[f"{lado}_fuerza_N"]]
        ultimo, inicios[lado] = -1.0, []
        for i in range(1, len(x)):
            if F[i] > 0 and F[i - 1] <= 0 and t[i] - ultimo > 0.12:
                inicios[lado].append(t[i])
                poner(x[i])
                op = {tb: puntas(lado, tb) for tb in ("grande", "pequeno")}
                tb = min(op, key=lambda k: op[k].mean())
                res[(lado, tb)].append(op[tb])
            if F[i] > 0:
                ultimo = t[i]
    print(f"{os.path.basename(a.registro)}:")
    for (lado, tb), v in sorted(res.items()):
        v = np.array(v)
        lim = radio[tb] - 6
        print(f"  {lado} en el {tb:7s}: {len(v)} golpes; puntas (indice a meñique) a {v.mean(0).round(0)} mm del centro "
              f"de media; la mas lejana a {v.max():.0f} ({radio[tb] - v.max():.0f} del aro); con alguna fuera (> "
              f"{lim:.0f}): {(v.max(1) > lim).sum()}")
    if a.partitura:
        datos = json.load(open(a.partitura))
        p = [g for g in (datos["robots"]["unitree_g1_bongo"] if isinstance(datos, dict) else datos)
             if float(g["time_s"]) >= a.desde - 1e-9 and (a.hasta is None or float(g["time_s"]) <= a.hasta + 1e-9)]
        pares = []
        for lado, mano in (("der", "RIGHT"), ("izq", "LEFT")):
            sc = [float(g["time_s"]) for g in p if str(g["hand"]).upper() == mano]
            pares += list(zip(sc, inicios[lado]))
        dd = np.array([b - a_ for a_, b in pares])
        err = (dd - np.median(dd)) * 1000
        print(f"  contactos: der {len(inicios['der'])}, izq {len(inicios['izq'])} (partitura: {len(p)}); dispersion "
              f"{err.std():.1f} ms, como mucho {np.abs(err).max():.0f} ms")
    primeros = [v[0] for v in inicios.values() if v]
    if primeros:
        y = x[t > min(primeros) - 1][:, c["pelvis_yaw"]]
        print(f"  giro de la pelvis: de {y.min() - y[0]:+.1f} a {y.max() - y[0]:+.1f} grados")


if __name__ == "__main__":
    main()
