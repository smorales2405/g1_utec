#!/usr/bin/env python3
"""Martillo en el robot: dedo a dedo, donde tocan las puntas en cada golpe y cuanto se acercan las manos.

Del registro de robot/tocar_bongo_politica.py --martillo, con las juntas medidas, la pelvis desde las piernas (el reposo
de --cuerpo) y la correccion de las manos (--manos): en cada golpe (fases <mano>_<tambor>_baja/abajo/sube), en el
instante en que la primera punta cruza el plano del parche, a que distancia del centro queda cada una de las 4 puntas
(indice, medio, anular, meñique); cuenta los golpes con alguna punta fuera del parche (a mas de su radio menos 6 mm: la
esfera de la punta), y la distancia minima entre las dos manos durante los golpes (en el modelo; las manos reales, en las
esperas, quedaban ~10 mm mas separadas). Con el centro de las 4 puntas dentro no basta (2026-12-08: el meñique de la
derecha caia en el aro y el golpe sonaba flojo).

    python3 analisis/martillo_dedos.py robot/logs/tocar_bongo_politica_ritmo_<fecha>.csv --cuerpo C --manos M
"""
import argparse, collections, json, os, sys
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(os.path.dirname(AQUI), "modelo"), os.path.dirname(AQUI)]
import colocacion as C        # noqa: E402
import cuerpo as CU           # noqa: E402
import plan_bongo as PB       # noqa: E402
import analizar_golpes as AG  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("registro")
    ap.add_argument("--cuerpo", required=True, help="cuerpo.json (su reposo: donde estan los pies)")
    ap.add_argument("--manos", required=True, help="correccion de las manos (correccion_manos.py)")
    ap.add_argument("--medido", default=os.path.join(C.RESULTADOS, "bongo_medido.json"))
    a = ap.parse_args()
    t, fase, qd, qm, tau, piernas = AG.leer(a.registro, piernas=True)
    cu = CU.Cuerpo(json.load(open(a.cuerpo))["reposo"])
    corr = {lado: np.array(v["desplazamiento_mundo_mm"]) / 1000 for lado, v in json.load(open(a.manos))["manos"].items()}
    C.GOLPE = "giro"
    C.iniciar()
    PB.colocar(json.load(open(a.medido))["colocacion"])
    m, d = C.E["m"], C.E["d"]
    qadr = np.array([m.joint(n).qposadr[0] for n in PB.JUNTAS])
    radio = {tb: m.geom(f"parche_{tb}").size[0] * 1000 for tb in ("grande", "pequeno")}
    md, mi = C.mano("der")["mano_geoms"], C.mano("izq")["mano_geoms"]
    ft = np.zeros(6)

    def poner(i):
        CU.poner_pelvis(m, *cu.pelvis(np.r_[piernas[i], qm[i]]))
        d.qpos[:] = C.E["q0"]
        d.qpos[qadr] = qm[i]
        mujoco.mj_kinematics(m, d)

    def puntas(lado, tb):
        h = C.mano(lado, tb)
        sid = m.site(f"centro_parche_{tb}").id
        n = d.site_xmat[sid].reshape(3, 3)[:, 2]
        er = np.array([-1.0, 0, 0]) - (np.array([-1.0, 0, 0]) @ n) * n
        er /= np.linalg.norm(er)
        et = np.cross(n, er)
        P = d.xpos[h["cuerpo"]] + h["centros"] @ d.xmat[h["cuerpo"]].reshape(3, 3).T + corr[lado] - d.site_xpos[sid]
        return (P @ n - h["radios"]) * 1000, np.hypot(P @ er, P @ et) * 1000

    golpes, i = [], 0
    while i < len(fase):
        p = fase[i].split("_")
        if len(p) == 3 and p[0] in ("der", "izq") and p[2] == "baja":
            j = i
            while j < len(fase) and fase[j].startswith(f"{p[0]}_{p[1]}_"):
                j += 1
            golpes.append((p[0], p[1], i, min(j + 30, len(fase))))
            i = j
        else:
            i += 1
    res, sin_llegar, peor = collections.defaultdict(list), collections.Counter(), (1.0, None)
    for lado, tb, i0, i1 in golpes:
        tocado = False
        for i in range(i0, i1):
            poner(i)
            if not tocado:
                h4, r4 = puntas(lado, tb)
                if h4.min() <= 0:
                    res[(lado, tb)].append(r4)
                    tocado = True
            if i % 2 == 0:
                mujoco.mj_comPos(m, d)
                x = min(mujoco.mj_geomDistance(m, d, g1, g2, 0.3, ft) for g1 in md for g2 in mi)
                if x < peor[0]:
                    peor = (x, t[i])
        if not tocado:
            sin_llegar[(lado, tb)] += 1
    print(f"{len(golpes)} golpes en {os.path.basename(a.registro)}")
    for k, v in sorted(res.items()):
        v = np.array(v)
        lim = radio[k[1]] - 6
        print(f"  {k[0]} en el {k[1]:7s}: {len(v)} golpes; puntas (indice, medio, anular, meñique) a {v.mean(0).round(0)} mm "
              f"del centro de media; la mas lejana {v.max():.0f}; golpes con alguna fuera (> {lim:.0f} mm): "
              f"{(v.max(1) > lim).sum()}" + (f"; {sin_llegar[k]} sin llegar al plano" if sin_llegar[k] else ""))
    print(f"  las dos manos (modelo): a {peor[0] * 1000:.0f} mm como poco (t = {peor[1]:.2f} s)")


if __name__ == "__main__":
    main()
