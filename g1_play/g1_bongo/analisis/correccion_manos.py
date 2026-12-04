#!/usr/bin/env python3
"""Correccion de las manos para plan_bongo.py: la media de "mano real - mano planeada" de varias capturas.

Cada json de analisis/medir_manos.py --plan trae, para las manos que estaban en la espera, real_menos_planeada_mm.
Aqui se promedian por mano y se escribe correccion_manos.json con el mismo formato que lee plan_bongo.py --manos
(manos.<lado>.desplazamiento_mundo_mm), mas las medidas sueltas y su dispersion.

    python3 analisis/correccion_manos.py analisis/resultados/manos_captura_*.json

Con --respecto modelo (para un plan hecho con el cuerpo medido, plan_bongo.py --cuerpo con la postura real): la media
de "mano real - modelo con las juntas y el cuerpo medidos" (desplazamiento_mundo_mm, la ICP de medir_manos.py) de
todas las manos de las capturas, esten tocando o en la espera: lo que no explican ni las juntas ni el cuerpo. A cada
una se le resta, a lo largo de la normal de su parche, donde salio el parche en esa captura respecto al medido
(plano_en_esta_captura_mm): es el error de la camara en esa captura (la correccion con el suelo varia ~1 cm).
"""
import argparse, json, os
import numpy as np

RESULTADOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "resultados")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("medidas", nargs="+")
    ap.add_argument("--salida", default=os.path.join(RESULTADOS, "correccion_manos.json"))
    ap.add_argument("--medido", default=os.path.join(RESULTADOS, "bongo_medido.json"), help="las normales de los parches")
    ap.add_argument("--respecto", choices=("plan", "modelo"), default="plan",
                    help="plan: real - planeada en la espera; modelo: real - modelo con lo medido, todas las manos")
    a = ap.parse_args()
    clave = "real_menos_planeada_mm" if a.respecto == "plan" else "desplazamiento_mundo_mm"
    sueltas = {"der": [], "izq": []}
    for ruta in a.medidas:
        js = json.load(open(ruta))
        for lado, v in js["manos"].items():
            if clave in v:
                mm = np.array(v[clave], dtype=float)
                if a.respecto == "modelo" and np.isfinite(v.get("plano_en_esta_captura_mm", np.nan)):
                    n = np.array(json.load(open(a.medido))["parches"]["grande" if lado == "der" else "pequeno"]["normal"])
                    mm = mm - v["plano_en_esta_captura_mm"] * n
                sueltas[lado].append(dict(captura=js["captura"], plan=v.get("plan"), mm=mm.tolist()))
    manos = {}
    for lado, lista in sueltas.items():
        if not lista:
            raise SystemExit(f"no hay ninguna medida de la mano {lado} en la espera")
        x = np.array([s["mm"] for s in lista])
        manos[lado] = dict(desplazamiento_mundo_mm=x.mean(0).tolist(), desviacion_mm=x.std(0).tolist(),
                           medidas=lista)
        print(f"mano {lado}: {np.round(x.mean(0), 1)} mm (desviacion {np.round(x.std(0), 1)}, {len(x)} capturas)")
    with open(a.salida, "w") as f:
        json.dump(dict(que="mano real - mano planeada, en la espera (analisis/medir_manos.py --plan)" if a.respecto == "plan"
                       else "mano real - modelo con las juntas y el cuerpo medidos (analisis/medir_manos.py)", manos=manos),
                  f, indent=1)
    print(a.salida)


if __name__ == "__main__":
    main()
