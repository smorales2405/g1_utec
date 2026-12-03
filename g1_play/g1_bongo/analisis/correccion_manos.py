#!/usr/bin/env python3
"""Correccion de las manos para plan_bongo.py: la media de "mano real - mano planeada" de varias capturas.

Cada json de analisis/medir_manos.py --plan trae, para las manos que estaban en la espera, real_menos_planeada_mm.
Aqui se promedian por mano y se escribe correccion_manos.json con el mismo formato que lee plan_bongo.py --manos
(manos.<lado>.desplazamiento_mundo_mm), mas las medidas sueltas y su dispersion.

    python3 analisis/correccion_manos.py analisis/resultados/manos_captura_*.json
"""
import argparse, json, os
import numpy as np

RESULTADOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "resultados")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("medidas", nargs="+")
    ap.add_argument("--salida", default=os.path.join(RESULTADOS, "correccion_manos.json"))
    a = ap.parse_args()
    sueltas = {"der": [], "izq": []}
    for ruta in a.medidas:
        js = json.load(open(ruta))
        for lado, v in js["manos"].items():
            if "real_menos_planeada_mm" in v:
                sueltas[lado].append(dict(captura=js["captura"], plan=v["plan"], mm=v["real_menos_planeada_mm"]))
    manos = {}
    for lado, lista in sueltas.items():
        if not lista:
            raise SystemExit(f"no hay ninguna medida de la mano {lado} en la espera")
        x = np.array([s["mm"] for s in lista])
        manos[lado] = dict(desplazamiento_mundo_mm=x.mean(0).tolist(), desviacion_mm=x.std(0).tolist(),
                           medidas=lista)
        print(f"mano {lado}: {np.round(x.mean(0), 1)} mm (desviacion {np.round(x.std(0), 1)}, {len(x)} capturas)")
    with open(a.salida, "w") as f:
        json.dump(dict(que="mano real - mano planeada, en la espera (analisis/medir_manos.py --plan)", manos=manos),
                  f, indent=1)
    print(a.salida)


if __name__ == "__main__":
    main()
