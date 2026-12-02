#!/usr/bin/env python3
"""Mapa de analisis/resultados/colocacion.json: donde se cumplen las 4 tareas, el margen de las juntas y la
colocacion recomendada. -> analisis/resultados/mapa.png

    python3 analisis/mapa.py
"""
import json, os, sys, warnings
import numpy as np

warnings.filterwarnings("ignore")
import matplotlib                       # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt         # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import colocacion as C                  # noqa: E402

TAREAS = ("der_centro", "der_borde", "izq_centro", "izq_borde")


def main():
    datos = json.load(open(os.path.join(C.RESULTADOS, "colocacion.json")))
    C.DISTANCIAS, C.INCLINACIONES = np.array(datos["distancias"]), np.array(datos["inclinaciones"])
    D, I = C.DISTANCIAS, C.INCLINACIONES
    ok, robusto, margen, rec, por, tol = C.resumen(datos["filas"])
    cuantas = np.zeros(ok.shape)
    for (i, j), f in por.items():
        cuantas[i, j] = sum(f["tareas"][t]["ok"] for t in TAREAS)

    fig, ejes = plt.subplots(1, 2, figsize=(15, 6.5), constrained_layout=True)
    ext = (D[0] - 0.01, D[-1] + 0.01, I[0] - 2.5, I[-1] + 2.5)
    a = ejes[0]
    im = a.imshow(cuantas, origin="lower", extent=ext, aspect="auto", cmap="Greys", vmin=0, vmax=4)
    a.contour(D, I, ok.astype(float), levels=[0.5], colors="tab:green", linewidths=2)
    a.contour(D, I, robusto.astype(float), levels=[0.5], colors="tab:blue", linewidths=1.5, linestyles="--")
    fig.colorbar(im, ax=a, label="tareas que se cumplen (de 4)")
    a.set_title("Tareas cumplidas. Verde: las 4 (y sin choques entre brazos);\n"
                "azul discontinuo: robusta (tambien con ±4 cm y ±10 grados de error)")
    b = ejes[1]
    mm = np.ma.masked_invalid(np.where(ok, margen, np.nan))
    im2 = b.imshow(mm, origin="lower", extent=ext, aspect="auto", cmap="viridis")
    fig.colorbar(im2, ax=b, label="margen minimo a los limites de las juntas (grados)")
    b.contour(D, I, robusto.astype(float), levels=[0.5], colors="white", linewidths=1.5, linestyles="--")
    b.set_title("Donde se cumplen las 4: margen a los limites de las juntas")
    for ax in ejes:
        ax.set_xlabel("distancia: x del eje del stand (m); el robot en x = 0")
        ax.set_ylabel("inclinacion del bongo hacia el robot (grados)")
        if rec is not None:
            f = por[tuple(rec)]
            ax.plot(f["distancia"], f["inclinacion"], marker="*", ms=18, color="tab:red", mec="k")
    r = datos.get("recomendada")
    if r:
        fig.suptitle(f"Recomendada (estrella): distancia {r['distancia']:.2f} m, inclinacion {r['inclinacion']:+.0f} "
                     f"grados (altura minima). Con esa inclinacion vale de {r['distancia_rango'][0]:.2f} a "
                     f"{r['distancia_rango'][1]:.2f} m; con esa distancia, de {r['inclinacion_rango'][0]:+.0f} a "
                     f"{r['inclinacion_rango'][1]:+.0f} grados\nPuntas de los 4 dedos en el centro y a "
                     f"{C.BORDE * 1000:.0f} mm del borde de abajo de cada parche, con la mano derecha en el grande "
                     "y la izquierda en el pequeño")
    salida = os.path.join(C.RESULTADOS, "mapa.png")
    fig.savefig(salida, dpi=110)
    print(salida)


if __name__ == "__main__":
    main()
