#!/usr/bin/env python3
"""Cuanto se movio el bongo respecto al robot entre dos sesiones, sin el ajuste del suelo, y el bongo de hoy en el
marco del medido antes (para seguir usando el cuerpo y las manos medidos con el).

medir_bongo.py corrige el montaje de la camara con el plano del suelo, y esa correccion cambia de una sesion a otra
(2026-12-10: 4,8 grados; 2026-12-11: 1,5 grados, con el robot en la misma postura): comparar dos medidas corregidas
hace parecer que el bongo se movio 27 mm y 3 grados cuando no fue asi. Sin el ajuste (--sin-suelo: la camara del URDF y
la cinematica de las piernas), la diferencia entre las capturas de antes y las de ahora es lo que se movio el bongo.
Se suma a la colocacion del bongo medido antes (con el que se hicieron el cuerpo, las manos y los planes), y lo mismo a
sus parches (centro y borde: cuanto se movio cada uno; normal: cuanto giro).

    python3 analisis/bongo_movido.py --antes analisis/capturas/bongo_<antes>_1.npz analisis/capturas/bongo_<antes>_2.npz \\
        --ahora analisis/capturas/bongo_<ahora>_1.npz analisis/capturas/bongo_<ahora>_2.npz \\
        --medido analisis/resultados/bongo_medido.json --salida analisis/resultados/bongo_medido_<fecha>.json

Cada captura se mide con medir_bongo.py --politica --sin-suelo, que reescribe analisis/resultados/bongo_medido.json:
aqui se guarda antes y se deja como estaba. Si las capturas de una misma sesion difieren mas de 3 mm o 0,5 grados,
avisa.
"""
import argparse, json, os, shutil, subprocess, sys, tempfile
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RESULTADOS = os.path.join(AQUI, "resultados")
CAMPOS = ("distancia", "lateral", "giro", "inclinacion", "altura")


def medir_sin_suelo(capturas):
    """El bongo_medido.json de cada captura, medida con --politica --sin-suelo."""
    destino = os.path.join(RESULTADOS, "bongo_medido.json")
    copia = tempfile.NamedTemporaryFile(suffix=".json", delete=False).name
    habia = os.path.exists(destino)
    if habia:
        shutil.copy(destino, copia)
    res = []
    try:
        for cap in capturas:
            r = subprocess.run([sys.executable, os.path.join(AQUI, "medir_bongo.py"), cap, "--politica", "--sin-suelo"],
                               capture_output=True, text=True)
            if r.returncode:
                sys.exit(f"medir_bongo.py {cap}:\n{r.stdout[-800:]}{r.stderr[-800:]}")
            res.append(json.load(open(destino)))
            c = res[-1]["colocacion"]
            print(f"  {os.path.basename(cap)}: {c['distancia']:.4f} m, lateral {c['lateral'] * 100:+.2f} cm, giro "
                  f"{c['giro']:+.2f}, inclinacion {c['inclinacion']:+.2f} grados, altura {c['altura'] * 1000:+.1f} mm")
    finally:
        if habia:
            shutil.copy(copia, destino)
        os.unlink(copia)
    return res


def media(medidas, aviso):
    col = {k: float(np.mean([m["colocacion"][k] for m in medidas])) for k in CAMPOS}
    dif = {k: float(np.ptp([m["colocacion"][k] for m in medidas])) for k in CAMPOS}
    if dif["distancia"] > 0.003 or dif["lateral"] > 0.003 or dif["giro"] > 0.5 or dif["inclinacion"] > 0.5:
        print(f"  AVISO: las capturas de {aviso} difieren {dif['distancia'] * 1000:.1f} mm, lateral "
              f"{dif['lateral'] * 1000:.1f} mm, giro {dif['giro']:.2f} e inclinacion {dif['inclinacion']:.2f} grados")
    par = {tb: {k: np.mean([m["parches"][tb][k] for m in medidas], 0) for k in ("centro", "normal", "borde")}
           for tb in medidas[0]["parches"]}
    return col, par


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--antes", nargs="+", required=True, help="capturas de la sesion en que se midio --medido")
    ap.add_argument("--ahora", nargs="+", required=True, help="capturas de ahora")
    ap.add_argument("--medido", required=True, help="el bongo medido antes (bongo_medido.json, con su ajuste del suelo)")
    ap.add_argument("--salida", required=True)
    a = ap.parse_args()
    base = json.load(open(a.medido))          # antes de medir nada: medir_bongo.py reescribe bongo_medido.json
    print("antes (sin el ajuste del suelo):")
    col0, par0 = media(medir_sin_suelo(a.antes), "antes")
    print("ahora (sin el ajuste del suelo):")
    col1, par1 = media(medir_sin_suelo(a.ahora), "ahora")
    delta = {k: col1[k] - col0[k] for k in CAMPOS}
    print(f"se movio: distancia {delta['distancia'] * 1000:+.1f} mm, lateral {delta['lateral'] * 1000:+.1f} mm, giro "
          f"{delta['giro']:+.2f}, inclinacion {delta['inclinacion']:+.2f} grados, altura {delta['altura'] * 1000:+.1f} mm")
    for tb in par0:
        dc = (par1[tb]["centro"] - par0[tb]["centro"]) * 1000
        print(f"  el centro del parche {tb}: ({dc[0]:+.1f}, {dc[1]:+.1f}, {dc[2]:+.1f}) mm (x adelante, y a la izquierda "
              "del robot)")
    nuevo = dict(base)
    nuevo["colocacion"] = {k: base["colocacion"][k] + delta[k] for k in CAMPOS}
    if "parches" in base:
        nuevo["parches"] = {}
        for tb, p in base["parches"].items():
            q = dict(p)
            for k in ("centro", "borde"):
                q[k] = (np.array(p[k]) + par1[tb][k] - par0[tb][k]).tolist()
            n = np.array(p["normal"]) + par1[tb]["normal"] - par0[tb]["normal"]
            q["normal"] = (n / np.linalg.norm(n)).tolist()
            nuevo["parches"][tb] = q
    nuevo["captura"] = (f"{os.path.basename(a.medido)} ({base.get('captura', '?')}) + lo que se movio sin el ajuste del "
                        f"suelo: {' '.join(map(os.path.basename, a.antes))} -> {' '.join(map(os.path.basename, a.ahora))}")
    nuevo["movido"] = dict(delta=delta, antes_sin_suelo=col0, ahora_sin_suelo=col1)
    json.dump(nuevo, open(a.salida, "w"), indent=1, default=float)
    c = nuevo["colocacion"]
    print(f"bongo de ahora: {c['distancia']:.3f} m, lateral {c['lateral'] * 100:+.1f} cm, giro {c['giro']:+.1f}, "
          f"inclinacion {c['inclinacion']:+.1f} grados, altura {c['altura'] * 1000:+.0f} mm\n  -> {a.salida}")


if __name__ == "__main__":
    main()
