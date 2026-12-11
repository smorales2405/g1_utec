#!/usr/bin/env python3
"""La postura del cuerpo con la politica de piernas, para plan_bongo.py --cuerpo: de un registro de
robot/tocar_bongo_politica.py (en el robot o en el simulador; trae las 29 juntas medidas).

  reposo   la media de la fase "entrada" (los brazos en la pose de reposo de la politica, como cuando se mide el bongo);
  trabajo  la media de la fase "espera" (las manos sobre los parches), sin su primer tercio (el cuerpo asentandose);
           con --fase golpes, la media mientras golpea (de la primera bajada a la ultima, etapa ritmo): el cuerpo
           con el que golpea en el borde no es el de la espera (2026-12-10: 2,8 grados mas atras, README §5c).
La pelvis sale de las piernas con los pies quietos (modelo/cuerpo.py): se escribe cuanto se movio de una a otra.
Con la politica, al llevar los brazos adelante, la pelvis va hacia atras y se inclina (en la simulacion, con el bongo
a 0.58 m: 62 mm y 5.3 grados), y las manos quedan mas altas y mas cerca del robot que en un plan con el cuerpo quieto.

Con --sim (el registro de sim/sim_politica.py de la misma corrida), ademas, donde quedaron las puntas de los dedos en
la espera respecto a su parche (lo del simulador, sin modelo de por medio): plan, 6 cm sobre el centro.

    python3 analisis/cuerpo_politica.py robot/logs/tocar_bongo_politica_espera_<fecha>.csv --salida cuerpo.json
                                        [--sim sim.csv]
    python3 analisis/cuerpo_politica.py robot/logs/tocar_bongo_politica_ritmo_<fecha>.csv --fase golpes \
                                        --comparar analisis/resultados/cuerpo_robot_borde_golpes.json
      (--comparar: el mismo resumen de otro cuerpo.json, p. ej. el del plan, para ver si el cuerpo cambio)

Antes de la primera espera en el robot (sin registro suyo): --desde un cuerpo.json de la simulacion y --reposo el
bongo_medido.json del robot (medido con --politica: su q es la del reposo real). El reposo es el real y la postura de
trabajo, el reposo real mas lo que cambiaron las piernas y la cintura en la simulacion:
    python3 analisis/cuerpo_politica.py --desde analisis/resultados/cuerpo_sim_politica.json \
                                        --reposo analisis/resultados/bongo_medido.json --salida cuerpo_robot.json
"""
import argparse, json, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [BONGO, os.path.join(BONGO, "modelo")]
import g1                      # noqa: E402
import cuerpo as CU            # noqa: E402


def leer(ruta):
    cab = open(ruta).readline().strip().split(",")
    filas = [l.strip().split(",") for l in open(ruta).readlines()[1:]]
    fase = np.array([r[1] for r in filas])
    x = np.array([[float(v) for v in r[2:]] for r in filas])
    col = {n: k for k, n in enumerate(cab[2:])}
    q29 = np.zeros((len(x), g1.N_MOTORES))
    for i, n in enumerate(g1.MOTORES):
        if f"med_{n}" not in col:
            sys.exit(f"{ruta}: no trae med_{n} (registro de tocar_bongo_politica.py, desde 2026-12-04)")
        q29[:, i] = x[:, col[f"med_{n}"]]
    return np.array([float(r[0]) for r in filas]), fase, q29


def resumir(c, qr, qe, nombre):
    """La pelvis en reposo, y cuanto se mueve de ahi a la postura de trabajo (la de la fase nombre)."""
    (p0, c0), (p1, c1) = c.pelvis(qr), c.pelvis(qe)
    r0, r1 = CU.rpy(CU._mat(c0)), CU.rpy(CU._mat(c1))
    print(f"  pelvis en reposo: a {p0[2]:.3f} m, roll {r0[0]:+.2f} pitch {r0[1]:+.2f} grados")
    print(f"  pelvis en {nombre}: se movio ({(p1 - p0)[0] * 1000:+.1f}, {(p1 - p0)[1] * 1000:+.1f}, "
          f"{(p1 - p0)[2] * 1000:+.1f}) mm, roll {r1[0] - r0[0]:+.2f} pitch {r1[1] - r0[1]:+.2f} yaw "
          f"{r1[2] - r0[2]:+.2f} grados (pitch {r1[1]:+.2f}); cintura {np.degrees(qe[12:15]).round(2)} grados")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("registro", nargs="?")
    ap.add_argument("--desde", help="cuerpo.json de la simulacion: su cambio de reposo a trabajo")
    ap.add_argument("--reposo", help="bongo_medido.json (o captura .npz) del robot: la q del reposo real (con un "
                    "registro: el reposo de donde se midio el bongo, en vez de la fase entrada; la politica no siempre "
                    "vuelve a la misma postura de reposo)")
    ap.add_argument("--fase", default="espera", help="la fase de trabajo del registro (por defecto espera; golpes: "
                    "mientras golpea, de la primera bajada a la ultima)")
    ap.add_argument("--comparar", help="otro cuerpo.json: su pelvis en reposo y en trabajo, para comparar")
    ap.add_argument("--salida", help="cuerpo.json para plan_bongo.py --cuerpo")
    ap.add_argument("--sim", help="registro de sim/sim_politica.py de la misma corrida")
    a = ap.parse_args()
    if a.desde:
        if not a.reposo or not a.salida:
            sys.exit("--desde necesita --reposo y --salida")
        sim = json.load(open(a.desde))
        qr = np.array(json.load(open(a.reposo))["q"] if a.reposo.endswith(".json") else np.load(a.reposo)["q"])
        qe = qr.copy()
        qe[:15] += np.array(sim["trabajo"])[:15] - np.array(sim["reposo"])[:15]      # piernas y cintura
        qe[15:] = np.array(sim["trabajo"])[15:]
        c = CU.Cuerpo(qr)
        (p0, c0), (p1, c1) = c.pelvis(qr), c.pelvis(qe)
        print(f"reposo de {os.path.basename(a.reposo)}; cambio de {sim.get('fuente', a.desde)}: la pelvis se mueve "
              f"{np.round((p1 - p0) * 1000, 0)} mm y {CU.rpy(CU._mat(c1))[1] - CU.rpy(CU._mat(c0))[1]:+.2f} grados de pitch")
        json.dump(dict(fuente=f"reposo {os.path.basename(a.reposo)} + cambio de {sim.get('fuente', '?')}",
                       reposo=qr.tolist(), trabajo=qe.tolist()), open(a.salida, "w"), indent=1)
        print(f"  -> {a.salida}")
        return
    if not a.registro:
        sys.exit("falta el registro (o --desde)")
    t, fase, q29 = leer(a.registro)
    ent = np.flatnonzero(fase == "entrada")
    if a.fase == "golpes":
        b = np.flatnonzero(np.char.endswith(fase.astype(str), "_baja"))
        esp = np.arange(b[0], b[-1] + 1) if len(b) else b
    else:
        esp = np.flatnonzero(fase == a.fase)
        esp = esp[len(esp) // 3:]
    if not len(ent) or not len(esp):
        sys.exit(f"el registro no tiene la fase entrada y {a.fase} (tocar_bongo_politica.py; golpes: etapa ritmo)")
    qr, qe = q29[ent].mean(0), q29[esp].mean(0)
    if a.reposo:
        qr = np.array(json.load(open(a.reposo))["q"] if a.reposo.endswith(".json") else np.load(a.reposo)["q"])
        print(f"  reposo de {os.path.basename(a.reposo)} (no la fase entrada)")
    c = CU.Cuerpo(qr)
    print(f"{os.path.basename(a.registro)}: reposo {len(ent)} muestras, {a.fase} {len(esp)} (de {t[esp[0]]:.1f} a "
          f"{t[esp[-1]]:.1f} s)")
    resumir(c, qr, qe, a.fase)
    print(f"  los dos pies difieren {c.desacuerdo(qe)[0] * 1000:.1f} mm")
    if a.comparar:
        o = json.load(open(a.comparar))
        print(f"{os.path.basename(a.comparar)} ({o.get('fuente', '?')}):")
        resumir(CU.Cuerpo(o["reposo"]), np.array(o["reposo"]), np.array(o["trabajo"]), "trabajo")
    if a.sim:
        cab = open(a.sim).readline().strip().split(",")
        x = np.loadtxt(a.sim, delimiter=",", skiprows=1)
        ini = cab.index(f"q_{g1.MOTORES[0]}")
        # la espera en el registro del simulador: las 29 juntas cerca de la media de la espera
        cerca = np.degrees(np.abs(x[:, ini:ini + 29] - qe)[:, 12:].max(1)) < 1.0
        if cerca.sum() < 10:
            print("  --sim: no encuentro la espera en el registro del simulador")
        else:
            s = x[cerca]
            for lado in ("der", "izq"):
                h, r, tt = (s[:, cab.index(f"{lado}_{k}")].mean() for k in ("altura_mm", "r_mm", "t_mm"))
                print(f"  {lado}: puntas a {h:.1f} mm sobre el parche, r {r:+.1f} t {tt:+.1f} mm (plan: 60, 0, 0)")
    if a.salida:
        fuente = os.path.basename(a.registro) + (" (media de piernas y cintura durante los golpes)" if a.fase == "golpes"
                                                 else "")
        json.dump(dict(fuente=fuente, reposo=qr.tolist(), trabajo=qe.tolist()),
                  open(a.salida, "w"), indent=1)
        print(f"  -> {a.salida}")


if __name__ == "__main__":
    main()
