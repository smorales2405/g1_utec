#!/usr/bin/env python3
"""Donde caen las puntas y como llega la mano en cada golpe, del registro de robot/tocar_bongo_politica.py.

Con las juntas medidas, la pelvis desde las piernas (los pies donde estaban en el reposo de --cuerpo) y la correccion de
las manos, en el instante en que el centro de las 4 puntas (indice a meñique) cruza el plano del parche:
  r, t       el centro de las puntas respecto al centro del parche (r: hacia el robot; t: a lo ancho), en mm, y a cuanto
             queda del aro;
  lejana     la punta mas lejana del centro del parche (mm) y a cuanto queda del aro;
  hacia      la velocidad de las puntas hacia el parche al cruzarlo (m/s; en los 4 registros anteriores), y de lado;
  lo mas bajo  cuanto pasan las puntas del plano del parche del modelo (mm, negativo: por debajo). La mano real se para
             en el parche real: si sale distinto entre golpes que deberian ser iguales, el bongo no esta donde dice el
             modelo para alguno de ellos.
Por clase de golpe: en el martillo (fases <mano>_<tambor>_baja), cada posicion del compas, con --partitura; sin martillo
(fases <mano>_<punto>_baja), cada mano y punto (centro / borde). Ademas, el centro de las puntas de cada mano por cuartos
del registro (si se va moviendo a lo largo de la cancion). Con --juntas, cuanto se mueve y a que velocidad cada junta
del brazo en la bajada. Con --angulo, como llega la mano al cruzar: el angulo de la linea del origen de la mano (la
muñeca) al centro de las puntas respecto al parche (0: plana; 90: de punta), a que altura queda la muñeca sobre el
parche, hacia donde apuntan los dedos en el parche (grados desde r: 180, hacia el centro del parche; lo que pide
plan_bongo.py --dedos-borde) y cuanto se escalonan las 4 puntas en altura. El 2026-12-10 y el 2026-12-11 los abiertos
del grande llegaron igual (19-20 grados, la muñeca a 43-48 mm, los dedos a -173) y sonaron 7-9 dB distinto: era el
bongo desafinado (sonido_golpes.py --espectro, README §5e).

Las manos: --manos es la correccion de la espera sobre el centro; --manos-borde, la de las alzadas del borde (los golpes
en el borde la usan; por defecto, la misma). El bongo, --medido (el del plan con que se toco).

    python3 analisis/puntas_golpes.py robot/logs/tocar_bongo_politica_ritmo_<fecha>.csv \\
        --cuerpo analisis/resultados/cuerpo_robot_simple_20261211.json \\
        --manos analisis/resultados/correccion_manos_politica_borde.json \\
        --medido analisis/resultados/bongo_medido_20261211.json                       # la simple (todo en el borde)
    python3 analisis/puntas_golpes.py <registro> --cuerpo ... --medido ... \\
        --manos analisis/resultados/correccion_manos_politica_ultima.json \\
        --manos-borde analisis/resultados/correccion_manos_politica_borde.json \\
        --plan analisis/resultados/plan_extendida_20261211.json \\
        --partitura Am_blancas_extendida_119bpm.json --hasta 8.1 --juntas --angulo      # el martillo, por posicion
"""
import argparse, collections, csv, json, os, sys
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(os.path.dirname(AQUI), "modelo"), os.path.dirname(AQUI)]
import colocacion as C        # noqa: E402
import cuerpo as CU           # noqa: E402
import plan_bongo as PB       # noqa: E402
import analizar_golpes as AG  # noqa: E402

TAMBOR_DE = {"der": "grande", "izq": "pequeno"}     # sin martillo, cada mano en su tambor
VENTANA = 45                                         # registros tras el inicio de la bajada en los que buscar el cruce


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("registro")
    ap.add_argument("--cuerpo", required=True, help="cuerpo.json (su reposo: donde estan los pies)")
    ap.add_argument("--manos", required=True, help="correccion de las manos (correccion_manos.py)")
    ap.add_argument("--manos-borde", help="correccion de las manos para los golpes en el borde (por defecto --manos)")
    ap.add_argument("--medido", default=os.path.join(C.RESULTADOS, "bongo_medido.json"))
    ap.add_argument("--plan", help="el plan tocado: con martillo, que posiciones van al borde (sus abiertos)")
    ap.add_argument("--partitura", help="la partitura tocada: cada golpe con su posicion del compas, velocity y tipo")
    ap.add_argument("--desde", type=float, default=0.0)
    ap.add_argument("--hasta", type=float, default=None)
    ap.add_argument("--juntas", action="store_true", help="el movimiento de las juntas del brazo en cada bajada")
    ap.add_argument("--angulo", action="store_true", help="como llega la mano: angulo muñeca-puntas respecto al parche, "
                    "altura de la muñeca, direccion de los dedos, escalon entre las puntas")
    ap.add_argument("--csv", help="una fila por golpe")
    a = ap.parse_args()

    t, fase, qd, qm, tau, piernas = AG.leer(a.registro, piernas=True)
    if piernas is None:
        sys.exit(f"{a.registro}: sin las juntas de las piernas (registro de tocar_bongo_politica.py)")
    fase = np.array(fase).astype(str)
    cu = CU.Cuerpo(json.load(open(a.cuerpo))["reposo"])
    corr = {k: {lado: np.array(v["desplazamiento_mundo_mm"]) / 1000 for lado, v in json.load(open(f))["manos"].items()}
            for k, f in (("centro", a.manos), ("borde", a.manos_borde or a.manos))}
    C.GOLPE = "giro"
    C.iniciar()
    PB.colocar(json.load(open(a.medido))["colocacion"])
    m, d = C.E["m"], C.E["d"]
    qadr = np.array([m.joint(n).qposadr[0] for n in PB.JUNTAS])
    radio = {tb: m.geom(f"parche_{tb}").size[0] * 1000 for tb in ("grande", "pequeno")}

    martillo = json.load(open(a.plan)).get("martillo") if a.plan else None
    notas = collections.defaultdict(list)          # por mano, las notas de la partitura en orden
    if a.partitura:
        datos = json.load(open(a.partitura))
        for g in (datos["robots"]["unitree_g1_bongo"] if isinstance(datos, dict) else datos):
            ts = float(g["time_s"])
            if ts >= a.desde - 1e-9 and (a.hasta is None or ts <= a.hasta + 1e-9):
                notas[{"RIGHT": "der", "LEFT": "izq"}[str(g["hand"]).upper()]].append(g)

    # las bajadas: tramos seguidos de una fase <mano>_<x>_baja
    bajadas = []
    for i in range(len(fase)):
        f = fase[i]
        if f.endswith("_baja") and (i == 0 or fase[i - 1] != f):
            fin = i
            while fin < len(fase) and fase[fin] == f:
                fin += 1
            lado, x = f.split("_")[:2]
            bajadas.append((i, fin, lado, x))
    if not bajadas:
        sys.exit(f"{a.registro}: sin fases <mano>_<...>_baja (etapa ritmo o toques)")

    def poner(i):
        CU.poner_pelvis(m, *cu.pelvis(np.r_[piernas[i], qm[i]]))
        d.qpos[:] = C.E["q0"]
        d.qpos[qadr] = qm[i]
        mujoco.mj_kinematics(m, d)

    def puntas(lado, tb, c):
        """(centro r, centro t, altura minima sobre el plano, radio de la mas lejana) en mm, y (angulo muñeca-puntas
        respecto al parche, grados; altura de la muñeca, mm; direccion de los dedos desde r, grados; escalon entre las
        puntas, mm)."""
        h = C.mano(lado, tb)
        sid = m.site(f"centro_parche_{tb}").id
        n = d.site_xmat[sid].reshape(3, 3)[:, 2]
        er = np.array([-1.0, 0, 0]) - (np.array([-1.0, 0, 0]) @ n) * n
        er /= np.linalg.norm(er)
        et = np.cross(n, er)
        muneca = d.xpos[h["cuerpo"]] + c - d.site_xpos[sid]
        P = muneca + h["centros"] @ d.xmat[h["cuerpo"]].reshape(3, 3).T
        alt = (P @ n) - h["radios"]
        f = P.mean(0) - muneca
        fp = f - (f @ n) * n
        return np.array([(P @ er).mean() * 1000, (P @ et).mean() * 1000, alt.min() * 1000,
                         np.hypot(P @ er, P @ et).max() * 1000, np.degrees(np.arcsin(-(f @ n) / np.linalg.norm(f))),
                         muneca @ n * 1000, np.degrees(np.arctan2(fp @ et, fp @ er)), (alt.max() - alt.min()) * 1000])

    cols = {lado: [k for k, n in enumerate(PB.JUNTAS) if n.startswith("right" if lado == "der" else "left")]
            for lado in ("der", "izq")}
    cuenta = collections.Counter()
    filas = []
    for i0, fin, lado, x in bajadas:
        k = cuenta[lado]
        cuenta[lado] += 1
        nota = notas[lado][k] if k < len(notas[lado]) else None
        pos = None
        if martillo:
            tb = x
            if nota is not None:
                pos = int(round(float(nota["time_s"]) / martillo.get("paso_s", 60 / 119 / 2))) % martillo.get("compas", 8) + 1
            punto = martillo.get("punto", "centro")
            borde = punto == "borde" or (punto == "mixto" and pos in martillo.get("abiertos", {}).get(lado, ()))
            clase = f"{lado} pos {pos}" if pos else f"{lado}_{tb}"
        else:
            tb = TAMBOR_DE[lado]
            borde = x == "borde"
            clase = f"{lado} {x}"
        c = corr["borde" if borde else "centro"][lado]
        P = []
        for i in range(i0, min(len(t), i0 + VENTANA)):
            poner(i)
            P.append(puntas(lado, tb, c))
        P = np.array(P)
        cr = np.flatnonzero(P[:, 2] <= 0)
        j = int(cr[0]) if len(cr) else int(np.argmin(P[:, 2]))
        j0 = max(j - 4, 0)
        v = (P[j] - P[j0]) / max(t[i0 + j] - t[i0 + j0], 1e-3) / 1000
        fila = dict(n=len(filas) + 1, lado=lado, tambor=tb, clase=clase, borde=borde, t_registro=t[i0 + j],
                    t_partitura=float(nota["time_s"]) if nota else None,
                    velocity=float(nota.get("velocity", 1.0)) if nota else None,
                    tipo=str(nota.get("stroke", "")).upper() if nota else None,
                    r=P[j, 0], t=P[j, 1], lejana=P[j, 3], aro_centro=radio[tb] - P[j, 0], aro_lejana=radio[tb] - P[j, 3],
                    hacia=-v[2], lado_ms=float(np.hypot(v[0], v[1])), bajo=P[:, 2].min(), bajada_s=t[fin - 1] - t[i0],
                    angulo=P[j, 4], muneca=P[j, 5], dedos=P[j, 6], escalon=P[j, 7])
        if a.juntas:
            i2 = min(fin + 5, len(t) - 1)
            seg = qm[i0:i2][:, cols[lado]]
            vel = np.abs(np.diff(seg, axis=0)) / np.diff(t[i0:i2])[:, None]
            fila["juntas"] = (np.degrees(seg.max(0) - seg.min(0)), np.degrees(vel.max(0)))
        filas.append(fila)

    for lado in ("der", "izq"):
        if cuenta[lado] and notas and cuenta[lado] != len(notas[lado]):
            print(f"AVISO: {lado}: {cuenta[lado]} bajadas en el registro y {len(notas[lado])} golpes en la partitura "
                  "(--desde / --hasta?): las posiciones pueden estar mal")
    print(f"{os.path.basename(a.registro)}: {len(filas)} golpes; bongo {os.path.basename(a.medido)}, cuerpo "
          f"{os.path.basename(a.cuerpo)}, manos {os.path.basename(a.manos)}"
          + (f" / borde {os.path.basename(a.manos_borde)}" if a.manos_borde else ""))
    clases = list(dict.fromkeys(f["clase"] for f in sorted(filas, key=lambda f: (f["lado"], f["clase"]))))
    for cl in clases:
        F = [f for f in filas if f["clase"] == cl]
        g = lambda k: np.array([f[k] for f in F], float)
        print(f"  {cl:10s} ({F[0]['tambor']}, {'borde' if F[0]['borde'] else 'centro'}): n {len(F):3d}; puntas r "
              f"{g('r').mean():+4.0f} t {g('t').mean():+3.0f} mm ({g('aro_centro').mean():.0f} del aro), la lejana a "
              f"{g('aro_lejana').min():.0f} del aro; hacia el parche {g('hacia').mean():.2f} m/s (min "
              f"{g('hacia').min():.2f}), de lado {g('lado_ms').mean():.2f}; lo mas bajo {g('bajo').mean():+.1f} mm")
        if a.angulo:
            print(f"  {'':10s} la mano llega a {g('angulo').mean():.1f} grados (muñeca-puntas respecto al parche; de "
                  f"{g('angulo').min():.1f} a {g('angulo').max():.1f}), la muñeca a {g('muneca').mean():.0f} mm sobre el "
                  f"parche, los dedos hacia {g('dedos').mean():+.0f} grados, las puntas escalonadas "
                  f"{g('escalon').mean():.1f} mm")
        if a.juntas:
            exc = np.mean([f["juntas"][0] for f in F], 0)
            vm = np.mean([f["juntas"][1] for f in F], 0)
            print(f"  {'':10s} bajada {g('bajada_s').mean():.3f} s; " + ", ".join(
                f"{PB.JUNTAS[c].replace('_joint', '').split('_', 1)[1]} {e:.1f} grados a {w:.0f} grados/s"
                for c, e, w in zip(cols[F[0]['lado']], exc, vm) if e > 1.5))
    for lado in ("der", "izq"):
        F = [f for f in filas if f["lado"] == lado and f["borde"] == any(g["borde"] for g in filas if g["lado"] == lado)]
        if len(F) >= 8:
            cuartos = np.array_split(np.arange(len(F)), 4)
            print(f"  {lado}, por cuartos (los golpes {'del borde' if F[0]['borde'] else 'del centro'}): " + " | ".join(
                f"r {np.mean([F[i]['r'] for i in s]):+.0f} t {np.mean([F[i]['t'] for i in s]):+.0f}" for s in cuartos))
    if a.csv:
        campos = [k for k in filas[0] if k != "juntas"]
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=campos, extrasaction="ignore")
            w.writeheader()
            w.writerows(filas)
        print(f"-> {a.csv}")


if __name__ == "__main__":
    main()
