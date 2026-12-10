#!/usr/bin/env python3
"""Como responde el brazo a rt/arm_sdk: registro de robot/tocar_bongo.py --etapa identificar (250 Hz).

En cada bloque de kp (40, 80, 120 con rt/arm_sdk; 1, 2 y 3 veces el del entrenamiento con la politica) hay escalones de 6 grados en 0.2 s del codo y del hombro pitch de los dos brazos.
Para cada junta y bloque se ajusta a la respuesta medida un filtro de primer orden de la consigna (constante de
tiempo tau, mas un retraso puro), y se mira el par medido: si el robot usara el kp que se le manda, la respuesta
seria mas rapida y el par mas alto con kp mas alto.

    python3 analisis/identificar_brazo.py robot/logs/tocar_bongo_identificar_<fecha>.csv
"""
import argparse, os, sys
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.dirname(AQUI)]
import analizar_golpes as A      # noqa: E402

JUNTAS = {3: "hombro pitch izq", 6: "codo izq", 10: "hombro pitch der", 13: "codo der"}


def filtro(x, t, tau, retraso):
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = y[i - 1] + (1 - np.exp(-(t[i] - t[i - 1]) / tau)) * (x[i] - y[i - 1])
    return np.interp(t - retraso, t, y)


def ajustar(t, qd, qm):
    mejor = None
    for tau in np.arange(0.01, 0.50, 0.01):
        for retraso in np.arange(0.0, 0.30, 0.01):   # hasta 0.3 (con 0.12 los dos paquetes salian en el tope)
            e = qm - filtro(qd, t, tau, retraso)
            rms = np.sqrt(np.mean(e ** 2))
            if mejor is None or rms < mejor[0]:
                mejor = (rms, tau, retraso)
    return mejor


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("registro")
    a = ap.parse_args()
    t, fase, qd, qm, tau = A.leer(a.registro)
    print(f"{os.path.basename(a.registro)}: {len(t) / t[-1]:.0f} muestras/s")
    # desde 2026-12-10 el registro de tocar_bongo_politica.py trae lo que deploy.py manda a los motores (cmd_<junta>):
    # entonces el retraso se parte en consigna -> deploy.py y deploy.py -> motor
    cab = open(a.registro).readline().strip().split(",")
    cmd = None
    if any(c.startswith("cmd_") for c in cab):
        i0 = cab.index(next(c for c in cab if c.startswith("cmd_")))
        filas = [l.strip().split(",") for l in open(a.registro).readlines()[1:]]
        cmd = np.array([[float(v) for v in r[i0:i0 + 17]] for r in filas])
    print(f"{'junta':18s} {'kp':>4s}  {'tau (s)':>7s} {'retraso':>7s} {'rms':>6s}   {'t 90 %':>6s}  {'par: salto medido (Nm)':>22s}")
    bloques = list(dict.fromkeys(f.split("_")[1][2:] for f in fase if f.startswith("id_kp")))
    for kp in bloques:
        s = np.flatnonzero(np.char.startswith(fase, f"id_kp{kp}_"))
        if not len(s):
            continue
        tt = t[s]
        for j, nombre in JUNTAS.items():
            rms, tc, ret = ajustar(tt, qd[s, j], qm[s, j])
            # tiempo al 90 % en el primer escalon (ida0), desde que empieza la consigna
            i0 = np.flatnonzero(fase[s] == f"id_kp{kp}_ida0")
            t90 = np.nan
            if len(i0):
                ini, objetivo = qm[s[i0[0]] - 1, j], qd[s[i0[-1]], j]
                lleg = np.flatnonzero(np.abs(qm[s[i0[0]]:s[-1], j] - ini) >= 0.9 * abs(objetivo - ini))
                t90 = (t[s[i0[0]] + lleg[0]] - t[s[i0[0]]]) if len(lleg) else np.nan
                salto = tau[s[i0[0]]:s[i0[0]] + 100, j]
                dpar = salto.max() - salto.min()
            print(f"{nombre:18s} {kp:>4s}  {tc:7.2f} {ret:7.2f} {np.degrees(rms):5.2f}g   {t90:6.2f}  {dpar:22.2f}")
            if cmd is not None and np.isfinite(cmd[s, j]).all():
                _, tc1, ret1 = ajustar(tt, qd[s, j], cmd[s, j])
                _, tc2, ret2 = ajustar(tt, cmd[s, j], qm[s, j])
                print(f"{'':18s} {'':>4s}  consigna -> deploy.py: tau {tc1:.2f} retraso {ret1:.2f}; "
                      f"deploy.py -> motor: tau {tc2:.2f} retraso {ret2:.2f}")


if __name__ == "__main__":
    main()
