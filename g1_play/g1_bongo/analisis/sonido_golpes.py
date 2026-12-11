#!/usr/bin/env python3
"""Cuanto suena cada golpe de una grabacion del microfono del bongo y, con la partitura, cuando suena.

Por golpe: el pico (dBFS) y cuanto tarda en caer 20 dB desde el maximo de la envolvente (RMS de 2 ms), que es lo que
resuena. Los golpes son los maximos de la envolvente por encima de --umbral, separados al menos --separacion s. Las
grabaciones son de analisis/grabar_micro.sh (ganancia 60), README §5d.

Con --partitura (y --desde / --hasta, los mismos de tocar_bongo_politica.py), cada golpe de la partitura se empareja
con el detectado mas cercano, despues de ajustar el desfase global. Da los golpes que no sonaron, la dispersion de la
puntualidad, el desfase de cada mano y la deriva. Los resumenes van por mano y velocity; con --compas N, por posicion en
el compas (el martillo de la extendida: --compas 8).

Con --espectro, el espectro medio de cada grupo de golpes (por mano y tipo y, con --compas, por posicion; sin partitura,
de todos): los 3 picos mas altos de 120 a 1500 Hz y el centroide. Sirve para ver si el bongo esta afinado como otro dia:
el 2026-12-11 los dos tambores sonaban un 5-8 % mas graves que el 2026-12-10 (el grande, abiertos a 516 y 270 Hz ->
475 y 255) y los abiertos del grande no destacaban, con el robot golpeando igual (README §5e).

    python3 analisis/sonido_golpes.py analisis/capturas/audio/<fecha>_<nombre>_g60.wav
    python3 analisis/sonido_golpes.py <wav> --partitura Am_blancas_simple_119bpm.json [--hasta 9.6]
    python3 analisis/sonido_golpes.py <wav> --partitura Am_blancas_extendida_119bpm.json --hasta 8.1 --compas 8
    python3 analisis/sonido_golpes.py <wav> --partitura Am_blancas_extendida_119bpm.json --compas 8 --espectro
    python3 analisis/sonido_golpes.py <golpes a mano en el borde del grande>.wav --espectro     (al afinar)
"""
import argparse, csv, json, sys
import numpy as np
from scipy.io import wavfile


def leer_wav(ruta):
    """(fs, muestras en [-1, 1], un canal)."""
    fs, x = wavfile.read(ruta)
    x = x.astype(float) / 32768
    return fs, (x.mean(1) if x.ndim > 1 else x)


def golpes_wav(ruta, umbral=-53.0, separacion=0.15):
    """(fs, [(t, pico_dbfs, rms_db, caida_20db_ms)]) de cada golpe detectado."""
    fs, x = leer_wav(ruta)
    w = int(0.002 * fs)
    db = 20 * np.log10(np.sqrt(np.convolve(x ** 2, np.ones(w) / w, "same")) + 1e-9)
    pico = 20 * np.log10(np.abs(x) + 1e-9)
    cand = np.flatnonzero(db > umbral)
    res, i = [], 0
    while i < len(cand):
        s = cand[i]
        j = s + int(np.argmax(db[s:s + int(0.05 * fs)]))
        tramo = db[j:j + int(0.5 * fs)]
        bajo = np.flatnonzero(tramo < db[j] - 20)
        caida = bajo[0] / fs * 1000 if len(bajo) else float("nan")
        res.append((j / fs, float(pico[max(j - w, 0):j + w].max()), float(db[j]), caida))
        i = max(int(np.searchsorted(cand, j + int(separacion * fs))), i + 1)
    return fs, res


def emparejar(td, ts, tolerancia):
    """Para cada tiempo de la partitura ts, el indice del golpe detectado td que le toca (o -1), y el desfase global.
    El primer golpe del tramo es uno de los primeros detectados (el robot empieza por el): con un patron que se repite
    (el compas), cualquier desplazamiento de un paso empareja igual de bien, asi que entre los que mas emparejan vale
    el que pone el primer golpe antes (los que suenan antes del tramo serian ruido)."""
    mejor = (-1, 0.0)
    for i in range(min(len(td), 12)):
        off = td[i] - ts[0]
        d = np.abs(td[None, :] - (ts[:, None] + off)).min(1)
        n = int((d < tolerancia).sum())
        if n > mejor[0]:
            mejor = (n, off)
    off = mejor[1]
    idx, usado = np.full(len(ts), -1), set()
    for k, t in enumerate(ts):
        j = int(np.argmin(np.abs(td - (t + off))))
        if abs(td[j] - (t + off)) < tolerancia and j not in usado:
            idx[k] = j
            usado.add(j)
    return idx, off


def espectro(x, fs, tiempos, ventana=0.08, antes=0.003, nfft=8192):
    """(frecuencias, espectro de magnitud medio) de los golpes en tiempos (s): ventana de Hann desde antes s antes del
    maximo de la envolvente."""
    n = int(ventana * fs)
    h = np.hanning(n)
    sp = []
    for t in tiempos:
        j = int(t * fs) - int(antes * fs)
        if j >= 0 and j + n <= len(x):
            sp.append(np.abs(np.fft.rfft(x[j:j + n] * h, nfft)))
    return np.fft.rfftfreq(nfft, 1 / fs), (np.mean(sp, 0) if sp else None)


def picos(fr, sp, banda=(120.0, 1500.0), n=3, separacion=40.0):
    """Los n picos mas altos del espectro en la banda (Hz, separados al menos separacion) y el centroide."""
    b = (fr > banda[0]) & (fr < banda[1])
    res = []
    for f0 in fr[b][np.argsort(sp[b])[::-1]]:
        if all(abs(f0 - p) > separacion for p in res):
            res.append(float(f0))
        if len(res) == n:
            break
    return res, float((sp[b] * fr[b]).sum() / sp[b].sum())


def imprimir_espectro(etiqueta, x, fs, tiempos, ventana):
    fr, sp = espectro(x, fs, tiempos, ventana)
    if sp is None:
        return
    p, c = picos(fr, sp)
    print(f"  {etiqueta}: n {len(tiempos):3d}, picos {', '.join(f'{v:.0f}' for v in p)} Hz; centroide {c:.0f} Hz")


def resumen(etiqueta, sel, pico, caida):
    if not sel.any():
        return
    print(f"  {etiqueta}: n {sel.sum():3d}, pico {np.median(pico[sel]):6.1f} dBFS (de {pico[sel].min():.1f} a "
          f"{pico[sel].max():.1f}), cae 20 dB en {np.nanmedian(caida[sel]):3.0f} ms")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("wav")
    ap.add_argument("--umbral", type=float, default=-53.0, help="dB de la envolvente para un golpe (por defecto -53: "
                    "con -50 se perdian 4 suaves de la extendida del 2026-12-10; el ruido de los brazos llega a -55)")
    ap.add_argument("--separacion", type=float, default=0.15, help="s minimos entre golpes (por defecto 0.15: el "
                    "martillo va cada 0.252 s)")
    ap.add_argument("--partitura", help="la partitura tocada (.json, robots.unitree_g1_bongo)")
    ap.add_argument("--desde", type=float, default=0.0)
    ap.add_argument("--hasta", type=float, default=None)
    ap.add_argument("--compas", type=int, default=None, help="golpes por compas: resumen por posicion en el compas")
    ap.add_argument("--paso", type=float, default=None, help="s entre posiciones del compas (por defecto, el menor "
                    "intervalo de la partitura)")
    ap.add_argument("--tolerancia", type=float, default=0.08, help="s para emparejar (por defecto 0.08)")
    ap.add_argument("--detalle", action="store_true", help="una linea por golpe tambien con --partitura")
    ap.add_argument("--csv", help="escribe una fila por golpe")
    ap.add_argument("--espectro", action="store_true", help="el espectro medio de cada grupo de golpes (picos y "
                    "centroide, de 120 a 1500 Hz)")
    ap.add_argument("--espectro-ms", type=float, default=80.0, help="ms de cada golpe para el espectro (por defecto 80)")
    a = ap.parse_args()

    fs, g = golpes_wav(a.wav, a.umbral, a.separacion)
    td = np.array([x[0] for x in g])
    print(f"{a.wav}: {len(g)} golpes detectados (umbral {a.umbral:.0f} dB, separacion {a.separacion:.2f} s)")
    if not a.partitura:
        for t, p, r, c in g:
            print(f"  {t:8.3f} s  pico {p:6.1f} dBFS  rms {r:6.1f}  cae 20 dB en {c:4.0f} ms")
        if a.csv:
            with open(a.csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t_s", "pico_dbfs", "rms_db", "caida_20db_ms"])
                w.writerows(g)
        if a.espectro and len(g):
            fs, x = leer_wav(a.wav)
            print(f"espectro ({a.espectro_ms:.0f} ms desde cada golpe):")
            imprimir_espectro("todos los golpes", x, fs, td, a.espectro_ms / 1000)
        return

    datos = json.load(open(a.partitura))
    lista = datos["robots"]["unitree_g1_bongo"] if isinstance(datos, dict) else datos
    notas = [n for n in lista if float(n["time_s"]) >= a.desde - 1e-9
             and (a.hasta is None or float(n["time_s"]) <= a.hasta + 1e-9)]
    ts = np.array([float(n["time_s"]) for n in notas])
    mano = np.array([str(n.get("hand", "")).upper() for n in notas])
    vel = np.array([float(n.get("velocity", 1.0)) for n in notas])
    tipo = np.array([str(n.get("stroke", "ABIERTO")).upper() for n in notas])
    idx, off = emparejar(td, ts, a.tolerancia)
    ok = idx >= 0
    pico = np.array([g[j][1] if j >= 0 else np.nan for j in idx])
    caida = np.array([g[j][3] if j >= 0 else np.nan for j in idx])
    tr = np.array([td[j] if j >= 0 else np.nan for j in idx])
    print(f"partitura: {len(ts)} golpes (de {ts[0]:.3f} a {ts[-1]:.3f} s); suenan {ok.sum()}/{len(ts)}; detectados "
          f"sin golpe en la partitura: {len(td) - ok.sum()} (fuera del tramo, o ruido)")
    if (~ok).any():
        print("  no suenan (n.º en el tramo, s de la partitura, mano): " + ", ".join(
            f"{k + 1} ({ts[k]:.3f}, {mano[k]})" for k in np.flatnonzero(~ok)[:20]))
    r = tr - ts - off
    r = (r - np.nanmean(r)) * 1000
    cuarto = max(len(ts) // 4, 1)
    print(f"puntualidad: la partitura empieza a {off + ts[0]:.3f} s de la grabacion; dispersion {np.nanstd(r):.1f} ms "
          f"(como mucho {np.nanmax(np.abs(r)):.0f}); deriva (ultimo cuarto - primero) "
          f"{np.nanmean(r[-cuarto:]) - np.nanmean(r[:cuarto]):+.1f} ms")
    manos = [m for m in ("RIGHT", "LEFT") if (mano == m).any()]
    if len(manos) == 2:
        dm = {m: np.nanmean(r[mano == m]) for m in manos}
        resto = np.concatenate([r[mano == m] - dm[m] for m in manos])
        print(f"  por mano: derecha {dm['RIGHT']:+.1f} ms, izquierda {dm['LEFT']:+.1f} ms; sin ese desfase, dispersion "
              f"{np.nanstd(resto):.1f} ms")
    if a.compas:
        paso = a.paso or float(np.min(np.diff(np.unique(np.round(ts, 4)))))
        pos = np.round(ts / paso).astype(int) % a.compas + 1
        print(f"por posicion en el compas ({a.compas} de {paso:.3f} s; desfase medio en ms):")
        for k in range(1, a.compas + 1):
            s = (pos == k) & ok
            if s.any():
                manos_k = "/".join(sorted({{"RIGHT": "der", "LEFT": "izq"}.get(m, m) for m in mano[pos == k]}))
                tipos_k = "/".join(sorted(set(tipo[pos == k])))
                resumen(f"pos {k} ({manos_k}, {tipos_k}, {np.nanmean(r[s]):+5.1f} ms)", s, pico, caida)
    print("por mano y velocity:")
    for m in manos:
        for v in sorted(set(vel[mano == m])):
            resumen(f"{'derecha' if m == 'RIGHT' else 'izquierda':9s} velocity {v:.2f}", (mano == m) & (vel == v) & ok,
                    pico, caida)
    if len(set(tipo)) > 1:
        print("por mano y tipo:")
        for m in manos:
            for ti in sorted(set(tipo[mano == m])):
                resumen(f"{'derecha' if m == 'RIGHT' else 'izquierda':9s} {ti:8s}", (mano == m) & (tipo == ti) & ok,
                        pico, caida)
    if a.espectro:
        fs, x = leer_wav(a.wav)
        print(f"espectro ({a.espectro_ms:.0f} ms desde cada golpe):")
        if a.compas:
            for k in range(1, a.compas + 1):
                s = (pos == k) & ok
                if s.any():
                    imprimir_espectro(f"pos {k}", x, fs, tr[s], a.espectro_ms / 1000)
        for m in manos:
            for ti in sorted(set(tipo[mano == m])):
                s = (mano == m) & (tipo == ti) & ok
                if s.any():
                    imprimir_espectro(f"{'derecha' if m == 'RIGHT' else 'izquierda':9s} {ti:8s}", x, fs, tr[s],
                                      a.espectro_ms / 1000)
    if a.detalle:
        for k in range(len(ts)):
            print(f"  {k + 1:4d} {ts[k]:8.3f} s {mano[k]:5s} v {vel[k]:.2f} {tipo[k]:8s} " + (
                f"suena a {tr[k]:8.3f} s ({r[k]:+5.1f} ms), pico {pico[k]:6.1f} dBFS, cae 20 dB en {caida[k]:3.0f} ms"
                if ok[k] else "NO SUENA"))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["n", "t_partitura_s", "mano", "velocity", "tipo", "t_grabacion_s", "desfase_ms", "pico_dbfs",
                        "caida_20db_ms"])
            for k in range(len(ts)):
                w.writerow([k + 1, ts[k], mano[k], vel[k], tipo[k], tr[k], r[k], pico[k], caida[k]])
        print(f"-> {a.csv}")


if __name__ == "__main__":
    sys.exit(main())
