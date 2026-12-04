#!/usr/bin/env python3
"""Detecta los golpes de un WAV del microfono del bongo y dice en que tambor sono cada uno.

Las grabaciones se hacen con grabar_micro.sh (ganancia 60). El clasificador compara el espectro de cada golpe
con el promedio de dos grabaciones de referencia, una con golpes solo en la hembra y otra solo en el macho.
Las referencias tienen que ser de la MISMA posicion del microfono: entre posiciones no se transfiere.

  python3 clasificar_golpes.py --hembra REF_H.wav --macho REF_M.wav NUEVO.wav [--orden HMHMHM] [--grafica F.png]
                               [--separacion 0.4]
  python3 clasificar_golpes.py --hembra REF_H_CENTRO.wav --hembra REF_H_BORDE.wav --macho REF_M_CENTRO.wav \
                               --macho REF_M_BORDE.wav NUEVO.wav
      con varias referencias por tambor (--hembra y --macho se repiten) (p. ej. golpes en el centro y en el borde), cada una tiene su promedio: el
      golpe es del tambor de la referencia mas cercana, y se dice cual (asi tambien sale si fue centro o borde).
  python3 clasificar_golpes.py --reproducir     repite las pruebas del 2026-12-03/04 (necesita sus WAV)

Para golpes del robot, usar referencias tocadas por el robot: con las de golpes a mano casi adivina (README §5c y §5d).
"""
import argparse
import sys
import warnings
import wave
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore", message="A NumPy version")  # scipy del sistema con un numpy mas nuevo
from scipy.signal import find_peaks  # noqa: E402

# Con ganancia 60 los golpes llegan entre -39 y -29.6 dBFS y el resto queda por debajo de -50.
UMBRAL_DBFS = -50.0
# Separacion minima entre dos golpes (s). Con el robot tocando cada 0,5 s, dos golpes seguidos llegan a 0,48 s:
# con 0,5 se perdian 3 o 4 de 10. De 0,35 a 0,45 las pruebas a mano (--reproducir) dan lo mismo que con 0,5; con 0,3
# un golpe a mano sale doble.
SEPARACION_S = 0.4
# Tope del microfono con ganancia 60: un golpe que llega aqui esta recortado y su fuerza no se puede medir.
TOPE_DBFS = -30.0
BANDAS_HZ = np.geomspace(150, 3000, 27)
NFFT = 65536
CAPTURAS = Path(__file__).resolve().parent / "capturas" / "audio"


def db(v):
    return 20 * np.log10(v + 1e-12)


def detectar(ruta, umbral=UMBRAL_DBFS, separacion=SEPARACION_S):
    """Lista de golpes: instante (s), pico (dBFS), espectro de potencia de los primeros 200 ms y sus frecuencias."""
    with wave.open(str(ruta)) as w:
        fs, canales = w.getframerate(), w.getnchannels()
        x = np.frombuffer(w.readframes(w.getnframes()), np.int16).reshape(-1, canales)[:, 0] / 32768
    x = x - x.mean()
    n = int(0.01 * fs)
    rms = np.sqrt(np.convolve(x ** 2, np.ones(n) / n, "same"))
    candidatos, _ = find_peaks(rms, height=10 ** (-62 / 20), distance=int(separacion * fs))
    golpes = []
    for p in candidatos:
        a = max(p - int(0.05 * fs), 0)
        tramo = x[a:p + int(0.2 * fs)]
        ini = a + np.argmax(np.abs(tramo) > 0.2 * np.abs(tramo).max())  # comienzo del ataque
        s = x[max(ini - int(0.002 * fs), 0):ini + int(0.2 * fs)]
        pico = float(db(np.abs(s).max()))
        if pico > umbral:
            golpes.append({"t": ini / fs, "pico": pico, "P": np.abs(np.fft.rfft(s, NFFT)) ** 2,
                           "f": np.fft.rfftfreq(NFFT, 1 / fs)})
    return golpes


def rasgos(golpe):
    """Forma del espectro en bandas logaritmicas, sin depender del volumen del golpe."""
    P, f = golpe["P"], golpe["f"]
    v = np.array([10 * np.log10(P[(f >= a) & (f < b)].sum() + 1e-12) for a, b in zip(BANDAS_HZ[:-1], BANDAS_HZ[1:])])
    v = np.maximum(v - v.max(), -40)
    return v - v.mean()


def centroides(vectores, etiquetas, grupos=None):
    """Promedio de cada tambor ('H', 'M') o, con grupos (la referencia de cada golpe), de cada (tambor, grupo)."""
    claves = etiquetas if grupos is None else list(zip(etiquetas, grupos))
    return {k: np.mean([v for v, c in zip(vectores, claves) if c == k], axis=0) for k in dict.fromkeys(claves)}


def tambor(clave):
    return clave if isinstance(clave, str) else clave[0]


def clasificar(vector, cent):
    """Tambor de la referencia mas cercana ('H' o 'M'), confianza entre 0.5 (dudoso) y 1 (con la referencia mas cercana
    del otro tambor) y la clave de esa referencia."""
    d = {k: np.linalg.norm(vector - m) for k, m in cent.items()}
    k = min(d, key=d.get)
    otro = min(dd for kk, dd in d.items() if tambor(kk) != tambor(k))
    return tambor(k), otro / (d[k] + otro), k


def nombre_referencia(ruta):
    """De '20261204_160607_robot_ref_borde_grande_g60.wav', 'robot_ref_borde_grande'."""
    partes = Path(ruta).stem.split("_")
    if len(partes) > 2 and partes[0].isdigit() and partes[1].isdigit():
        partes = partes[2:]
    if partes and partes[-1].startswith("g") and partes[-1][1:].isdigit():
        partes = partes[:-1]
    return "_".join(partes) or Path(ruta).stem


def referencias(hembra, macho, umbral, separacion=SEPARACION_S):
    """Rasgos de los golpes de las referencias (una o varias grabaciones por tambor): vectores, tambor y grupo (el
    nombre de su grabacion) de cada golpe."""
    vectores, etiquetas, grupos = [], [], []
    for rutas, c in ((hembra, "H"), (macho, "M")):
        for ruta in ([rutas] if isinstance(rutas, (str, Path)) else rutas):
            golpes = detectar(ruta, umbral, separacion)
            if not golpes:
                sys.exit(f"{ruta}: no se detecto ningun golpe (umbral {umbral} dBFS)")
            vectores += [rasgos(g) for g in golpes]
            etiquetas += [c] * len(golpes)
            grupos += [nombre_referencia(ruta)] * len(golpes)
    return vectores, etiquetas, grupos


def dejando_uno_fuera(vectores, etiquetas, grupos=None):
    aciertos = 0
    for i, (v, e) in enumerate(zip(vectores, etiquetas)):
        quitar = lambda x: x[:i] + x[i + 1:]
        cent = centroides(quitar(vectores), quitar(etiquetas), None if grupos is None else quitar(grupos))
        aciertos += clasificar(v, cent)[0] == e
    return aciertos


def graficar(vectores, etiquetas, destino):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fc = np.sqrt(BANDAS_HZ[:-1] * BANDAS_HZ[1:])
    fig, ax = plt.subplots(figsize=(13, 5))
    for c, color, nombre in (("H", "C0", "hembra"), ("M", "C3", "macho")):
        V = np.array([v for v, e in zip(vectores, etiquetas) if e == c])
        ax.semilogx(fc, V.T, color=color, alpha=0.25, lw=0.8)
        ax.semilogx(fc, V.mean(0), color=color, lw=2.5, label=nombre)
    ax.set_xlabel("Hz")
    ax.set_ylabel("dB relativo")
    ax.set_title("referencias: cada golpe y su promedio")
    ax.grid(alpha=0.3, which="both")
    ax.legend()
    fig.tight_layout()
    fig.savefig(destino, dpi=110)


def reproducir():
    def archivo(hora):
        encontrados = sorted(CAPTURAS.glob(f"*_{hora}_*.wav"))
        if not encontrados:
            sys.exit(f"falta la grabacion de las {hora} en {CAPTURAS}")
        return encontrados[0]

    verdad_mezcla = list("HM" * 5)  # 10 golpes alternados empezando por la hembra
    posiciones = {"centro": ("215927", "220052", "220127"), "abajo": ("120556", "120645", "120804")}
    datos = {}
    for nombre, (h, m, x) in posiciones.items():
        vec, eti, _ = referencias(archivo(h), archivo(m), UMBRAL_DBFS)
        mezcla = [rasgos(g) for g in detectar(archivo(x))]
        datos[nombre] = (vec, eti, mezcla)
        cent = centroides(vec, eti)
        pred = "".join(clasificar(v, cent)[0] for v in mezcla)
        ok = sum(p == t for p, t in zip(pred, verdad_mezcla))
        print(f"{nombre:6s}: golpes H/M/mezcla {eti.count('H')}/{eti.count('M')}/{len(mezcla)} | "
              f"mezcla {pred} {ok}/{len(verdad_mezcla)} | dejando uno fuera {dejando_uno_fuera(vec, eti)}/{len(vec)}")
    vec_c, eti_c, _ = datos["centro"]
    vec_a, eti_a, mez_a = datos["abajo"]
    cent = centroides(vec_c, eti_c)
    prueba, verdad = vec_a + mez_a, eti_a + verdad_mezcla
    ok = sum(clasificar(v, cent)[0] == t for v, t in zip(prueba, verdad))
    print(f"entrenado en el centro y probado abajo: {ok}/{len(prueba)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("wav", nargs="?", help="grabacion a clasificar")
    ap.add_argument("--hembra", action="append", help="referencia con golpes solo en la hembra (tambor grande); se "
                    "puede repetir")
    ap.add_argument("--macho", action="append", help="referencia con golpes solo en el macho (tambor chico); se puede "
                    "repetir")
    ap.add_argument("--orden", help="tambores que debian sonar, p. ej. HMHMHM, para contar aciertos")
    ap.add_argument("--umbral", type=float, default=UMBRAL_DBFS, help="pico minimo de un golpe en dBFS")
    ap.add_argument("--separacion", type=float, default=SEPARACION_S, help="s minimos entre dos golpes")
    ap.add_argument("--grafica", help="guarda los espectros de las referencias en este PNG")
    ap.add_argument("--reproducir", action="store_true")
    args = ap.parse_args()

    if args.reproducir:
        reproducir()
        return
    if not (args.wav and args.hembra and args.macho):
        ap.error("hacen falta --hembra, --macho y la grabacion a clasificar")

    vec, eti, gru = referencias(args.hembra, args.macho, args.umbral, args.separacion)
    varias = len(args.hembra) > 1 or len(args.macho) > 1
    if varias and len(set(gru)) != len(args.hembra) + len(args.macho):
        sys.exit("con varias referencias, cada grabacion tiene que tener un nombre distinto")
    cent = centroides(vec, eti, gru if varias else None)
    golpes = detectar(args.wav, args.umbral, args.separacion)
    print(f"referencias: {eti.count('H')} golpes hembra, {eti.count('M')} macho; "
          f"dejando uno fuera acierta {dejando_uno_fuera(vec, eti, gru if varias else None)}/{len(vec)}")
    if varias:
        print("  " + ", ".join(f"{g} ({'hembra' if e == 'H' else 'macho'}): {gru.count(g)}" for e, g in dict.fromkeys(zip(eti, gru))))
    print(f"{len(golpes)} golpes en {args.wav}")
    pred = ""
    for g in golpes:
        c, conf, k = clasificar(rasgos(g), cent)
        pred += c
        tope = "  (al tope)" if g["pico"] > TOPE_DBFS else ""
        print(f"  t={g['t']:7.2f} s  {'hembra' if c == 'H' else 'macho ':6s}  confianza {conf:.2f}  "
              f"pico {g['pico']:6.1f} dBFS{tope}" + (f"  como {k[1]}" if varias else ""))
    if args.orden:
        orden = args.orden.upper()
        if len(orden) != len(pred):
            print(f"AVISO: --orden tiene {len(orden)} golpes y se detectaron {len(pred)}; no se cuentan aciertos")
        else:
            print(f"aciertos: {sum(p == t for p, t in zip(pred, orden))}/{len(orden)}")
    if args.grafica:
        graficar(vec, eti, args.grafica)
        print(f"grafica: {args.grafica}")


if __name__ == "__main__":
    main()
