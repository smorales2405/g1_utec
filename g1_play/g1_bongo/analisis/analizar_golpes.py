#!/usr/bin/env python3
"""Donde llego cada golpe o toque, con el registro de robot/tocar_bongo.py (q medida a 50 Hz).

Para cada bajada (fases <mano>_<punto>_baja/_abajo/_sube): la mano real se estima con la cinematica del modelo con la
q medida (pelvis y cintura de Regular, como en el plan) mas la correccion medida de esa mano (correccion_manos.json:
mano real - planeada). Da la altura minima de las puntas de los 4 dedos sobre el parche medido (negativo: pasan del
plano, es decir, empujan el parche), cuando llega (desde que empieza a bajar), con que velocidad las puntas cruzan
el plano del parche (lo que hace que suene: a 0.10 m/s a veces no suena) y donde cae el centro de las puntas en el
parche: r (hacia el robot; el borde de abajo esta en el radio) y t (a lo ancho). Ademas, el mayor error de
seguimiento de cada fase. Con --correccion no (en el simulador) no se corrige la mano.

    python3 analisis/analizar_golpes.py robot/logs/tocar_bongo_golpes_<fecha>.csv

Con un registro de tocar_bongo_politica.py (trae las piernas): la pelvis de cada muestra sale de las piernas, con
los pies donde estaban al medir el bongo (modelo/cuerpo.py, el reposo de bongo_medido.json), y la correccion por
defecto es correccion_manos_politica.json (mano real - modelo con lo medido).
"""
import argparse, json, os, sys
import numpy as np
import mujoco

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [AQUI, BONGO, os.path.join(BONGO, "modelo")]
import g1                      # noqa: E402
import escena                  # noqa: E402
import colocacion as C         # noqa: E402

JUNTAS = [g1.MOTORES[i] for i in g1.ARM_SDK]
MANOS = {"der": ("right", "grande"), "izq": ("left", "pequeno")}


def leer(ruta, piernas=False):
    filas = [l.strip().split(",") for l in open(ruta).readlines()[1:]]
    t = np.array([float(r[0]) for r in filas])
    fase = np.array([r[1] for r in filas])
    x = np.array([[float(v) for v in r[3:]] for r in filas])
    if piernas:                     # tocar_bongo_politica.py: las 12 de las piernas al final (o None)
        return t, fase, x[:, :17], x[:, 17:34], x[:, 34:51], (x[:, 51:63] if x.shape[1] >= 63 else None)
    return t, fase, x[:, :17], x[:, 17:34], x[:, 34:51]


def bajadas(fase):
    """(mano, punto, inicio, fin) de cada bajada: de <mano>_<punto>_baja al final de su _sube."""
    res, i = [], 0
    while i < len(fase):
        partes = fase[i].split("_")
        if len(partes) == 3 and partes[0] in MANOS and partes[2] == "baja":
            j = i
            while j < len(fase) and fase[j].startswith(f"{partes[0]}_{partes[1]}_") and not fase[j].endswith("cambio"):
                j += 1
            res.append((partes[0], partes[1], i, j))
            i = j
        else:
            i += 1
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("registro")
    ap.add_argument("--medido", default=os.path.join(AQUI, "resultados", "bongo_medido.json"))
    ap.add_argument("--correccion", default=None, help="por defecto correccion_manos.json (Regular) o "
                    "correccion_manos_politica.json (politica); 'no' en el simulador")
    a = ap.parse_args()
    t, fase, qd, qm, _, piernas = leer(a.registro, piernas=True)
    if a.correccion is None:
        a.correccion = os.path.join(AQUI, "resultados", "correccion_manos_politica.json" if piernas is not None
                                    else "correccion_manos.json")
    err = np.degrees(np.abs(qm - qd))[:, 3:]
    print(f"{os.path.basename(a.registro)}: {t[-1]:.1f} s\nmayor error de seguimiento por fase (grados):")
    for nombre in dict.fromkeys(fase):
        s = fase == nombre
        k = int(err[s].max(0).argmax()) + 3
        print(f"  {nombre:20s} {err[s].max():5.1f}  ({JUNTAS[k]})")

    med = json.load(open(a.medido))
    col = med["colocacion"]
    corr = json.load(open(a.correccion))["manos"] if a.correccion != "no" else {}
    m = escena.cargar()
    d = mujoco.MjData(m)
    escena.colocar(m, distancia=col["distancia"], lateral=col["lateral"], altura=col["altura"],
                   inclinacion=col["inclinacion"], giro=col["giro"])
    q0 = d.qpos.copy()
    qadr = np.array([m.joint(n).qposadr[0] for n in JUNTAS])
    pelvis_de = None
    if piernas is not None:                      # con la politica: la pelvis de cada muestra, por las piernas
        import cuerpo
        cu = cuerpo.Cuerpo(np.array(med["q"]))
        def pelvis_de(i):
            q29 = np.zeros(g1.N_MOTORES)
            q29[g1.PIERNAS], q29[g1.ARM_SDK] = piernas[i], qm[i]
            cuerpo.poner_pelvis(m, *cu.pelvis(q29))
        print(f"con la politica: la pelvis por las piernas, con los pies del reposo de {os.path.basename(a.medido)}")
    print("\nbajadas: altura minima de las puntas sobre el parche (negativo: lo empujan), cuando, y donde (r, t)")
    for lado, punto, i0, i1 in bajadas(fase):
        body, tambor = MANOS[lado]
        geo = C.geometria_mano(m, d, body)
        b = m.body(f"{body}_rubber_hand").id
        c, n = np.array(med["parches"][tambor]["centro"]), np.array(med["parches"][tambor]["normal"])
        er = np.array([-1.0, 0.0, 0.0]) - (-n[0]) * n
        er /= np.linalg.norm(er)
        et = np.cross(n, er)
        dd = np.array(corr.get(lado, {}).get("desplazamiento_mundo_mm", [0, 0, 0])) / 1000
        mejor, alturas = None, []
        for i in range(i0, i1):
            if pelvis_de is not None:
                pelvis_de(i)
            d.qpos[:] = q0
            d.qpos[qadr] = qm[i]
            mujoco.mj_kinematics(m, d)
            puntas = d.xpos[b] + geo["centros"] @ d.xmat[b].reshape(3, 3).T + dd
            h = ((puntas - c) @ n - geo["radios"]).min()
            alturas.append(h)
            if mejor is None or h < mejor[0]:
                rel = (puntas - np.outer(geo["radios"], n)).mean(0) - c
                mejor = (h, t[i] - t[i0], rel @ er, rel @ et)
        alturas = np.array(alturas)
        v = np.gradient(alturas, t[i0:i1])
        cruce = np.flatnonzero(alturas < 0)
        v_cruce = f"cruza a {-v[cruce[0]]:.2f} m/s" if len(cruce) else "no cruza"
        R = m.geom(f"parche_{tambor}").size[0]
        objetivo = 0.0 if punto == "centro" else R - C.BORDE
        print(f"  {lado} {punto:6s}: {mejor[0] * 1000:+6.1f} mm a los {mejor[1]:.2f} s, {v_cruce}; r "
              f"{mejor[2] * 1000:+4.0f} mm (objetivo {objetivo * 1000:+.0f}), t {mejor[3] * 1000:+4.0f} mm")


if __name__ == "__main__":
    main()
