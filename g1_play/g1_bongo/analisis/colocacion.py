#!/usr/bin/env python3
"""Busca la distancia y la inclinacion del bongo con las que el G1 toca los parches con las puntas de los 4 dedos.

Para cada colocacion del stand (distancia x inclinacion, altura en el minimo, centrado con el robot) se resuelven
cuatro tareas: la mano derecha en el parche grande y la izquierda en el pequeño, cada una en dos puntos:
  centro  el centro del parche;
  borde   la parte baja del parche, casi al borde: el centro de las 4 puntas a BORDE del borde, del lado del robot
          (con el bongo inclinado hacia el robot, es el punto mas bajo del parche).
Una tarea se cumple si existe una postura del brazo (7 juntas; la cintura, fija en Regular) en la que:
  - las 4 puntas de los dedos (sin el pulgar) tocan el parche: cada punta es una esfera ajustada a la malla de la
    mano de goma (r ~6 mm) y su distancia al plano del parche es su radio, +-TOL_PUNTA;
  - el centro de los 4 contactos esta en el punto pedido (+-TOL_CENTRO) y todos caen dentro del parche;
  - toca la yema, no el dorso: la direccion al parche, vista desde cada punta, a menos de CONO grados de la de la
    punta del dedo;
  - el resto de los dedos queda al menos HOLGURA por encima del plano del parche, y la palma y el pulgar al menos
    HOLGURA_PALMA;
  - nada choca (penetracion > TOL_PEN) con el bongo, el stand, el cuerpo ni el otro brazo, salvo la mano con su
    parche; y las juntas estan dentro de sus limites;
  - se puede golpear: la misma mano, ALZADA m mas arriba a lo largo de la normal del parche, tambien es alcanzable,
    y ni esa postura ni el camino de bajada (interpolado en las juntas) chocan con nada.
Y cada mano puede alternar: el camino entre sus dos posturas de alzada (centro y borde) no choca.
Ademas, las cuatro combinaciones de posturas de las dos manos (centro/borde x centro/borde) no chocan entre si.

Recomendada: la colocacion factible mas lejos del borde de la region factible, contando 1 paso de distancia (2 cm)
como 1 paso de inclinacion (5 grados); a igualdad, la de mas margen en las juntas. Asi aguanta mejor los errores al
colocar el bongo real. En ella se comprueba tambien cuanto se puede desplazar el bongo a un lado (lateral).

La IK es por minimos cuadrados (scipy least_squares) desde varias semillas: orientaciones de la mano con las yemas
hacia el parche y los dedos hacia delante o de lado, y las soluciones de la distancia anterior. Es cinematica: no
dice si el golpe sale bien con la dinamica (eso, sim/prueba_parches.py --posturas en el simulador).

    python3 analisis/colocacion.py [--procesos 16] [--rapido]      -> analisis/resultados/colocacion.json (~15 min)
    python3 analisis/colocacion.py --solo-resumen                   (otra vez el resumen, sin repetir la rejilla)
    python3 analisis/colocacion.py --cuerpo cuerpo.json             con la politica de piernas: el cuerpo en la
        postura "trabajo" de cuerpo.json (manos sobre los parches; plan_bongo.py --cuerpo), la distancia desde la pelvis
        en el reposo (donde se mide el bongo) -> analisis/resultados/colocacion_politica.json
"""
import argparse, json, os, sys, time, warnings
from multiprocessing import Pool
import numpy as np
import mujoco

warnings.filterwarnings("ignore")              # scipy 1.8 del sistema avisa por la version de numpy
from scipy.optimize import least_squares        # noqa: E402
from scipy.spatial import ConvexHull            # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path.insert(0, BONGO)
sys.path.insert(0, os.path.join(BONGO, "modelo"))
import escena  # noqa: E402

RESULTADOS = os.path.join(AQUI, "resultados")
DISTANCIAS = np.round(np.arange(0.10, 0.801, 0.02), 3)
INCLINACIONES = np.arange(-20.0, 90.1, 5.0)

DEDOS = {"indice": (18, 42), "medio": (-2, 20), "anular": (-25, -2), "menique": (-50, -25)}   # bandas en z (mm)
BORDE = 0.020            # m del borde del parche al centro de las puntas, en la tarea "borde"
BORDE_MANO = {}          # por mano ("der" / "izq"), si se quiere otro (plan_bongo.py --borde DER IZQ)
MARGEN_DISCO = 0.006     # cada contacto, al menos a 6 mm del borde
CONO = 35.0              # grados
HOLGURA = 0.003          # m: el resto de los dedos sobre el parche
HOLGURA_PALMA = 0.020    # m: la palma y el pulgar sobre el parche (las puntas son lo que toca)
PASOS_CAMINO = 5         # posturas intermedias que se comprueban en cada camino
ALZADA = 0.06            # m
TOL_PUNTA, TOL_CENTRO, TOL_PEN, TOL_GIRO = 0.003, 0.005, 0.002, np.radians(3)
GOLPE = "traslacion"
"""Como sale la alzada del contacto. "traslacion": la mano sube ALZADA a lo largo de la normal sin girar (con el brazo
estirado hacia el bongo, eso pide ~40 grados de codo y ~25 de muñeca: con deploy.py limitando cada junta a 3 rad/s, la
mano llega a ~0.2 m/s). "giro": las puntas suben ALZADA con el menor movimiento de las juntas y la mano gira (como
quien toca, de muñeca y codo), hasta GIRO_MAX; en el contacto la postura es la misma."""
GIRO_MAX = np.radians(35)
# la alzada, ademas, tantos m a lo ancho del parche (t, hacia la derecha del robot), por (mano, tambor): en el martillo
# las dos manos comparten el pequeño y en el aire se acercan; asi cada una sube hacia su lado (martillo_corregir.py)
ALZADA_LATERAL = {}
# hacia donde apuntan los dedos en el parche, por (mano, tambor): +1 / -1 = a lo largo de +t / -t (de lado: la mano entra
# por un costado del parche, con los cuatro dedos en fila hacia el robot y la palma fuera); sin entrada, libre. En el
# martillo las dos manos comparten el pequeño y, de frente, no caben (cada una ocupa ~7 cm de ancho en un parche de 17,6)
DEDOS_HACIA = {}
# solo en la tarea borde de cada mano en su tambor (plan_bongo.py --dedos-borde): (a, b) = a * er + b * et. Con el cuerpo
# del robot (2026-12-10) los dedos salian girados ~35 grados y las puntas escalonadas: el indice casi en el aro y el
# meñique 35 mm mas adentro; hacia el centro del parche (180 grados) las cuatro quedan a lo largo del aro
DEDOS_HACIA_BORDE = {}
PESO_DEDOS = 0.5
MANOS = {"der": ("right", "grande"), "izq": ("left", "pequeno")}
PUNTOS = ("centro", "borde")


# ======================================================================================================================
# geometria de la mano
# ======================================================================================================================

def geometria_mano(m, d, lado):
    """En el marco del cuerpo de la mano (m): centros y radios de las 4 puntas, direccion de cada punta y los
    vertices de la envolvente convexa lejos de las puntas (para la holgura)."""
    b = m.body(f"{lado}_rubber_hand").id
    g = next(i for i in range(m.ngeom) if m.geom_bodyid[i] == b and m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH)
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    mujoco.mj_kinematics(m, d)
    R, Rg = d.xmat[b].reshape(3, 3), d.geom_xmat[g].reshape(3, 3)
    P = (d.geom_xpos[g] + v @ Rg.T - d.xpos[b]) @ R * 1000          # mm
    centros, radios, ejes = [], [], []
    for z0, z1 in DEDOS.values():
        B = P[(P[:, 2] > z0) & (P[:, 2] < z1) & (P[:, 0] > 80)]
        base = np.array([78.0, 0.0, B[:, 2].mean()])
        punta = B[np.linalg.norm(B - base, axis=1).argmax()]
        cap = B[np.linalg.norm(B - punta, axis=1) < 14]
        A = np.c_[2 * cap, np.ones(len(cap))]
        s = np.linalg.lstsq(A, (cap ** 2).sum(1), rcond=None)[0]
        c = s[:3]
        centros.append(c)
        radios.append(np.sqrt(s[3] + c @ c))
        ejes.append((punta - c) / np.linalg.norm(punta - c))
    centros = np.array(centros)
    # el minimo de una funcion lineal sobre un conjunto esta en un vertice de su envolvente: una por grupo
    lejos = np.min(np.linalg.norm(P[:, None, :] - centros[None], axis=2), axis=1) > 12.0
    dedos = (P[:, 0] >= 80) & (P[:, 2] > -50) & (P[:, 2] < 42)
    def envolvente(S):
        return S[ConvexHull(S).vertices] / 1000
    return dict(cuerpo=b, centros=centros / 1000, radios=np.array(radios) / 1000, ejes=np.array(ejes),
                eje_medio=np.mean(ejes, 0) / np.linalg.norm(np.mean(ejes, 0)),
                holgura=envolvente(P[dedos & lejos]), holgura_palma=envolvente(P[~dedos]))


# ======================================================================================================================
# estado de cada proceso
# ======================================================================================================================

E = {}


def iniciar():
    m = escena.cargar()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    E["m"], E["d"] = m, d
    E["q0"] = d.qpos.copy()                                     # Regular
    E["manos"] = {}
    for clave, (lado, tambor) in MANOS.items():
        nombres = [f"{lado}_{j}_joint" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                                                  "wrist_roll", "wrist_pitch", "wrist_yaw")]
        ids = [m.joint(n).id for n in nombres]
        h = geometria_mano(m, d, lado)
        h.update(qadr=np.array([m.jnt_qposadr[i] for i in ids]), lo=m.jnt_range[ids, 0], hi=m.jnt_range[ids, 1],
                 tambor=tambor, parche=m.geom(f"parche_{tambor}").id, r_parche=m.geom(f"parche_{tambor}").size[0],
                 sitio=m.site(f"centro_parche_{tambor}").id,
                 act=np.array([m.actuator(n[:-len("_joint")]).id for n in nombres]),
                 geoms=[i for i in range(m.ngeom) if m.geom_contype[i] == (8 if lado == "right" else 2)])
        h["mano_geoms"] = [i for i in h["geoms"] if m.geom_bodyid[i] == h["cuerpo"]]
        E["manos"][clave] = h
    E["brazos"] = set(E["manos"]["der"]["geoms"]) | set(E["manos"]["izq"]["geoms"])
    E["cruzadas"] = {}


def mano(clave, tambor=None):
    """La mano clave ("der" / "izq") con el parche tambor ("grande" / "pequeno"; por defecto el suyo, MANOS): para el
    martillo, donde las dos manos tocan los dos tambores."""
    propio = MANOS[clave][1]
    if tambor is None or tambor == propio:
        return E["manos"][clave]
    if (clave, tambor) not in E["cruzadas"]:
        m = E["m"]
        h = dict(E["manos"][clave])
        h.update(tambor=tambor, parche=m.geom(f"parche_{tambor}").id, r_parche=m.geom(f"parche_{tambor}").size[0],
                 sitio=m.site(f"centro_parche_{tambor}").id)
        E["cruzadas"][(clave, tambor)] = h
    return E["cruzadas"][(clave, tambor)]


def iniciar_cuerpo(ruta):
    """iniciar() y, con cuerpo.json, el cuerpo en su postura de trabajo (la pelvis desde el reposo)."""
    iniciar()
    if ruta:
        import cuerpo
        cj = json.load(open(ruta))
        poner_cuerpo(np.array(cj["trabajo"]), cuerpo.Cuerpo(cj["reposo"]).pelvis(cj["trabajo"]))


def poner(h, q):
    E["d"].qpos[h["qadr"]] = q


def poner_cuerpo(q29, pelvis):
    """Con la politica de piernas (el cuerpo se mueve con los brazos): la pelvis en pelvis = (pos, quat), de
    modelo/cuerpo.py, y la cintura y los brazos en q29 (rad, orden de rt/lowstate; la cintura, lo medido, y el brazo
    que no se resuelve se queda en su postura de q29). Vale para todo lo que sigue en este proceso. Sin esto, Regular."""
    import cuerpo
    m = E["m"]
    cuerpo.poner_pelvis(m, *pelvis)
    for k, n in enumerate(escena_juntas_17()):
        E["q0"][m.joint(n).qposadr[0]] = q29[12 + k]
    E["d"].qpos[:] = E["q0"]
    mujoco.mj_kinematics(m, E["d"])


def escena_juntas_17():
    """Las 17 juntas de la cintura y los brazos, en el orden de rt/lowstate (motores 12 a 28)."""
    brazo = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
    return (["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
            + [f"{lado}_{j}_joint" for lado in ("left", "right") for j in brazo])


def pose_mano(h, q):
    poner(h, q)
    mujoco.mj_kinematics(E["m"], E["d"])
    return E["d"].xpos[h["cuerpo"]].copy(), E["d"].xmat[h["cuerpo"]].reshape(3, 3).copy()


# ======================================================================================================================
# IK
# ======================================================================================================================

def base_plano(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(n, a)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


def residuos_contacto(q, h, T, C, n, R):
    p, Rh = pose_mano(h, q)
    cs = p + h["centros"] @ Rh.T
    cont = cs - np.outer(h["radios"], n)
    e1, e2 = base_plano(n)
    alto = (cs - T) @ n - h["radios"]
    cen = cont.mean(0) - T
    u = Rh.T @ (-n)
    cono = np.maximum(0.0, np.cos(np.radians(CONO)) - h["ejes"] @ u)
    hv = (p + h["holgura"] @ Rh.T - T) @ n
    hp = (p + h["holgura_palma"] @ Rh.T - T) @ n
    holg = np.r_[np.maximum(0.0, HOLGURA - hv), np.maximum(0.0, HOLGURA_PALMA - hp)]
    rr = np.linalg.norm((cont - C) - np.outer((cont - C) @ n, n), axis=1)
    disco = np.maximum(0.0, rr - (R - MARGEN_DISCO))
    marg = np.radians(5)
    lim = np.r_[np.maximum(0.0, h["lo"] + marg - q), np.maximum(0.0, q - (h["hi"] - marg))]
    return np.r_[alto, cen @ e1, cen @ e2, 0.05 * cono, holg, disco, 0.02 * lim, 0.002 * (q - h["q_nom"])]


def residuos_contacto_dedos(q, h, T, C, n, R, dedos):
    """residuos_contacto y, ademas, los dedos (de la muñeca al centro de las puntas, en el plano del parche) hacia
    dedos (unitario, en el plano)."""
    p, Rh = pose_mano(h, q)
    f = Rh @ h["centros"].mean(0)
    f = f - (f @ n) * n
    f /= max(np.linalg.norm(f), 1e-9)
    return np.r_[residuos_contacto(q, h, T, C, n, R), PESO_DEDOS * (f - dedos)]


def residuos_pose(q, h, p_obj, R_obj, punto):
    p, Rh = pose_mano(h, q)
    e = (p + Rh @ punto) - (p_obj + R_obj @ punto)
    w, qq = np.zeros(3), np.zeros(4)
    mujoco.mju_mat2Quat(qq, (R_obj.T @ Rh).ravel())
    mujoco.mju_quat2Vel(w, qq, 1.0)
    return np.r_[e, 0.05 * w, 0.002 * (q - h["q_nom"])]


def residuos_puntas(q, h, p_obj, punto, q_ref):
    """El centro de las puntas (punto, en el marco de la mano) en p_obj, con las juntas lo mas cerca posible de q_ref."""
    p, Rh = pose_mano(h, q)
    return np.r_[(p + Rh @ punto) - p_obj, 0.005 * (q - q_ref)]


def resolver(f, q0, h, *args):
    r = least_squares(f, np.clip(q0, h["lo"] + 1e-6, h["hi"] - 1e-6), args=(h, *args), bounds=(h["lo"], h["hi"]),
                      method="trf", xtol=1e-7, ftol=1e-9, max_nfev=250)
    return r.x, r.cost


def orientacion_semilla(h, n, e, signo):
    """Rotacion de la mano con las yemas hacia el parche (-n) y el eje z de la mano (a lo ancho de los dedos) hacia
    signo * e."""
    a = h["eje_medio"]
    z = np.array([0, 0, 1.0])
    c = z - (z @ a) * a
    c /= np.linalg.norm(c)
    A = np.c_[a, np.cross(c, a), c]
    cw = signo * (e - (e @ n) * n)
    cw /= np.linalg.norm(cw)
    W = np.c_[-n, np.cross(cw, -n), cw]
    return W @ A.T


def semillas_brazo(h, lado):
    s = 1.0 if lado == "left" else -1.0
    q = lambda *v: np.array(v, float)
    return [E["q0"][h["qadr"]].copy(),
            q(-0.9, 0.25 * s, 0.0, 0.6, 0.0, 0.0, 0.0),
            q(-1.3, 0.35 * s, 0.3 * s, 1.0, 0.0, 0.3, 0.0)]


def comprobar_choques(excepto=()):
    """Contactos con penetracion > TOL_PEN en los que entra algun brazo (salvo los pares de `excepto`)."""
    m, d = E["m"], E["d"]
    mujoco.mj_fwdPosition(m, d)
    malos = []
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist > -TOL_PEN or not ({c.geom1, c.geom2} & E["brazos"]):
            continue
        if frozenset((c.geom1, c.geom2)) in excepto:
            continue
        nombre = lambda g: m.geom(g).name or m.body(m.geom_bodyid[g]).name
        malos.append(f"{nombre(c.geom1)}-{nombre(c.geom2)} {-c.dist * 1000:.0f}mm")
    return malos


def camino(h, qa, qb, final=True):
    """Choques (sin excepciones) en las posturas de qa a qb interpoladas en las juntas; qb solo si final."""
    for s in np.linspace(0, 1, PASOS_CAMINO + 2)[:None if final else -1]:
        E["d"].qpos[:] = E["q0"]
        poner(h, qa + s * (qb - qa))
        choques = comprobar_choques()
        if choques:
            return choques
    return []


def tarea(clave, punto, previas, tambor=None, rt=None, solo_previas=False):
    """Resuelve una tarea en la colocacion actual del stand. -> dict con ok, motivo, posturas y metricas.
    Con tambor, la mano en ese parche (mano()); con rt = (r, t) en m, el centro de las puntas ahi: r desde el centro
    hacia el robot y t a lo ancho (n x r: hacia la derecha del robot), en vez de "centro" o "borde". Con solo_previas,
    solo desde las previas (para quedarse cerca de una postura conocida, sin saltar a otra configuracion del brazo)."""
    m, d = E["m"], E["d"]
    h = mano(clave, tambor)
    lado = MANOS[clave][0]
    d.qpos[:] = E["q0"]
    mujoco.mj_kinematics(m, d)
    C = d.site_xpos[h["sitio"]].copy()
    n = d.site_xmat[h["sitio"]].reshape(3, 3)[:, 2].copy()
    R = h["r_parche"]
    er = np.array([-1.0, 0, 0]) - (np.array([-1.0, 0, 0]) @ n) * n       # del centro hacia el robot, en el parche
    er /= np.linalg.norm(er)
    et = np.cross(n, er)
    if rt is not None:
        T = C + rt[0] * er + rt[1] * et
    else:
        T = C if punto == "centro" else C + (R - BORDE_MANO.get(clave, BORDE)) * er
    h["q_nom"] = E["q0"][h["qadr"]]
    # semillas: 4 orientaciones x 3 posturas del brazo (IK de pose), y las soluciones previas
    cm = h["centros"].mean(0)
    p_obj_c = T + h["radios"].mean() * n
    candidatos = [q for q in previas if q is not None]
    hacia = DEDOS_HACIA.get((clave, h["tambor"]))     # +-1 (a lo largo de +-t) o (a, b): a * er + b * et
    if hacia is None and punto == "borde" and rt is None and tambor is None:
        hacia = DEDOS_HACIA_BORDE.get(clave)
    if hacia is None:
        dedos = None
    else:
        dedos = hacia * et if np.isscalar(hacia) else hacia[0] * er + hacia[1] * et
        dedos = dedos / np.linalg.norm(dedos)
    semillas = ((er, 1), (er, -1), (et, 1), (et, -1)) if dedos is None else ((er, 1), (er, -1))
    for e, s in () if solo_previas and candidatos else semillas:
        R_obj = orientacion_semilla(h, n, e, s)
        p_obj = p_obj_c - R_obj @ cm
        mejor = min((resolver(residuos_pose, q0, h, p_obj, R_obj, cm) for q0 in semillas_brazo(h, lado)),
                    key=lambda r: r[1])
        candidatos.append(mejor[0])
    if dedos is None:
        soluciones = sorted((resolver(residuos_contacto, q0, h, T, C, n, R) for q0 in candidatos), key=lambda r: r[1])
    else:
        soluciones = sorted((resolver(residuos_contacto_dedos, q0, h, T, C, n, R, dedos) for q0 in candidatos),
                            key=lambda r: r[1])
    motivo = "sin solucion"
    for q, _ in soluciones[:4]:
        r = residuos_contacto(q, h, T, C, n, R)
        alto, cen = np.abs(r[:4]), np.hypot(r[4], r[5])
        p, Rh = pose_mano(h, q)
        u = Rh.T @ (-n)
        ang = np.degrees(np.arccos(np.clip(h["ejes"] @ u, -1, 1))).max()
        hv = ((p + h["holgura"] @ Rh.T - T) @ n).min()
        hp = ((p + h["holgura_palma"] @ Rh.T - T) @ n).min()
        cont = p + h["centros"] @ Rh.T - np.outer(h["radios"], n)
        rr = np.linalg.norm((cont - C) - np.outer((cont - C) @ n, n), axis=1).max()
        fallos = []
        if alto.max() > TOL_PUNTA:
            fallos.append(f"puntas {alto.max() * 1000:.1f}mm")
        if cen > TOL_CENTRO:
            fallos.append(f"centro {cen * 1000:.1f}mm")
        if ang > CONO + 2:
            fallos.append(f"yemas {ang:.0f}gr")
        if hv < HOLGURA - 0.002:
            fallos.append(f"dedos bajos {hv * 1000:.1f}mm")
        if hp < HOLGURA_PALMA - 0.002:
            fallos.append(f"palma baja {hp * 1000:.1f}mm")
        if rr > R - MARGEN_DISCO + 0.002:
            fallos.append("fuera del parche")
        if dedos is not None:
            f = Rh @ h["centros"].mean(0)
            f = f - (f @ n) * n
            ang_d = np.degrees(np.arccos(np.clip(f @ dedos / max(np.linalg.norm(f), 1e-9), -1, 1)))
            if ang_d > 25:
                fallos.append(f"dedos a {ang_d:.0f}gr de lo pedido")
        if fallos:
            motivo = ", ".join(fallos)
            continue
        d.qpos[:] = E["q0"]
        poner(h, q)
        choques = comprobar_choques({frozenset((g, h["parche"])) for g in h["mano_geoms"]})
        if choques:
            motivo = "choca: " + ", ".join(choques[:2])
            continue
        # alzada: las puntas ALZADA mas arriba a lo largo de n (la mano sin girar, o con "giro" lo que haga falta)
        arriba = ALZADA * n + ALZADA_LATERAL.get((clave, h["tambor"]), 0.0) * et
        if GOLPE == "giro":
            qa, _ = resolver(residuos_puntas, q, h, p + Rh @ cm + arriba, cm, q.copy())
        else:
            qa, _ = resolver(residuos_pose, q, h, p + arriba, Rh, cm)
        pa, Ra = pose_mano(h, qa)
        e_pos = np.linalg.norm((pa + Ra @ cm) - (p + arriba + Rh @ cm))
        e_rot = np.arccos(np.clip((np.trace(Rh.T @ Ra) - 1) / 2, -1, 1))
        if e_pos > TOL_CENTRO or e_rot > (GIRO_MAX if GOLPE == "giro" else TOL_GIRO):
            motivo = f"alzada {e_pos * 1000:.0f}mm {np.degrees(e_rot):.0f}gr"
            continue
        choques = camino(h, qa, q, final=False)
        if choques:
            motivo = "alzada o bajada choca: " + ", ".join(choques[:2])
            continue
        # metricas: margen a los limites y par de gravedad
        d.qpos[:] = E["q0"]
        poner(h, q)
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        vadr = [m.jnt_dofadr[m.jnt_qposadr.tolist().index(a)] for a in h["qadr"]]
        par = np.abs(d.qfrc_bias[vadr]) / m.actuator_ctrlrange[h["act"], 1]
        margen = np.degrees(np.minimum(q - h["lo"], h["hi"] - q)).min()
        return dict(ok=True, q=q.tolist(), q_alzada=qa.tolist(), margen=float(margen), par=float(par.max()),
                    puntas_mm=float(alto.max() * 1000), angulo_yemas=float(ang), dedos_mm=float(hv * 1000),
                    palma_mm=float(hp * 1000), T=T.tolist(), n=n.tolist())
    return dict(ok=False, motivo=motivo, q=None)


def evaluar(dist, inclinacion, lateral=0.0, previas=None, altura=0.0, giro=0.0):
    """Las 4 tareas y las 4 combinaciones de las dos manos en una colocacion. previas: {(mano, punto): [q, ...]}
    con soluciones de colocaciones vecinas, como semillas (se le añaden las nuevas)."""
    m = E["m"]
    previas = {(c, p): [] for c in MANOS for p in PUNTOS} if previas is None else previas
    escena.colocar(m, distancia=float(dist), lateral=float(lateral), altura=float(altura), inclinacion=float(inclinacion),
                   giro=float(giro))
    res = {}
    for c in MANOS:
        for p in PUNTOS:
            r = tarea(c, p, previas[(c, p)][-1:] + [res.get((c, q), {}).get("q") for q in PUNTOS if q != p])
            res[(c, p)] = r
            if r["ok"]:
                previas[(c, p)].append(np.array(r["q"]))
    ok = all(r["ok"] for r in res.values())
    pares = []
    for c in MANOS:                                        # alternar centro <-> borde, entre las dos alzadas
        if res[(c, "centro")]["ok"] and res[(c, "borde")]["ok"]:
            ch = camino(E["manos"][c], np.array(res[(c, "centro")]["q_alzada"]), np.array(res[(c, "borde")]["q_alzada"]))
            if ch:
                pares.append(f"{c} centro -> borde: {ch[0]}")
    ok = ok and not pares
    if ok:                                             # las dos manos a la vez, en las 4 combinaciones
        hd, hi = E["manos"]["der"], E["manos"]["izq"]
        for pd in PUNTOS:
            for pi in PUNTOS:
                E["d"].qpos[:] = E["q0"]
                poner(hd, np.array(res[("der", pd)]["q"]))
                poner(hi, np.array(res[("izq", pi)]["q"]))
                exc = {frozenset((g, hd["parche"])) for g in hd["mano_geoms"]} | \
                      {frozenset((g, hi["parche"])) for g in hi["mano_geoms"]}
                ch = comprobar_choques(exc)
                if ch:
                    pares.append(f"der {pd} + izq {pi}: {ch[0]}")
        ok = not pares
    d = E["d"]
    d.qpos[:] = E["q0"]
    mujoco.mj_kinematics(m, d)
    centros = {t: d.site_xpos[m.site(f"centro_parche_{t}").id].tolist() for t in escena.TAMBORES}
    return dict(distancia=float(dist), inclinacion=float(inclinacion), lateral=float(lateral), ok=ok, pares=pares,
                centros=centros, tareas={f"{c}_{p}": r for (c, p), r in res.items()})


def fila(inclinacion):
    """Todas las distancias para una inclinacion, de cerca a lejos, sembrando con las soluciones anteriores."""
    previas = {(c, p): [] for c in MANOS for p in PUNTOS}
    return [evaluar(dist, inclinacion, 0.0, previas) for dist in DISTANCIAS]


def lateral(args):
    dist, inc, lat, semillas = args
    previas = {k: [np.array(q)] for k, q in semillas.items()}
    return evaluar(dist, inc, lat, previas)


# ======================================================================================================================

def resumen(filas):
    """Region factible; tolerancia de cada punto factible: distancia, en pasos de la rejilla (1 paso = 2 cm en
    distancia o 5 grados en inclinacion), al punto no factible mas cercano; region robusta (tolerancia >= 2 pasos
    en cada eje: +-4 cm y +-10 grados); y la recomendada: la de mas tolerancia y, a igualdad, mas margen en las
    juntas."""
    D, I = list(DISTANCIAS), list(INCLINACIONES)
    ok = np.zeros((len(I), len(D)), bool)
    margen = np.full(ok.shape, np.nan)
    por = {}
    for f in filas:
        i, j = I.index(f["inclinacion"]), D.index(f["distancia"])
        ok[i, j] = f["ok"]
        por[(i, j)] = f
        if f["ok"]:
            margen[i, j] = min(t["margen"] for t in f["tareas"].values())
    mal = np.argwhere(~ok)
    tol = np.zeros(ok.shape)
    for i, j in np.argwhere(ok):
        tol[i, j] = np.sqrt(((mal - [i, j]) ** 2).sum(1)).min() if len(mal) else np.inf
    robusto = np.zeros_like(ok)
    for i, j in np.argwhere(ok):
        robusto[i, j] = ok[max(0, i - 2):i + 3, max(0, j - 2):j + 3].all() and 2 <= i < len(I) - 2 \
            and 2 <= j < len(D) - 2
    cand = np.argwhere(ok)
    rec = max(cand, key=lambda ij: (round(tol[tuple(ij)], 6), margen[tuple(ij)])) if len(cand) else None
    return ok, robusto, margen, rec, por, tol


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--procesos", type=int, default=max(1, os.cpu_count() - 2))
    ap.add_argument("--rapido", action="store_true", help="rejilla gruesa (pasos de 0.04 m y 10 grados), para probar")
    ap.add_argument("--solo-resumen", action="store_true",
                    help="no repetir la rejilla: resumen y comprobacion lateral desde resultados/colocacion.json")
    ap.add_argument("--cuerpo", help="cuerpo.json: con la politica de piernas (el cuerpo en su postura de trabajo)")
    a = ap.parse_args()
    global DISTANCIAS, INCLINACIONES
    if a.rapido:
        DISTANCIAS, INCLINACIONES = DISTANCIAS[::2], INCLINACIONES[::2]
    os.makedirs(RESULTADOS, exist_ok=True)
    ruta = os.path.join(RESULTADOS, "colocacion_politica.json" if a.cuerpo else "colocacion.json")
    t0 = time.time()
    if a.solo_resumen:
        datos = json.load(open(ruta))
        DISTANCIAS, INCLINACIONES = np.array(datos["distancias"]), np.array(datos["inclinaciones"])
        filas = datos["filas"]
    else:
        print(f"colocacion: {len(DISTANCIAS)} distancias x {len(INCLINACIONES)} inclinaciones, {a.procesos} procesos",
              flush=True)
        with Pool(a.procesos, initializer=iniciar_cuerpo, initargs=(a.cuerpo,)) as pool:
            filas = [f for fl in pool.imap(fila, INCLINACIONES) for f in fl]
    ok, robusto, margen, rec, por, tol = resumen(filas)
    print(f"  {time.time() - t0:.0f} s; factibles {ok.sum()} de {ok.size}, robustas (+-4 cm y +-10 grados) {robusto.sum()}")
    recomendada = None
    if rec is not None:
        f = por[tuple(rec)]
        i, j = rec
        fila_i, col_j = np.flatnonzero(~ok[i]), np.flatnonzero(~ok[:, j])
        d_lo = DISTANCIAS[max([k for k in fila_i if k < j], default=-1) + 1]
        d_hi = DISTANCIAS[min([k for k in fila_i if k > j], default=len(DISTANCIAS)) - 1]
        i_lo = INCLINACIONES[max([k for k in col_j if k < i], default=-1) + 1]
        i_hi = INCLINACIONES[min([k for k in col_j if k > i], default=len(INCLINACIONES)) - 1]
        # tolerancia lateral (el bongo desplazado a un lado), con las posturas de la recomendada como semillas
        semillas = {tuple(k.split("_")): v["q"] for k, v in f["tareas"].items()}
        laterales = np.round(np.arange(-0.06, 0.0601, 0.01), 3)
        with Pool(min(a.procesos, len(laterales)), initializer=iniciar_cuerpo, initargs=(a.cuerpo,)) as pool:
            lat = pool.map(lateral, [(f["distancia"], f["inclinacion"], l, semillas) for l in laterales])
        lat_ok = [l for l, r in zip(laterales, lat) if r["ok"]]
        t = f["tareas"]
        recomendada = dict(distancia=f["distancia"], inclinacion=f["inclinacion"], tolerancia_pasos=float(tol[i, j]),
                           distancia_rango=[float(d_lo), float(d_hi)], inclinacion_rango=[float(i_lo), float(i_hi)],
                           lateral_ok=[float(x) for x in lat_ok], margen=float(margen[i, j]),
                           par=max(x["par"] for x in t.values()), centros=f["centros"],
                           mov_centro_borde={c: float(np.degrees(np.abs(np.array(t[f"{c}_centro"]["q"])
                                                                      - np.array(t[f"{c}_borde"]["q"])).max()))
                                             for c in MANOS})
    json.dump(dict(parametros=dict(BORDE=BORDE, CONO=CONO, HOLGURA=HOLGURA, HOLGURA_PALMA=HOLGURA_PALMA,
                                   ALZADA=ALZADA, TOL_PUNTA=TOL_PUNTA,
                                   TOL_CENTRO=TOL_CENTRO, TOL_PEN=TOL_PEN, altura=0.0, lateral=0.0),
                   cuerpo=json.load(open(a.cuerpo)) if a.cuerpo else None,
                   distancias=DISTANCIAS.tolist(), inclinaciones=INCLINACIONES.tolist(), recomendada=recomendada,
                   filas=filas), open(ruta, "w"))
    for i, inc in enumerate(INCLINACIONES):
        js = np.flatnonzero(ok[i])
        txt = "ninguna" if not len(js) else ", ".join(
            f"{DISTANCIAS[g[0]]:.2f}-{DISTANCIAS[g[-1]]:.2f}" for g in np.split(js, np.flatnonzero(np.diff(js) > 1) + 1))
        print(f"  inclinacion {inc:+5.0f}: distancias {txt}")
    if recomendada:
        r = recomendada
        print(f"  recomendada: distancia {r['distancia']:.2f} m, inclinacion {r['inclinacion']:+.0f} grados; "
              f"tolerancia {r['tolerancia_pasos']:.1f} pasos; con esa inclinacion, distancias "
              f"{r['distancia_rango'][0]:.2f}-{r['distancia_rango'][1]:.2f} m; con esa distancia, inclinaciones "
              f"{r['inclinacion_rango'][0]:+.0f} a {r['inclinacion_rango'][1]:+.0f} grados; lateral "
              + (f"{min(r['lateral_ok']):+.2f} a {max(r['lateral_ok']):+.2f} m" if r["lateral_ok"] else "NINGUNO"))
        print(f"  margen a los limites de las juntas {r['margen']:.0f} grados, par de gravedad <= {r['par'] * 100:.0f} % "
              f"del maximo, movimiento centro -> borde {r['mov_centro_borde']['der']:.0f} / "
              f"{r['mov_centro_borde']['izq']:.0f} grados (der / izq)")
        for t_, c in r["centros"].items():
            print(f"  parche {t_}: centro en ({c[0]:.3f}, {c[1]:+.3f}, {c[2]:.3f}) m")


if __name__ == "__main__":
    main()
