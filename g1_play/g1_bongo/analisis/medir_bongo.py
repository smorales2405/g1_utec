#!/usr/bin/env python3
"""Donde esta el bongo real respecto al robot, medido con la D435i de la cabeza (una captura de robot/capturar_camara.py).

    python3 analisis/medir_bongo.py analisis/capturas/captura_bongo_1.npz [--evaluar]

Pasos, sin marcas (ArUco) ni calibracion previa:
 1. Nube de puntos de la profundidad (mediana de los cuadros), en el marco de la camara.
 2. Al marco del robot con la cadena del URDF: la pelvis (a la altura del modelo, inclinada como dice su IMU), la
    cintura (q medida) y el montaje de la camara en el torso (d435_joint). Se asume que d435_link es el origen de la
    profundidad (la camara izquierda): asi lo indica su 17.5 mm lateral, que es lo que hay del centro de la D435 a ella.
 3. Correccion del montaje con el suelo: se gira la camara (sobre si misma) hasta que el suelo sale horizontal y se
    sube o baja hasta que sale a z = 0. El giro alrededor de la vertical no se puede corregir asi. Comprobacion
    independiente: la gravedad que mide el acelerometro de la camara.
 4. Los parches: el plano dominante en la zona del bongo, separado en dos discos; de cada uno, su plano (normal e
    inclinacion). El centro es el del logo negro de Meinl, que esta en el centro de cada parche: su elipse en la foto
    de color, llevada al plano del parche. El circulo del borde en la profundidad queda como comprobacion (en el
    borde la profundidad es peor: el parche se curva y hay sombras).
 5. La colocacion del stand (distancia, lateral, giro, altura e inclinacion) que pone los parches del modelo donde se
    midieron, y lo que no encaja (residuos).
 6. Con --evaluar, las 4 tareas del analisis de colocacion.py (puntas de los dedos en el centro y en el borde de los
    dos parches) en la colocacion medida.

Con --politica (el robot de pie con la politica de piernas, no en Regular): la pelvis donde la ponen las piernas con
los pies planos en el suelo (modelo/cuerpo.py), en vez de a la altura del modelo con la inclinacion de la IMU; se
guarda en el json ("cuerpo": "politica"), y medir_manos.py hace lo mismo con la pelvis desde esta postura.
Escribe analisis/resultados/bongo_medido.json (colocacion y parches en el marco del robot) y medicion_bongo.png (la
foto con los bordes medidos y el modelo superpuesto).
"""
import argparse, json, os, sys, xml.etree.ElementTree as ET
import numpy as np
import mujoco
from scipy.optimize import least_squares

AQUI = os.path.dirname(os.path.abspath(__file__))
BONGO = os.path.dirname(AQUI)
sys.path[:0] = [os.path.join(BONGO, "modelo"), BONGO, AQUI]
import escena                             # noqa: E402
import g1                                 # noqa: E402

URDF_G1 = os.path.join(os.path.dirname(os.path.dirname(BONGO)), "ros2_g1_ws", "src",
                       "g1_edu_inspire_rh56e2_description", "urdf", "g1_29dof_with_fake_hands.urdf")
RESULTADOS = os.path.join(AQUI, "resultados")
R_CUERPO_OPTICO = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # columnas: x, y, z opticos
ZONA_BONGO = dict(x=(0.15, 1.0), y=(-0.45, 0.45), z=(0.75, 1.20))                  # m, marco del robot (suelo z=0)
UMBRAL_PLANO = 0.006
RECOMENDADA = dict(distancia=0.56, inclinacion=35.0)


def rpy_a_matriz(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def montaje_camara():
    """d435_joint del URDF del G1: torso_link -> d435_link (4x4)."""
    j = next(e for e in ET.parse(URDF_G1).getroot().findall("joint") if e.get("name") == "d435_joint")
    o = j.find("origin")
    t = np.eye(4)
    t[:3, :3] = rpy_a_matriz(*(float(v) for v in o.get("rpy").split()))
    t[:3, 3] = [float(v) for v in o.get("xyz").split()]
    return t


def camara_en_mundo(m, d, cap, pelvis=None):
    """Pose (4x4) del marco optico de la profundidad en el mundo de la escena, con el robot como en la captura.
    pelvis: (pos, quat) de la pelvis (con la politica, de modelo/cuerpo.py); si no, inclinada como dice la IMU."""
    if pelvis is None:
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, rpy_a_matriz(cap["imu_rpy"][0], cap["imu_rpy"][1], 0.0).ravel())
        m.body("pelvis").quat[:] = q
    else:
        m.body("pelvis").pos[:], m.body("pelvis").quat[:] = pelvis
    for i, nombre in enumerate(g1.MOTORES):
        if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, nombre) >= 0:
            d.qpos[m.jnt_qposadr[m.joint(nombre).id]] = cap["q"][i]
    mujoco.mj_kinematics(m, d)
    torso = np.eye(4)
    torso[:3, :3] = d.body("torso_link").xmat.reshape(3, 3)
    torso[:3, 3] = d.body("torso_link").xpos
    optico = np.eye(4)
    optico[:3, :3] = R_CUERPO_OPTICO
    return torso @ montaje_camara() @ optico


def nube(cap, minimo=0.8):
    """Puntos (N,3) en el marco optico de la profundidad y sus pixeles, solo los estables en la mayoria de cuadros."""
    z, k = cap["profundidad"], cap["k_profundidad"]
    fx, fy, cx, cy = k[2:6]
    v, u = np.mgrid[0:z.shape[0], 0:z.shape[1]]
    ok = (z > 0.15) & (z < 3.0) & (cap["validos"] >= minimo * cap["validos"].max()) & (cap["desviacion"] < 0.01)
    p = np.stack(((u - cx) / fx * z, (v - cy) / fy * z, z), -1)[ok]
    return p, np.stack((u[ok], v[ok]), -1)


def transformar(t, p):
    return p @ t[:3, :3].T + t[:3, 3]


def plano_ransac(p, umbral, iteraciones=800, semilla=0):
    """(normal, d) del plano n.x = d con mas puntos a menos de umbral, refinado por minimos cuadrados."""
    rng = np.random.default_rng(semilla)
    mejor, n_mejor = None, -1
    for _ in range(iteraciones):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        cuenta = np.count_nonzero(np.abs(p @ n - n @ a) < umbral)
        if cuenta > n_mejor:
            mejor, n_mejor = (n, n @ a), cuenta
    n, dd = mejor
    for _ in range(3):
        dentro = p[np.abs(p @ n - dd) < umbral]
        c = dentro.mean(0)
        n = np.linalg.svd(dentro - c, full_matrices=False)[2][2]
        dd = n @ c
    if n[2] < 0:
        n, dd = -n, -dd
    return n, dd, np.abs(p @ n - dd) < umbral


def base_plano(n):
    e1 = np.cross([0.0, 0.0, 1.0], n) if abs(n[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


def circulo_borde(xy, sectores=90, percentil=97):
    """Centro y radio del borde de un disco de puntos 2D: en cada sector angular, el radio del percentil alto (el
    borde), y un circulo ajustado a esos puntos; se repite con el centro nuevo."""
    c = np.median(xy, 0)
    for _ in range(4):
        d = xy - c
        ang, rad = np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1])
        sector = ((ang + np.pi) / (2 * np.pi) * sectores).astype(int) % sectores
        borde = []
        for s in range(sectores):
            sel = sector == s
            if sel.sum() >= 5:
                r = np.percentile(rad[sel], percentil)
                a = (s + 0.5) / sectores * 2 * np.pi - np.pi
                borde.append(c + r * np.array([np.cos(a), np.sin(a)]))
        borde = np.array(borde)
        f = least_squares(lambda x: np.hypot(*(borde - x[:2]).T) - x[2],
                          [*c, np.median(np.hypot(*(borde - c).T))], loss="soft_l1", f_scale=0.003)
        c, r = f.x[:2], f.x[2]
    resid = np.hypot(*(borde - c).T) - r
    return c, r, borde, resid


def medir_parches(pw):
    """Los dos parches en la nube del mundo: {'grande'/'pequeno': dict(centro, normal, radio, ...)}."""
    z = ZONA_BONGO
    sel = ((pw[:, 0] > z["x"][0]) & (pw[:, 0] < z["x"][1]) & (pw[:, 1] > z["y"][0]) & (pw[:, 1] < z["y"][1])
           & (pw[:, 2] > z["z"][0]) & (pw[:, 2] < z["z"][1]))
    zona = pw[sel]
    n, dd, dentro = plano_ransac(zona, UMBRAL_PLANO)
    p = zona[dentro]
    y0 = np.array([-0.12, 0.12])                       # dos grupos por y: el grande a la derecha (y < 0)
    for _ in range(20):
        grupo = np.abs(p[:, 1:2] - y0).argmin(1)
        y0 = np.array([np.median(p[grupo == g, 1]) for g in (0, 1)])
    res = {}
    for g, tambor in ((0, "grande"), (1, "pequeno")):
        q = p[grupo == g]
        q = q[np.linalg.norm(q - np.median(q, 0), axis=1) < 0.16]
        n, dd, dentro = plano_ransac(q, UMBRAL_PLANO * 0.7, iteraciones=300)
        q = q[dentro]
        o = q.mean(0)
        e1, e2 = base_plano(n)
        xy = np.stack(((q - o) @ e1, (q - o) @ e2), -1)
        c2, r, borde, resid = circulo_borde(xy)
        centro = o + c2[0] * e1 + c2[1] * e2
        planitud = q @ n - dd
        res[tambor] = dict(centro=centro, normal=n, radio=r, puntos=len(q), borde=[o + b[0] * e1 + b[1] * e2 for b in borde],
                           ajuste_borde_mm=float(np.sqrt(np.mean(resid ** 2)) * 1000),
                           planitud_mm=float(np.std(planitud) * 1000))
    return res


def suelo(pw):
    sel = (np.abs(pw[:, 2]) < 0.10) & (pw[:, 0] > 0.2) & (pw[:, 0] < 2.0)
    if sel.sum() < 500:
        return None
    n, dd, dentro = plano_ransac(pw[sel], 0.01)
    todos = np.zeros(len(pw), bool)
    todos[np.flatnonzero(sel)[dentro]] = True
    return dict(normal=n, altura_bajo_bongo=float(dd - n[0] * 0.5) / n[2], puntos=int(dentro.sum()), dentro=todos)


def corregir_con_suelo(t_cam, pw, sl):
    """Pose de la camara corregida: girada sobre si misma para que el suelo salga horizontal, y desplazada en z para
    que salga a z = 0. Devuelve (t_cam corregida, giro en grados, desplazamiento en m)."""
    n = sl["normal"]
    eje = np.cross(n, [0.0, 0.0, 1.0])
    ang = np.arcsin(np.linalg.norm(eje))
    r = np.eye(3)
    if ang > 1e-9:
        k = eje / np.linalg.norm(eje)
        kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        r = np.eye(3) + np.sin(ang) * kx + (1 - np.cos(ang)) * kx @ kx
    c = t_cam[:3, 3]
    piso = (pw[sl["dentro"]] - c) @ r.T + c
    dz = -float(np.median(piso[:, 2]))
    t = np.eye(4)
    t[:3, :3] = r @ t_cam[:3, :3]
    t[:3, 3] = c + [0.0, 0.0, dz]
    return t, np.degrees(ang), dz


SUELO_VS_ACEL = 2.0         # grados: si el plano del suelo y el acelerometro difieren mas, manda el acelerometro
SUELO_MIN_PUNTOS = 5000     # con menos puntos en el plano del suelo, tambien
# Desvio del acelerometro de la camara: su vertical, ya corregida la camara con el suelo, en las capturas con el suelo
# bien visto (mas de 15000 puntos; 14 capturas del 3 y 4 de diciembre): cabeceo -0.4 +- 0.35, alabeo -0.9 +- 0.1 grados;
# y lo que el suelo subia la camara: +15 +- 4 mm.
ACEL_DESVIO = (-0.4, -0.9)
DZ_TIPICO = 0.015


def corregir_con_acelerometro(t_cam, p, cap):
    """Como corregir_con_suelo, pero el giro sale del acelerometro de la camara (con su desvio, ACEL_DESVIO) y la altura
    es la tipica (DZ_TIPICO): para cuando el suelo no se ve bien (2026-12-07, de dia y con el bongo mas cerca: el plano
    del suelo salio con menos de 1000 puntos, girado 9-10 grados y distinto en cada captura; el acelerometro, como
    siempre). Devuelve (t_cam corregida, giro en grados, desplazamiento en m)."""
    g = gravedad(cap, t_cam)
    objetivo = np.array([np.tan(np.radians(ACEL_DESVIO[0])), np.tan(np.radians(ACEL_DESVIO[1])), 1.0])
    objetivo /= np.linalg.norm(objetivo)
    eje = np.cross(g, objetivo)
    ang = np.arctan2(np.linalg.norm(eje), g @ objetivo)
    r = np.eye(3)
    if ang > 1e-9:
        k = eje / np.linalg.norm(eje)
        kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        r = np.eye(3) + np.sin(ang) * kx + (1 - np.cos(ang)) * kx @ kx
    t = np.eye(4)
    t[:3, :3] = r @ t_cam[:3, :3]
    t[:3, 3] = t_cam[:3, 3] + [0.0, 0.0, DZ_TIPICO]
    return t, np.degrees(ang), DZ_TIPICO


def corregir_camara(t_cam, p, pw, cap):
    """La correccion de la camara de una captura, como en main: con el suelo si se ve bien y concuerda con el
    acelerometro; si no, con el acelerometro y su desvio de siempre; sin ninguno de los dos, la del URDF.
    Devuelve (t_cam, texto para imprimir)."""
    sl = suelo(pw)
    con_acel = np.ndim(cap["acel_camara"]) == 1 and np.all(np.isfinite(cap["acel_camara"]))
    difieren = None
    if sl is not None and con_acel:
        difieren = float(np.degrees(np.arccos(np.clip(sl["normal"] @ gravedad(cap, t_cam), -1.0, 1.0))))
    if con_acel and (sl is None or difieren > SUELO_VS_ACEL or sl["puntos"] < SUELO_MIN_PUNTOS):
        t, giro, dz = corregir_con_acelerometro(t_cam, p, cap)
        suelo_txt = "no se ve" if sl is None else f"{sl['puntos']} puntos, a {difieren:.1f} grados del acelerometro"
        return t, f"con el acelerometro (el suelo: {suelo_txt}) {giro:.2f} grados y {dz * 1000:+.0f} mm"
    if sl is None:
        return t_cam, "sin corregir (ni suelo ni acelerometro): el montaje del URDF"
    t, giro, dz = corregir_con_suelo(t_cam, pw, sl)
    return t, f"con el suelo {giro:.2f} grados y {dz * 1000:+.1f} mm"


def centro_logo(cap, t_cam, md, radio):
    """Centro del parche con el logo negro de su centro: la elipse de su contorno en la foto de color, y el rayo de
    ese pixel cortado con el plano del parche. Devuelve (centro en el mundo, pixel, diametro del logo en m) o None."""
    import cv2
    img = cv2.cvtColor(cap["color_bgr"], cv2.COLOR_BGR2GRAY)
    k = cap["k_color"]
    c0 = proyectar_color(cap, t_cam, md["centro"])[0]
    e1, e2 = base_plano(md["normal"])
    disco = proyectar_color(cap, t_cam, np.array([md["centro"] + 0.6 * radio * (np.cos(a) * e1 + np.sin(a) * e2)
                                                  for a in np.linspace(0, 2 * np.pi, 48, endpoint=False)]))
    mascara = np.zeros(img.shape, np.uint8)
    cv2.fillPoly(mascara, [np.int32(disco)], 255)
    oscuro = ((img < 0.45 * np.median(img[mascara > 0])) & (mascara > 0)).astype(np.uint8) * 255
    oscuro = cv2.morphologyEx(oscuro, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contornos, _ = cv2.findContours(oscuro, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    contornos = [c for c in contornos if len(c) >= 20 and cv2.contourArea(c) > 300]
    if not contornos:
        return None
    mejor = min(contornos, key=lambda c: np.hypot(*(np.array(cv2.fitEllipse(c)[0]) - c0)))
    (u, v), (ea, eb), _ = cv2.fitEllipse(mejor)
    t_col = t_cam @ np.linalg.inv(cap["profundidad_a_color"])
    rayo = t_col[:3, :3] @ np.array([(u - k[4]) / k[2], (v - k[5]) / k[3], 1.0])
    o = t_col[:3, 3]
    s = md["normal"] @ (md["centro"] - o) / (md["normal"] @ rayo)
    p = o + s * rayo
    return p, (u, v), max(ea, eb) / k[2] * s           # s: profundidad en el marco del color (el rayo tiene z = 1)


def objetivos(md, radio, borde=0.020):
    """Puntos que tocaran las puntas: el centro y, en la parte baja del parche (la mas cercana al robot), a 'borde' del
    borde."""
    n = md["normal"]
    abajo = np.array([-1.0, 0.0, 0.0]) - n * (-n[0])
    abajo /= np.linalg.norm(abajo)
    return md["centro"], md["centro"] + (radio - borde) * abajo


def gravedad(cap, t_cam):
    """Vertical (hacia arriba) segun el acelerometro de la camara, en el mundo."""
    a = cap["profundidad_a_acel"][:3, :3].T @ cap["acel_camara"]
    return t_cam[:3, :3] @ (a / np.linalg.norm(a))


def angulos_vertical(v):
    """Cabeceo y alabeo (grados) que separan el vector v de la vertical: x hacia delante, y a la izquierda."""
    return np.degrees(np.arctan2(v[0], v[2])), np.degrees(np.arctan2(v[1], v[2]))


def parches_modelo(m, d, x):
    escena.colocar(m, distancia=x[0], lateral=x[1], giro=x[2], inclinacion=x[3], altura=x[4])
    mujoco.mj_kinematics(m, d)
    return escena.parches(m, d)


def ajustar_stand(m, d, medidos, peso_normal=0.2):
    """Colocacion [distancia, lateral, giro, inclinacion, altura] que pone los parches del modelo donde se midieron."""
    def residuos(x):
        mod = parches_modelo(m, d, x)
        r = []
        for t in escena.TAMBORES:
            r += list(mod[t][0] - medidos[t]["centro"]) + list(peso_normal * (mod[t][1] - medidos[t]["normal"]))
        return r
    f = least_squares(residuos, [RECOMENDADA["distancia"], 0.0, 0.0, RECOMENDADA["inclinacion"], 0.0],
                      bounds=([0.1, -0.5, -45, -21, -0.1], [1.2, 0.5, 45, 90, 0.4]), x_scale=[0.05, 0.05, 5, 5, 0.05])
    return f.x


def proyectar_color(cap, t_cam, p):
    """Pixeles (u, v) de puntos del mundo en la imagen de color."""
    t = cap["profundidad_a_color"] @ np.linalg.inv(t_cam)
    pc = transformar(t, np.atleast_2d(p))
    k = cap["k_color"]
    return np.stack((k[2] * pc[:, 0] / pc[:, 2] + k[4], k[3] * pc[:, 1] / pc[:, 2] + k[5]), -1)


def render_modelo(m, d, cap, t_cam):
    """Imagen de la escena vista desde la camara de color, del tamaño de la foto (punto principal incluido)."""
    k = cap["k_color"]
    ancho, alto, fy, cx, cy = int(k[0]), int(k[1]), k[3], k[4], k[5]
    wr = 2 * int(np.ceil(max(cx, ancho - cx)))
    hr = 2 * int(np.ceil(max(cy, alto - cy)))
    t = t_cam @ np.linalg.inv(cap["profundidad_a_color"])          # optico del color en el mundo
    r = t[:3, :3] @ np.diag([1.0, -1.0, -1.0])                     # camara de MuJoCo: mira a -z, y hacia arriba
    cam = m.camera("frente").id
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, r.ravel())
    m.cam_pos[cam], m.cam_quat[cam] = t[:3, 3], q
    m.cam_fovy[cam] = np.degrees(2 * np.arctan(hr / 2 / fy))
    mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, hr, wr) as rd:
        rd.update_scene(d, camera=cam)
        img = rd.render()
    u0, v0 = int(round(wr / 2 - cx)), int(round(hr / 2 - cy))
    return img[v0:v0 + alto, u0:u0 + ancho]


def dibujar(cap, t_cam, medidos, radios, render, x, salida):
    import cv2
    foto = cap["color_bgr"].copy()
    mezcla = cv2.addWeighted(foto, 0.5, render[:, :, ::-1], 0.5, 0)
    for img in (foto, mezcla):
        for t, color in (("grande", (0, 220, 0)), ("pequeno", (0, 220, 255))):
            md = medidos[t]
            e1, e2 = base_plano(md["normal"])
            aro = np.array([md["centro"] + radios[t] * (np.cos(a) * e1 + np.sin(a) * e2)
                            for a in np.linspace(0, 2 * np.pi, 120, endpoint=False)])
            cv2.polylines(img, [np.int32(np.round(proyectar_color(cap, t_cam, aro)))], True, color, 1, cv2.LINE_AA)
            for punto in objetivos(md, radios[t]):
                c = proyectar_color(cap, t_cam, punto)[0]
                cv2.drawMarker(img, tuple(np.int32(np.round(c))), color, cv2.MARKER_CROSS, 16, 2)
    cv2.putText(foto, "medido: centro (logo), borde del parche con el radio del modelo y el punto a 20 mm del borde",
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(mezcla, f"modelo: {x[0]:.3f} m, inclinacion {x[3]:+.1f}, lateral {x[1] * 100:+.1f} cm, giro {x[2]:+.1f}",
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(salida, np.vstack((foto, mezcla)))


def main():
    a = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    a.add_argument("captura")
    a.add_argument("--sin-suelo", action="store_true", help="no corregir el montaje de la camara con el suelo")
    a.add_argument("--evaluar", action="store_true", help="las 4 tareas de colocacion.py en la colocacion medida")
    a.add_argument("--politica", action="store_true", help="el robot de pie con la politica: la pelvis por las piernas")
    args = a.parse_args()
    cap = dict(np.load(args.captura))
    m = escena.cargar()
    d = mujoco.MjData(m)
    pelvis = None
    if args.politica:
        import cuerpo
        pelvis = cuerpo.Cuerpo(cap["q"]).pelvis(cap["q"])
        r = cuerpo.rpy(cuerpo._mat(pelvis[1]))
        print(f"con la politica: pelvis por las piernas a {pelvis[0][2]:.3f} m, roll {r[0]:+.2f} pitch {r[1]:+.2f} grados "
              f"(IMU {np.degrees(cap['imu_rpy'][0]):+.2f} / {np.degrees(cap['imu_rpy'][1]):+.2f})")
    t_cam = camara_en_mundo(m, d, cap, pelvis)
    p, _ = nube(cap)
    pw = transformar(t_cam, p)
    print(f"captura {os.path.basename(args.captura)}: {len(p)} puntos; camara (URDF) a "
          f"({t_cam[0, 3]:.3f}, {t_cam[1, 3]:+.3f}, {t_cam[2, 3]:.3f}) m, mirando "
          f"{np.degrees(np.arcsin(-t_cam[2, 2])):.1f} grados hacia abajo; cintura (yaw, roll, pitch) "
          f"{np.degrees(cap['q'][12:15]).round(2)} grados; pelvis (roll, pitch) {np.degrees(cap['imu_rpy'][:2]).round(2)}")

    comprobaciones = {}
    sl = suelo(pw)
    if sl is not None:
        cab, alab = angulos_vertical(sl["normal"])
        comprobaciones["suelo_con_urdf"] = dict(altura_mm=sl["altura_bajo_bongo"] * 1000, cabeceo=cab, alabeo=alab)
        print(f"  suelo con el montaje del URDF: a {sl['altura_bajo_bongo'] * 1000:+.1f} mm de z = 0 bajo el bongo, y "
              f"su normal separada de la vertical {cab:+.2f} grados hacia delante y {alab:+.2f} a la izquierda "
              f"({sl['puntos']} puntos)")
    else:
        print("  suelo con el montaje del URDF: no se ve (menos de 500 puntos cerca de z = 0)")
    # el acelerometro de la camara solo se compara (a veces la camara no lo da: acel_camara nan, 0 muestras)
    con_acel = np.ndim(cap["acel_camara"]) == 1 and np.all(np.isfinite(cap["acel_camara"]))
    if con_acel:
        cab, alab = angulos_vertical(gravedad(cap, t_cam))
        comprobaciones["acelerometro_con_urdf"] = dict(cabeceo=cab, alabeo=alab)
        print(f"  acelerometro de la camara con el montaje del URDF: vertical separada {cab:+.2f} grados hacia delante "
              f"y {alab:+.2f} a la izquierda")
    else:
        print("  acelerometro de la camara: sin datos en esta captura (solo se usaba para comparar)")
    if not args.sin_suelo:
        difieren = None
        if con_acel and sl is not None:               # el suelo y el acelerometro, con el montaje del URDF
            difieren = float(np.degrees(np.arccos(np.clip(sl["normal"] @ gravedad(cap, t_cam), -1.0, 1.0))))
            comprobaciones["suelo_vs_acelerometro"] = difieren
        if con_acel and (sl is None or difieren > SUELO_VS_ACEL or sl["puntos"] < SUELO_MIN_PUNTOS):
            t_cam, giro_cam, dz = corregir_con_acelerometro(t_cam, p, cap)
            pw = transformar(t_cam, p)
            comprobaciones["correccion_acelerometro"] = dict(giro=giro_cam, dz_mm=dz * 1000, suelo_vs_acel=difieren,
                                                             puntos_suelo=0 if sl is None else sl["puntos"])
            suelo_txt = "no se ve" if sl is None else f"difiere {difieren:.1f} grados del acelerometro, {sl['puntos']} puntos"
            print(f"  el suelo no sirve ({suelo_txt}): corregido con el acelerometro y su desvio de siempre: camara "
                  f"girada {giro_cam:.2f} grados y movida {dz * 1000:+.0f} mm en z (lo tipico); ahora mira "
                  f"{np.degrees(np.arcsin(-t_cam[2, 2])):.1f} grados hacia abajo")
        elif sl is None:
            print("  sin suelo ni acelerometro: la camara como en el URDF")
        else:
            t_cam, giro_cam, dz = corregir_con_suelo(t_cam, pw, sl)
            pw = transformar(t_cam, p)
            comprobaciones["correccion_suelo"] = dict(giro=giro_cam, dz_mm=dz * 1000)
            acel = ""
            if con_acel:
                cab, alab = angulos_vertical(gravedad(cap, t_cam))
                comprobaciones["acelerometro_corregido"] = dict(cabeceo=cab, alabeo=alab)
                acel = f". El acelerometro queda a {cab:+.2f} / {alab:+.2f} grados"
            print(f"  corregido con el suelo: camara girada {giro_cam:.2f} grados y movida {dz * 1000:+.1f} mm en z; "
                  f"ahora mira {np.degrees(np.arcsin(-t_cam[2, 2])):.1f} grados hacia abajo{acel}")

    medidos = medir_parches(pw)
    radios = {t: m.geom(f"parche_{t}").size[0] for t in escena.TAMBORES}
    for t, md in medidos.items():
        logo = centro_logo(cap, t_cam, md, radios[t])
        md["centro_profundidad"] = md["centro"]
        if logo is None:
            print(f"  parche {t}: no se encontro el logo; uso el circulo de la profundidad")
        else:
            md["centro"], md["logo_px"], md["logo_m"] = logo
        inc = np.degrees(np.arccos(md["normal"][2]))
        print(f"  parche {t}: centro ({md['centro'][0]:.3f}, {md['centro'][1]:+.3f}, {md['centro'][2]:.3f}) m, "
              f"inclinado {inc:.1f} grados; logo de {md.get('logo_m', np.nan) * 1000:.0f} mm. El circulo de la "
              f"profundidad: radio {md['radio'] * 1000:.0f} mm (modelo {radios[t] * 1000:.0f}), centro a "
              f"{np.linalg.norm(md['centro_profundidad'] - md['centro']) * 1000:.0f} mm; planitud {md['planitud_mm']:.1f} mm")
    sep = np.linalg.norm(medidos["grande"]["centro"] - medidos["pequeno"]["centro"])
    mod0 = parches_modelo(m, d, [0.5, 0, 0, 0, 0])
    sep_mod = np.linalg.norm(mod0["grande"][0] - mod0["pequeno"][0])
    ang = np.degrees(np.arccos(np.clip(medidos["grande"]["normal"] @ medidos["pequeno"]["normal"], -1, 1)))
    print(f"  entre los centros: {sep * 1000:.1f} mm (modelo {sep_mod * 1000:.1f}); entre las normales {ang:.1f} grados")

    x = ajustar_stand(m, d, medidos)
    mod = parches_modelo(m, d, x)
    resid = {t: dict(centro_mm=float(np.linalg.norm(mod[t][0] - medidos[t]["centro"]) * 1000),
                     normal_grados=float(np.degrees(np.arccos(np.clip(mod[t][1] @ medidos[t]["normal"], -1, 1)))))
             for t in escena.TAMBORES}
    print(f"\nstand medido: distancia {x[0]:.3f} m, lateral {x[1] * 100:+.1f} cm, giro {x[2]:+.1f} grados, inclinacion "
          f"{x[3]:+.1f} grados, altura {x[4] * 1000:+.0f} mm")
    print("  lo que no encaja con el modelo: " + "; ".join(
        f"{t} {r['centro_mm']:.1f} mm y {r['normal_grados']:.1f} grados" for t, r in resid.items()))
    print(f"  recomendada: {RECOMENDADA['distancia']:.2f} m y {RECOMENDADA['inclinacion']:.0f} grados -> diferencia "
          f"{(x[0] - RECOMENDADA['distancia']) * 100:+.1f} cm y {x[3] - RECOMENDADA['inclinacion']:+.1f} grados")

    os.makedirs(RESULTADOS, exist_ok=True)
    escena.colocar(m, distancia=x[0], lateral=x[1], giro=x[2], inclinacion=x[3], altura=x[4])
    render = render_modelo(m, d, cap, t_cam)
    imagen = os.path.join(RESULTADOS, "medicion_bongo.png")
    dibujar(cap, t_cam, medidos, radios, render, x, imagen)

    salida = dict(captura=os.path.basename(args.captura),
                  colocacion=dict(distancia=x[0], lateral=x[1], giro=x[2], inclinacion=x[3], altura=x[4]),
                  residuos=resid, comprobaciones=comprobaciones,
                  parches={t: dict(centro=md["centro"].tolist(), normal=md["normal"].tolist(),
                                   borde=objetivos(md, radios[t])[1].tolist(),
                                   centro_profundidad=md["centro_profundidad"].tolist(), radio_profundidad=md["radio"],
                                   planitud_mm=md["planitud_mm"]) for t, md in medidos.items()},
                  camara=t_cam.tolist(), q=cap["q"].tolist(), imu_rpy=cap["imu_rpy"].tolist(),
                  cuerpo="politica" if args.politica else "regular")
    if args.evaluar:
        import colocacion as C
        C.iniciar()
        r = C.evaluar(x[0], x[3], lateral=x[1], altura=max(0.0, x[4]), giro=x[2])
        salida["evaluacion"] = dict(ok=r["ok"], pares=r["pares"], tareas={
            k: {c: v[c] for c in ("ok", "margen", "puntas_mm", "angulo_yemas", "palma_mm") if c in v}
            for k, v in r["tareas"].items()})
        print(f"\ncon el bongo asi, las 4 tareas: {'SI' if r['ok'] else 'NO'}")
        for k, v in r["tareas"].items():
            print(f"  {k}: {'ok' if v['ok'] else 'NO'}  " + ", ".join(
                f"{c} {v[c]:.1f}" for c in ("margen", "angulo_yemas", "palma_mm") if c in v))
        for p_ in r["pares"]:
            print("  choque:", p_)
    with open(os.path.join(RESULTADOS, "bongo_medido.json"), "w") as f:
        json.dump(salida, f, indent=1, default=float)
    print(f"\n{imagen}\n{os.path.join(RESULTADOS, 'bongo_medido.json')}")


if __name__ == "__main__":
    main()
