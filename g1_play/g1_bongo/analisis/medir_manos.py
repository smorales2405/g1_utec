#!/usr/bin/env python3
"""Donde estan las manos reales respecto a donde las pone el modelo: calibracion manos-camara sin marcas.

Con una captura de robot/capturar_camara.py hecha con los brazos quietos (por ejemplo en la espera de
robot/tocar_bongo.py, las manos 6 cm sobre los parches):
  1. la camara en el mundo como en analisis/medir_bongo.py (cadena del URDF con la q de la captura, corregida con el
     suelo);
  2. el modelo con los brazos en la q medida (rt/lowstate de la captura) y el bongo donde se midio
     (bongo_medido.json), visto desde la camara de profundidad: profundidad y segmentacion de MuJoCo. Los pixeles de
     cada mano de goma dan su superficie visible en el modelo;
  3. los puntos reales de la profundidad cerca de esa superficie (y no en el parche ni en el antebrazo), y un ICP
     de traslacion entre los dos: lo que hay que mover la mano del modelo para que caiga sobre la real.
El resultado se da en el marco del parche de cada mano: n (a lo largo de su normal), r (en el parche, hacia el
robot) y t (en el parche, a lo ancho), y en el mundo.

Ademas, las puntas de los 4 dedos de cada mano (las esferas de colocacion.py, con la q medida y el desplazamiento
medido) respecto al parche medido (bongo_medido.json): a que altura estan sobre el plano del parche (0 = tocando) y
donde cae el centro de los 4 contactos en el parche (r, t), para ver si un toque cayo donde se queria: el centro
(0, 0) o el borde (R - 20 mm, 0). El plano del parche se mide tambien en la misma captura, sin la mano, como
comprobacion.

Con --plan plan_bongo.json (el plan con el que se movio el robot en la captura) se mide ademas lo que importa para
corregir el plan: la mano real (q medida, pelvis inclinada como dice su IMU, mas el desplazamiento del ICP) menos la
mano planeada (la espera del plan, con la pelvis y la cintura de Regular). Incluye lo que el modelo con la q medida
no ve como error: con los brazos delante, la pelvis se inclina ~1 grado mas y la cintura cede ~1.5 grados, y las
manos bajan 15-20 mm. Solo para las manos en la espera (las que no estan tocando). Se resta el desplazamiento del
parche en esa captura (el error de la camara). Es la correccion que usa plan_bongo.py --manos.

    python3 analisis/medir_manos.py analisis/capturas/captura_espera_1.npz [--salida manos_medidas.json]
-> analisis/resultados/manos_medidas.json y medicion_manos_<captura>.png (no va al repo: es una foto)
"""
import argparse, json, os, sys
import numpy as np
import mujoco
from scipy.spatial import cKDTree

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(os.path.dirname(AQUI), "modelo"), os.path.dirname(AQUI)]
import medir_bongo as M        # noqa: E402
import escena                  # noqa: E402
import colocacion as C         # noqa: E402

MANOS = {"der": ("right_rubber_hand", "grande"), "izq": ("left_rubber_hand", "pequeno")}
CERCA = 0.05                  # m: puntos reales a menos de esto de la mano del modelo (con el desplazamiento actual)
SOBRE_PARCHE = 0.012          # m: los puntos a menos de esto del plano del parche no son de la mano


def render_camara(m, d, cap, t_opt, k, segmentacion):
    """Profundidad (m, a lo largo del eje optico) o segmentacion (id de geom, -1 fondo) desde una camara con
    intrinsecas k ([ancho, alto, fx, fy, cx, cy, ...]) y pose optica t_opt."""
    ancho, alto, fy, cx, cy = int(k[0]), int(k[1]), k[3], k[4], k[5]
    wr, hr = 2 * int(np.ceil(max(cx, ancho - cx))), 2 * int(np.ceil(max(cy, alto - cy)))
    cam = m.camera("frente").id
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, (t_opt[:3, :3] @ np.diag([1.0, -1.0, -1.0])).ravel())
    m.cam_pos[cam], m.cam_quat[cam] = t_opt[:3, 3], q
    m.cam_fovy[cam] = np.degrees(2 * np.arctan(hr / 2 / fy))
    mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, hr, wr) as rd:
        if segmentacion:
            rd.enable_segmentation_rendering()
        else:
            rd.enable_depth_rendering()
        rd.update_scene(d, camera=cam)
        img = rd.render()
    u0, v0 = int(round(wr / 2 - cx)), int(round(hr / 2 - cy))
    img = img[v0:v0 + alto, u0:u0 + ancho]
    if segmentacion:
        return np.where(img[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), img[..., 0], -1)
    return img


def puntos_render(prof, mascara, k, t_opt):
    v, u = np.nonzero(mascara)
    z = prof[v, u]
    p = np.stack(((u - k[4]) / k[2] * z, (v - k[5]) / k[3] * z, z), -1)
    return M.transformar(t_opt, p)


def icp_traslacion(real, modelo, iteraciones=30):
    arbol = cKDTree(modelo)
    t = np.zeros(3)
    for _ in range(iteraciones):
        dist, idx = arbol.query(real - t)
        bien = dist < np.percentile(dist, 90) + 1e-6
        paso = np.mean((real - t)[bien] - modelo[idx[bien]], 0)
        t += paso
        if np.linalg.norm(paso) < 1e-5:
            break
    dist, _ = arbol.query(real - t)
    return t, float(np.sqrt(np.mean(dist ** 2)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("captura")
    ap.add_argument("--medido", default=os.path.join(M.RESULTADOS, "bongo_medido.json"))
    ap.add_argument("--salida", default="manos_medidas.json", help="nombre del json en analisis/resultados/")
    ap.add_argument("--plan", help="plan_bongo.json con el que se movio el robot: mano real - mano planeada")
    ap.add_argument("--sin-suelo", action="store_true", help="no corregir el montaje de la camara (el del URDF): con los "
                    "brazos delante apenas se ve el suelo y su ajuste salta (2026-12-11: 4,0 y 1,7 grados en dos "
                    "capturas iguales); con un --medido medido tambien con --sin-suelo, el bongo y las manos quedan "
                    "en el mismo marco")
    a = ap.parse_args()
    cap = dict(np.load(a.captura))
    med = json.load(open(a.medido))
    col = med["colocacion"]
    plan = json.load(open(a.plan)) if a.plan else None
    m = escena.cargar()
    d = mujoco.MjData(m)
    q_nominal, quat_nominal = d.qpos.copy(), m.body("pelvis").quat.copy()      # Regular, pelvis de g1.RPY_REGULAR
    pos_nominal = m.body("pelvis").pos.copy()
    escena.colocar(m, distancia=col["distancia"], lateral=col["lateral"], altura=col["altura"],
                   inclinacion=col["inclinacion"], giro=col["giro"])
    pelvis = None
    if med.get("cuerpo") == "politica":                  # con la politica: la pelvis por las piernas, con los pies
        import cuerpo                                    # donde estaban al medir el bongo
        pelvis = cuerpo.Cuerpo(med["q"]).pelvis(cap["q"])
        print(f"con la politica: la pelvis, desde donde se midio el bongo, movida "
              f"{np.round((pelvis[0] - cuerpo.Cuerpo(med['q']).pelvis(med['q'])[0]) * 1000, 1)} mm")
    if plan is not None and plan.get("cuerpo"):          # la mano planeada, con el cuerpo de trabajo del plan
        pos_nominal = np.array(plan["cuerpo"]["trabajo"]["pelvis_pos"])
        quat_nominal = np.array(plan["cuerpo"]["trabajo"]["pelvis_quat"])
    t_cam = M.camara_en_mundo(m, d, cap, pelvis)         # pone tambien la q de la captura en el modelo
    p, _ = M.nube(cap)
    pw = M.transformar(t_cam, p)
    if a.sin_suelo:
        correccion = "sin corregir (--sin-suelo): el montaje del URDF"
    else:
        t_cam, correccion = M.corregir_camara(t_cam, p, pw, cap)   # con el suelo, o el acelerometro si no se ve bien
    pw = M.transformar(t_cam, p)
    print(f"captura {os.path.basename(a.captura)}; bongo de {os.path.basename(a.medido)} ({med['captura']}); camara "
          f"corregida {correccion}")
    k = cap["k_profundidad"]
    prof = render_camara(m, d, cap, t_cam, k, False)
    seg = render_camara(m, d, cap, t_cam, k, True)
    cuerpo = m.geom_bodyid[np.maximum(seg, 0)]
    mujoco.mj_kinematics(m, d)
    resultado, dibujo = {}, {}
    for lado, (nombre_cuerpo, tambor) in MANOS.items():
        b = m.body(nombre_cuerpo).id
        mask = (seg >= 0) & (cuerpo == b)
        pm = puntos_render(prof, mask, k, t_cam)
        otros = puntos_render(prof, (seg >= 0) & (cuerpo != b) & (cuerpo != 0)
                              & ~np.isin(cuerpo, [m.body(f"bongo{s}").id for s in ("", "_link3", "_link2", "_base")]),
                              k, t_cam)
        c, n = escena.parches(m, d)[tambor]
        er = np.array([-1.0, 0.0, 0.0]) - (-n[0]) * n
        er /= np.linalg.norm(er)
        et = np.cross(n, er)
        t = np.zeros(3)
        for _ in range(3):                               # se vuelve a escoger los puntos con el desplazamiento nuevo
            arbol_m, arbol_o = cKDTree(pm + t), cKDTree(otros + t)
            dm, _ = arbol_m.query(pw)
            do, _ = arbol_o.query(pw)
            sel = (dm < CERCA) & (dm < do) & ((pw - c) @ n > SOBRE_PARCHE)
            real = pw[sel]
            t, rms = icp_traslacion(real, pm)
        resultado[lado] = dict(desplazamiento_mundo_mm=(t * 1000).tolist(),
                               n_mm=float(t @ n * 1000), r_mm=float(t @ er * 1000), t_mm=float(t @ et * 1000),
                               puntos_reales=int(len(real)), puntos_modelo=int(len(pm)), rms_mm=rms * 1000)
        dibujo[lado] = (pm, real, t)
        print(f"  mano {lado}: la real esta a {np.linalg.norm(t) * 1000:.1f} mm de la del modelo: "
              f"{t @ n * 1000:+.1f} mm a lo largo de la normal del parche, {t @ er * 1000:+.1f} hacia el robot y "
              f"{t @ et * 1000:+.1f} a lo ancho (mundo {np.round(t * 1000, 1)}); {len(real)} puntos reales, "
              f"{len(pm)} del modelo, rms {rms * 1000:.1f} mm")
        # las puntas de los dedos respecto al parche medido
        cm, nm = np.array(med["parches"][tambor]["centro"]), np.array(med["parches"][tambor]["normal"])
        er_m = np.array([-1.0, 0.0, 0.0]) - (-nm[0]) * nm
        er_m /= np.linalg.norm(er_m)
        et_m = np.cross(nm, er_m)
        geo = C.geometria_mano(m, d, "right" if lado == "der" else "left")
        puntas = d.xpos[b] + geo["centros"] @ d.xmat[b].reshape(3, 3).T + t
        alturas = (puntas - cm) @ nm - geo["radios"]
        rel = (puntas - np.outer(geo["radios"], nm)).mean(0) - cm
        cerca = np.min(np.linalg.norm(pw[:, None, :] - (pm + t)[None, ::50, :], axis=2), axis=1) > 0.03
        dn = (pw - cm) @ nm
        rad = np.linalg.norm((pw - cm) - np.outer(dn, nm), axis=1)
        R = m.geom(f"parche_{tambor}").size[0]
        plano = pw[(np.abs(dn) < 0.015) & (rad < R - 0.012) & cerca]
        off_plano = float(np.median((plano - cm) @ nm)) if len(plano) > 200 else float("nan")
        resultado[lado].update(puntas_altura_mm=(alturas * 1000).tolist(), puntas_r_mm=float(rel @ er_m * 1000),
                               puntas_t_mm=float(rel @ et_m * 1000), radio_parche_mm=R * 1000,
                               plano_en_esta_captura_mm=off_plano * 1000)
        print(f"    puntas (indice, medio, anular, meñique) a {np.round(alturas * 1000, 1)} mm del parche; su centro "
              f"en el parche a r = {rel @ er_m * 1000:+.0f} mm (hacia el robot; el borde en {R * 1000:.0f}) y "
              f"t = {rel @ et_m * 1000:+.0f} mm. El parche, en esta captura, a {off_plano * 1000:+.1f} mm del medido")
        if plan is not None and alturas.min() > 0.02:          # en la espera, no tocando
            espera = np.array(plan["espera"])
            q_act, quat_act, pos_act = d.qpos.copy(), m.body("pelvis").quat.copy(), m.body("pelvis").pos.copy()
            m.body("pelvis").quat[:], m.body("pelvis").pos[:] = quat_nominal, pos_nominal
            d.qpos[:] = q_nominal
            d.qpos[[m.joint(n).qposadr[0] for n in plan["juntas"]]] = espera
            mujoco.mj_kinematics(m, d)
            planeadas = d.xpos[b] + geo["centros"] @ d.xmat[b].reshape(3, 3).T
            m.body("pelvis").quat[:], m.body("pelvis").pos[:], d.qpos[:] = quat_act, pos_act, q_act
            mujoco.mj_kinematics(m, d)
            dif = (puntas - planeadas).mean(0) - (off_plano if np.isfinite(off_plano) else 0.0) * nm
            resultado[lado].update(real_menos_planeada_mm=(dif * 1000).tolist(), plan=os.path.basename(a.plan))
            print(f"    real - planeada (espera de {os.path.basename(a.plan)}): {np.round(dif * 1000, 1)} mm: "
                  f"{dif @ nm * 1000:+.1f} a lo largo de la normal, {dif @ er_m * 1000:+.1f} hacia el robot, "
                  f"{dif @ et_m * 1000:+.1f} a lo ancho")

    import cv2
    foto = cap["color_bgr"].copy()
    for lado, color in (("der", (0, 220, 0)), ("izq", (0, 220, 255))):
        pm, real, t = dibujo[lado]
        for pts, col_ in ((pm, (0, 0, 255)), (pm + t, color)):
            uv = np.int32(np.round(M.proyectar_color(cap, t_cam, pts)))
            ok = (uv[:, 0] >= 0) & (uv[:, 0] < foto.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < foto.shape[0])
            mask = np.zeros(foto.shape[:2], np.uint8)
            mask[uv[ok, 1], uv[ok, 0]] = 255
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            contornos, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(foto, contornos, -1, col_, 1, cv2.LINE_AA)
    cv2.putText(foto, "rojo: mano del modelo; verde/amarillo: movida segun la medida", (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    imagen = os.path.join(M.RESULTADOS, f"medicion_manos_{os.path.splitext(os.path.basename(a.captura))[0]}.png")
    cv2.imwrite(imagen, foto)
    salida = dict(captura=os.path.basename(a.captura), medido=os.path.basename(a.medido),
                  correccion_camara=correccion, manos=resultado, q=cap["q"].tolist())
    with open(os.path.join(M.RESULTADOS, a.salida), "w") as f:
        json.dump(salida, f, indent=1)
    print(imagen)


if __name__ == "__main__":
    main()
