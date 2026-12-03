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

    python3 analisis/medir_manos.py analisis/capturas/captura_espera_1.npz
-> analisis/resultados/manos_medidas.json y medicion_manos.png (no va al repo: es una foto)
"""
import argparse, json, os, sys
import numpy as np
import mujoco
from scipy.spatial import cKDTree

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(os.path.dirname(AQUI), "modelo"), os.path.dirname(AQUI)]
import medir_bongo as M        # noqa: E402
import escena                  # noqa: E402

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
    a = ap.parse_args()
    cap = dict(np.load(a.captura))
    med = json.load(open(a.medido))
    col = med["colocacion"]
    m = escena.cargar()
    d = mujoco.MjData(m)
    escena.colocar(m, distancia=col["distancia"], lateral=col["lateral"], altura=col["altura"],
                   inclinacion=col["inclinacion"], giro=col["giro"])
    t_cam = M.camara_en_mundo(m, d, cap)                 # pone tambien la q de la captura en el modelo
    p, _ = M.nube(cap)
    pw = M.transformar(t_cam, p)
    sl = M.suelo(pw)
    t_cam, giro, dz = M.corregir_con_suelo(t_cam, pw, sl)
    pw = M.transformar(t_cam, p)
    print(f"captura {os.path.basename(a.captura)}; bongo de {os.path.basename(a.medido)} ({med['captura']}); camara "
          f"corregida con el suelo {giro:.2f} grados y {dz * 1000:+.1f} mm")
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
    cv2.imwrite(os.path.join(M.RESULTADOS, "medicion_manos.png"), foto)
    salida = dict(captura=os.path.basename(a.captura), medido=os.path.basename(a.medido),
                  correccion_suelo=dict(giro=giro, dz_mm=dz * 1000), manos=resultado, q=cap["q"].tolist())
    with open(os.path.join(M.RESULTADOS, "manos_medidas.json"), "w") as f:
        json.dump(salida, f, indent=1)
    print(os.path.join(M.RESULTADOS, "medicion_manos.png"))


if __name__ == "__main__":
    main()
