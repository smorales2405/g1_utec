#!/usr/bin/env python3
"""SOLO LECTURA: captura de la D435i de la cabeza y de rt/lowstate, para medir donde esta el bongo.

No publica nada en DDS (no puede mover el robot) y no cambia nada de la camara: abre la profundidad, el color y el
acelerometro con su configuracion por defecto durante unos segundos y los cierra. Guarda en un .npz:
  - la profundidad mediana de N cuadros (m), cuantos cuadros validos tuvo cada pixel y su desviacion;
  - un cuadro de color;
  - las intrinsecas de la profundidad y del color, la extrinseca profundidad -> color y profundidad -> acelerometro;
  - la media del acelerometro de la camara (la gravedad en su marco);
  - la media de rt/lowstate en ese tiempo: q de los 29 motores, la IMU (rpy, cuaternion, acelerometro), mode_machine.
Despues, en el PC: python3 analisis/medir_bongo.py captura.npz

En el PC2 del robot, con el entorno del teleop (la camara no debe estar abierta por otro programa):
    scp robot/capturar_camara.py unitree@192.168.0.152:/tmp/
    ssh unitree@192.168.0.152 '~/utec/teleoperacion/env_tv/bin/python /tmp/capturar_camara.py --salida /tmp/captura.npz'
    scp unitree@192.168.0.152:/tmp/captura.npz analisis/capturas/

    capturar_camara.py [--iface eth1] [--cuadros 60] [--salida /tmp/captura_bongo.npz]
"""
import argparse, threading, time
import numpy as np
import pyrealsense2 as rs
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

ANCHO, ALTO, FPS = 848, 480, 30


def intrinsecas(perfil):
    i = perfil.as_video_stream_profile().get_intrinsics()
    return np.array([i.width, i.height, i.fx, i.fy, i.ppx, i.ppy, *i.coeffs], dtype=float), str(i.model)


def extrinseca(a, b):
    e = a.get_extrinsics_to(b)
    t = np.eye(4)
    t[:3, :3] = np.array(e.rotation).reshape(3, 3).T     # librealsense guarda la rotacion por columnas
    t[:3, 3] = e.translation
    return t


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--iface", default="eth1")
    p.add_argument("--cuadros", type=int, default=60)
    p.add_argument("--salida", default="/tmp/captura_bongo.npz")
    a = p.parse_args()

    ChannelFactoryInitialize(0, a.iface)
    estado, cerrojo, modos = [], threading.Lock(), set()

    def recibir(m):
        f = ([m.motor_state[i].q for i in range(29)] + list(m.imu_state.rpy) + list(m.imu_state.quaternion)
             + list(m.imu_state.accelerometer))
        with cerrojo:
            estado.append(f)
            modos.add(int(m.mode_machine))

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(recibir)                     # sin cola: el estado mas nuevo

    video, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.depth, ANCHO, ALTO, rs.format.z16, FPS)
    cfg.enable_stream(rs.stream.color, ANCHO, ALTO, rs.format.bgr8, FPS)
    perfil = video.start(cfg)
    dispositivo = perfil.get_device()
    movimiento, p_acel = next((s, q) for s in dispositivo.query_sensors() for q in s.get_stream_profiles()
                              if q.stream_type() == rs.stream.accel and q.fps() == 100)
    acel = []
    movimiento.open(p_acel)
    movimiento.start(lambda f: acel.append(f.as_motion_frame().get_motion_data()))
    try:
        escala = dispositivo.first_depth_sensor().get_depth_scale()
        for _ in range(45):                                  # que se asiente la exposicion automatica
            video.wait_for_frames()
        with cerrojo:
            estado.clear()
        acel.clear()
        prof, color = [], None
        for k in range(a.cuadros):
            fs = video.wait_for_frames()
            prof.append(np.asanyarray(fs.get_depth_frame().get_data()).copy())
            if k == a.cuadros // 2:
                color = np.asanyarray(fs.get_color_frame().get_data()).copy()
        acel_m = np.array([[v.x, v.y, v.z] for v in list(acel)])
    finally:
        video.stop()
        movimiento.stop()
        movimiento.close()
        sub.Close()

    z = np.array(prof, dtype=np.float32) * escala
    z[z <= 0] = np.nan
    validos = np.isfinite(z).sum(0)
    mediana = np.nanmedian(z, axis=0)
    desv = np.nanstd(z, axis=0)
    with cerrojo:
        s = np.array(estado)
    ps = {q.stream_type(): q for q in perfil.get_streams()}
    p_prof, p_color = ps[rs.stream.depth], ps[rs.stream.color]
    k_prof, modelo_prof = intrinsecas(p_prof)
    k_color, modelo_color = intrinsecas(p_color)
    np.savez_compressed(
        a.salida, profundidad=np.nan_to_num(mediana).astype(np.float32), validos=validos.astype(np.uint8),
        desviacion=np.nan_to_num(desv).astype(np.float32), color_bgr=color,
        k_profundidad=k_prof, modelo_profundidad=modelo_prof, k_color=k_color, modelo_color=modelo_color,
        profundidad_a_color=extrinseca(p_prof, p_color), profundidad_a_acel=extrinseca(p_prof, p_acel),
        acel_camara=acel_m.mean(0), acel_camara_desv=acel_m.std(0), acel_n=len(acel_m),
        q=s[:, :29].mean(0), q_desv=s[:, :29].std(0), imu_rpy=s[:, 29:32].mean(0), imu_quat=s[:, 32:36].mean(0),
        imu_acel=s[:, 36:39].mean(0), lowstate_n=len(s), mode_machine=np.array(sorted(modos)),
        serie=dispositivo.get_info(rs.camera_info.serial_number), escala=escala, hora=time.time())
    print(f"{a.salida}: {a.cuadros} cuadros {ANCHO}x{ALTO}, {np.mean(validos > a.cuadros * 0.8) * 100:.0f} % de pixeles "
          f"con profundidad, acelerometro {acel_m.mean(0).round(3)} ({len(acel_m)} muestras), lowstate {len(s)} "
          f"mensajes, mode_machine {sorted(modos)}")


if __name__ == "__main__":
    main()
