# G1 tocando el bongo: simulación en MuJoCo

El G1 EDU-U6 **.152** (`192.168.0.152`, el de las **manos de goma**) de pie en **modo Regular** (R1+Y, FSM 501),
moviendo los brazos por **`rt/arm_sdk`** para tocar un bongo con las manos. Aquí está el entorno de simulación: el
robot en MuJoCo recibe y publica por DDS lo mismo que el real, así que el código de control (que correrá en el
**PC2 del robot**) se prueba primero contra el simulador.

> **Estado (2026-12-01):** el entorno funciona. Con el peso en 0, el robot se queda en la postura de Regular
> medida en el .152. Por `rt/arm_sdk` se mueven la cintura y los brazos, y se ven los contactos de los brazos.
> **Falta el modelo del bongo** (§5).

## 1. Qué se simula

| | En el simulador | En el robot real |
|---|---|---|
| Cuerpo | **pelvis fija** al mundo y piernas rígidas en la postura medida, con los pies en el suelo | de pie, con la locomoción de Unitree equilibrándolo |
| Cintura y brazos (motores 12–28) | PD con la mezcla de `rt/arm_sdk` (abajo) y el límite de par del URDF | la locomoción mezcla su consigna con la de `rt/arm_sdk` |
| `rt/lowstate` | 500 Hz, los 29 motores, la IMU de la pelvis y `mode_machine` 5 | ~1000 msg/s, `mode_machine` 5 |
| DDS | **dominio 1 en `lo`** | dominio 0 en `eth1` (PC2) |
| Contactos | manos y brazos contra el entorno (suelo, bongo), el cuerpo y el otro brazo | — |

**La mezcla de `rt/arm_sdk`**: el peso `w` va en `motor_cmd[29].q`, recortado a [0, 1]. En cada motor de 12 a 28:

```
q_des = w·q + (1−w)·q_loco      dq_des = w·dq      kp = w·kp + (1−w)·kp_loco      kd igual
tau   = kp·(q_des − q) + kd·(dq_des − dq) + w·tau + (1−w)·par_gravedad
```

La «locomoción» del simulador es un PD a la postura de Regular, con las ganancias del teleop (cintura kp 300, brazos
80, muñecas 40), más el par de gravedad del modelo. Por eso, con el peso en 0, el robot se queda exactamente en la
postura medida. **No es el control de Unitree**: cómo mezcla de verdad no se sabe. Lo que hace el robot real si
`rt/arm_sdk` deja de llegar con el peso en 1 tampoco se sabe. El simulador mantiene el último mensaje y lo avisa.

**Lo que tiene que hacer el código de control** (lo hace `sim/prueba_arm_sdk.py`, igual que el teleop):
- subir el peso de 0 a 1 en ~2 s, con la consigna en la postura actual;
- mandar su propio **par de gravedad** en `tau`, porque con el peso en 1 nadie más lo compensa. Sin él, los brazos
  caen unos grados (kp 80);
- al terminar, volver a la postura inicial y bajar el peso a 0 en ~2 s;
- poner el CRC en cada mensaje (`unitree_sdk2py.utils.crc.CRC`).

## 2. El modelo

`modelo/g1_manos_goma.xml` lo genera `modelo/generar_modelo.py` a partir del URDF del repo,
`ros2_g1_ws/.../urdf/g1_29dof_with_fake_hands.urdf`: **modo 15** (muñecas 5010), manos de goma, masas de la
balanza, 36,85 kg.

- **Postura de Regular medida en el .152** el 2026-12-01 (`robot/medir_postura.py`, solo lectura). Fueron 6256
  muestras de `rt/lowstate` en 6 s, con el robot quieto (desviación < 0,01°), `CheckMode 'ai'`, FSM 501 y nadie
  publicando en `rt/arm_sdk`. Los datos están en `modelo/postura_regular_152.json`, y la postura en
  `g1.POSTURA_REGULAR`:

  | | izq | der |
  |---|---|---|
  | hombro pitch / roll / yaw | 16,6° / 12,5° / −0,5° | 16,7° / −13,0° / 1,3° |
  | codo | 56,4° | 56,1° |
  | muñeca roll / pitch / yaw | 10,2° / 1,4° / −0,8° | −13,7° / 2,2° / −0,3° |
  | cadera pitch, rodilla, tobillo pitch | −19,0°, 35,2°, −17,7° | −21,0°, 35,8°, −15,9° |

  Cintura: yaw −0,1°, roll −0,1°, pitch −1,8°. IMU: roll 0,3°, pitch 2,4°.
- **Pelvis**: tiene la orientación de la IMU (roll y pitch; yaw 0, mirando a +x) y está a **0,764 m**, la altura a
  la que las suelas tocan z = 0. Con esa orientación, los pies quedan a 1,1° y 1,4° de estar planos.
- **Juntas de cintura y brazos**: se mide `qpos` desde el cero del URDF, el mismo que en el robot. Llevan
  `ref` = postura medida, así que el modelo **arranca en Regular sin keyframe** (con `mj_resetData` también).
- **Colisiones**: se usan las mallas (MuJoCo toma su envolvente convexa) en cuatro grupos: 1 entorno, 2 brazo
  izquierdo, 4 cuerpo, 8 brazo derecho.
  - Cada brazo, del hombro yaw a la mano, choca con el entorno, con el cuerpo y con el otro brazo.
  - En la postura de Regular no hay ningún contacto. Con el hombro roll a 0, el antebrazo ya choca con la cadera.
  - En el visor, la tecla 3 muestra la geometría de colisión.
- **Sitios** `mano_izq` y `mano_der`, en el centro de masas de cada mano. En Regular están en (0,03, ±0,25, 0,61) m.
- **Juntas**: armadura 0,01, amortiguamiento 0,05 y fricción 0,2 (0,1 en las muñecas), como en el MJCF de Unitree.

`modelo/escena.xml` incluye el robot y añade el suelo, la luz y las cámaras `frente`, `lado` y `arriba`.

## 3. Uso

Con el `python3` del sistema (mujoco 3.x, `unitree_sdk2py`):

```bash
cd ~/Documents/g1_utec/g1_play/g1_bongo
python3 sim/sim_bongo.py                 # el simulador, con el visor
python3 sim/prueba_arm_sdk.py            # en otra terminal: entrada, 6 golpes al aire alternando manos y salida
```

- `sim_bongo.py`: `--sin-visor`, `--segundos N`, `--log sim.csv` (a 100 Hz: peso, `q`, `q_des` y par de los 17
  motores, y fuerza y posición de cada mano), `--escena`, `--dominio`, `--iface` y `--hz-estado`. Escribe cada
  contacto nuevo de un brazo con su fuerza y, al final, un resumen.
- `prueba_arm_sdk.py` **solo habla con el simulador** (dominio 1 en `lo`, sin opción de cambiarlo).
- Después de cambiar el URDF o la postura medida: `python3 modelo/generar_modelo.py`.

**Probado el 2026-12-01** (sin visor y con él), en tiempo real (retraso +0,00 s) y con `rt/arm_sdk` a 500 Hz:
- **Entrada:** el peso sube de 0 a 1 sin que los brazos se muevan (0,00°).
- **Golpes de 0,15 s:** la mano baja ~0,2 m, con un retraso de seguimiento de hasta 13°. Es el PD de kp 80, y en
  el robot será parecido.
- **Salida:** con el peso en 0, los brazos quedan a 0,03° de la postura de Regular.
- **Contactos:** el hombro roll del brazo izquierdo hacia dentro lleva la mano y la muñeca contra la cadera (10–24 N).

## 4. Qué hay aquí

```
g1_bongo/
├── README.md
├── g1.py                       orden de los motores, índices de arm_sdk, ganancias, postura de Regular medida
├── modelo/
│   ├── generar_modelo.py       URDF → g1_manos_goma.xml
│   ├── g1_manos_goma.xml       (generado) el G1 .152 fijo en Regular, 17 juntas y 17 motores
│   ├── escena.xml              robot, suelo, luz y cámaras; aquí se incluirá el bongo
│   └── postura_regular_152.json  la medida en el robot
├── sim/
│   ├── sim_bongo.py            simulador: MuJoCo + rt/arm_sdk + rt/lowstate + contactos
│   └── prueba_arm_sdk.py       cliente de prueba (solo simulador)
└── robot/
    └── medir_postura.py        SOLO LECTURA, en el PC2: postura y IMU desde rt/lowstate
```

## 5. Pendiente

1. **El bongo:** irá como `modelo/bongo.xml`, incluido en `escena.xml`. Sus geometrías de colisión llevan
   `contype="1" conaffinity="11"`. Para medir los golpes contra su parche, `--log` ya guarda la fuerza de cada mano.
2. **¿Muñeca 4010 o 5010?** `rt/lowstate` dice `mode_machine` 5 (muñecas 4010) y la app dice 15 (5010). En la
   cinemática, lo único que cambia entre los dos modelos es la **distancia entre el eje de muñeca pitch y el de
   muñeca yaw**: **51 mm con la 5010 y 46 mm con la 4010**. Se puede medir con un calibre, a lo largo del antebrazo,
   entre los centros de las dos tapas de esos motores. Se puede comprobar con la distancia del eje pitch a la cara
   donde se monta la mano: 92 mm con la 5010 y 87,5 mm con la 4010.
   - El resto de la cadena es igual: codo → muñeca roll 100 mm y roll → pitch 38 mm.
   - También cambia el par de esos dos motores (13,4 frente a 5 N·m), pero medirlo exige forzar la muñeca.
3. El código del bongo para el PC2, con las comprobaciones de `lanzar_teleop.py` antes de mover el robot:
   `robot.conf` y MAC, `CheckMode`, FSM 501 y nadie publicando en `rt/arm_sdk`.
