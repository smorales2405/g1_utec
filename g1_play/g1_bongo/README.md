# G1 tocando el bongo: simulación en MuJoCo

El G1 EDU-U6 **.152** (`192.168.0.152`, el de las **manos de goma**) de pie en **modo Regular** (R1+Y, FSM 501),
moviendo los brazos por **`rt/arm_sdk`** para tocar un bongo con las manos. Aquí está el entorno de simulación: el
robot en MuJoCo recibe y publica por DDS lo mismo que el real, así que el código de control (que correrá en el
**PC2 del robot**) se prueba primero contra el simulador.

> **Estado (2026-12-02):** el entorno funciona, **con el bongo del laboratorio en su stand** delante del robot
> (§3). Con el peso en 0, el robot se queda en la postura de Regular medida en el .152. Por `rt/arm_sdk` se mueven
> la cintura y los brazos, y se ven los contactos de los brazos con cada pieza del bongo. Con el stand a 0,30 m,
> la mano derecha golpea el parche grande y la izquierda el pequeño.
>
> **Objetivo:** buscar en simulación la distancia y la inclinación del bongo con las que las manos tocan bien los
> parches, y colocar después el bongo real con esas medidas, estimando su posición con la cámara del robot.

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

## 2. El robot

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
- **Mallas**: cada una con su ruta relativa, sin `meshdir`: en MuJoCo, el `meshdir` de un archivo incluido vale
  para toda la escena, también para el bongo.

`modelo/escena.xml` incluye el robot y el bongo (§3), y añade el suelo, la luz y las cámaras `frente`, `lado` y
`arriba`.

## 3. El bongo y su stand

`modelo/bongo/generar_bongo.py` hace las mallas, las texturas, el **URDF** (`modelo/bongo/bongo_stand.urdf`) y el
**MJCF** de la escena (`modelo/bongo_stand.xml`). Parte de los modelos 3D de Autodesk de `~/Documents/G1 Bongos`
(el ensamble del stand y el bongo). Los originales, de hasta 160 MB, no van al repo; aquí quedan reducidos a 6,8 MB.

**Eslabones y juntas** (x hacia el robot, z arriba, y a lo largo de la línea entre los tambores):

| Eslabón | Qué es | Junta (en el URDF) |
|---|---|---|
| `bongo_base` | trípode, tubo exterior y abrazadera de altura; origen en el suelo, en el eje del tubo | — |
| `bongo_link2` | tubo interior y la mitad de la rótula; origen en el eje de giro | `bongo_altura`, prismática en z, **0 a 0,30 m** |
| `bongo_link3` | la otra mitad de la rótula con su acople, el tubo, la U y el perno en T | `bongo_inclinacion`, rotacional en y, **−21° a 90°** |
| `bongo` | los dos tambores y su unión; origen en la cara de abajo de la unión | fija, en la base de la U |

- **Inclinación:** positiva inclina los parches hacia el robot, hasta 90°. Hacia el otro lado llega a −21°, como
  en `bongo_stand_rotated.jpeg`.
- **Con las dos juntas en 0**, las medidas son las del real, en mm: 96 + 538 + 47 + 151 + 145 = **977**.
  - 96: del suelo a la parte baja del tubo.
  - 538: de ahí al soporte, que es la parte de arriba de la abrazadera.
  - 47: del soporte al eje de giro.
  - 151: del eje a la base de la U.
  - 145: de la base de la U a la parte superior del bongo.
- **Más medidas del real:** del eje al tubo del link3 hay 35 mm; la U mide 61 mm por dentro y 90 de alto.
- **El bongo en la U:** la unión se apoya en la base de la U, y el perno la empuja contra el brazo del lado del
  robot (`bongo_adjustment.jpeg`).

**Qué se cambió de los modelos de Autodesk** (detalle en la cabecera de `generar_bongo.py`):
- **Base:** en vertical, por tramos, para que dé 96 y 538 mm; el modelo daba 91,2 y 515,9. La abrazadera no se
  estira.
- **Link3:** se quitan la varilla inclinada y su aleta. En su lugar van un tubo vertical de 3/4", una U de pletina
  de 30 × 4 mm y el perno en T con su placa, como en `bongo_stand_upper.jpeg`. El acople pasa de 41 a 35 mm del
  eje.
- **Unión del bongo:** de 47,6 a 42 mm de ancho.
- **Tambores:** eran 34 mm más bajos que los reales.
  - Se estiran en vertical entre el aro inferior y las orejas del aro superior (×1,50 el grande, ×1,46 el pequeño),
    hasta que de la parte baja de la unión al parche hay 145 mm.
  - El aro superior pasa a medir 20 mm, y el parche sobresale 12,5 mm del aro en el grande y 15 en el pequeño.
  - Los diámetros no cambian: 235 y 199 mm de aro, como en las fotos.
- **Colores:** stand cromado con patas de goma negra. Tambores de madera roja, negra abajo y más oscura bajo el
  aro (textura). Parches de cuero crudo (textura, sin logos). Aros y soportes negros, y ganchos y tuercas
  cromados con capuchones negros.

**En la escena**, el bongo está delante del robot, con el tambor grande a su derecha (y < 0) y el pequeño a su
izquierda. En MuJoCo el stand **no tiene juntas**, para que los golpes no lo muevan. `modelo/escena.py` lo coloca
al cargar la escena, con MjSpec:

```python
import escena                      # modelo/escena.py
m = escena.cargar(distancia=0.30, lateral=0.0, altura=0.0, inclinacion=0.0)   # MjModel
escena.parches(m, d)               # centro y normal de cada parche en el mundo
```

- `distancia`: x del eje del stand, en m. El robot está en x = 0 mirando a +x.
- `lateral`: y del eje del stand, en m.
- `altura`: la junta `bongo_altura`, en m.
- `inclinacion`: la junta `bongo_inclinacion`, en grados.

**Por defecto**, el stand está a 0,30 m y las dos juntas en 0. Así los centros de los parches quedan en
x = 0,326 m, a 0,977 m de altura, en y = −0,128 (grande) y +0,113 (pequeño). Las manos del robot llegan hacia
delante hasta unos 0,45 m a esa altura, y los hombros están a 1,056 m. Al inclinar el bongo, los parches se acercan
al robot, porque giran sobre la rótula, que queda 15 cm por debajo de la U: con 30° hay que alejar el stand.

**Colisiones** (las mismas en el URDF y en el MJCF, primitivas):
- `parche_grande` y `parche_pequeno`: la superficie del parche.
- `tambor_grande` y `tambor_pequeno`: el tambor hasta el aro superior.
- `union_bongo`.
- `stand_*`: tubos, rótula, acople, U y perno. Las patas no tienen colisión.

Todas llevan `contype="1" conaffinity="11"`: chocan con los brazos. Los sitios `centro_parche_grande` y
`centro_parche_pequeno` están en el centro de cada parche, con su z normal al parche.

**Masas estimadas** (no se pesaron): 3,0 kg la base, 0,6 el link2, 0,45 el link3 y 3,0 el bongo. En la simulación
no influyen, porque el stand está fijo.

**Comprobado el 2026-12-02:**
- El URDF carga en MuJoCo y en Pinocchio, con la misma cinemática.
- Con las juntas en 0, el parche queda a 0,977 m; con la altura en 0,30, a 1,277 m; a 90°, los parches miran
  hacia el robot.
- Comparado con las fotos, en renders a 0°, −21° y 90°.

## 4. Uso

Con el `python3` del sistema (mujoco 3.x, `unitree_sdk2py`):

```bash
cd ~/Documents/g1_utec/g1_play/g1_bongo
python3 sim/sim_bongo.py                 # el simulador con el visor; el bongo, donde dice bongo_stand.xml
python3 sim/prueba_parches.py            # en otra terminal: golpes alternando las manos en los dos parches

python3 sim/sim_bongo.py --distancia 0.42 --inclinacion 30          # el bongo en otro sitio...
python3 sim/prueba_parches.py --distancia 0.42 --inclinacion 30     # ...y la prueba, con los mismos valores
```

- `sim_bongo.py`:
  - **Bongo:** `--distancia`, `--lateral`, `--altura` e `--inclinacion` (§3).
  - **Ejecución:** `--sin-visor` y `--segundos N`.
  - **Registro:** `--log sim.csv` guarda a 100 Hz el peso, `q`, `q_des` y el par de los 17 motores, y la fuerza y
    la posición de cada mano.
  - **Escena y DDS:** `--escena`, `--dominio`, `--iface` y `--hz-estado`.
  - **Contactos:** escribe cada contacto nuevo de un brazo con su fuerza, con el nombre de la pieza del bongo
    (`parche_grande`, `tambor_pequeno`...), y al final un resumen.
- `prueba_parches.py`: una IK de posición, sin colisiones, en el modelo de la escena.
  - Pone el centro de cada mano 12 cm por encima del centro de su parche y lo baja hasta el parche.
  - Golpes de 0,18 s, con la misma entrada y salida del peso que el teleop.
  - Hay que darle la misma posición del bongo que a `sim_bongo.py`.
  - Si el bongo queda demasiado cerca, la IK cruza los brazos por el cuerpo: es una prueba, no el control del
    bongo.
- `prueba_arm_sdk.py`: entrada, golpes a una postura fija y salida. Con el bongo a 0,30 m, las manos tocan los
  tambores por debajo; para golpes al aire, lanza el simulador con `--distancia 1.5`.
- Las dos pruebas **solo hablan con el simulador**: dominio 1 en `lo`, sin opción de cambiarlo.
- **Regenerar:**
  - después de cambiar el URDF del robot o la postura medida: `python3 modelo/generar_modelo.py`;
  - después de cambiar una medida del bongo: `python3 modelo/bongo/generar_bongo.py`. Tarda unos 12 s y necesita
    los originales en `~/Documents/G1 Bongos`, o en otra carpeta con `--origen`.

**Probado el 2026-12-01** (sin visor y con él), en tiempo real (retraso +0,00 s) y con `rt/arm_sdk` a 500 Hz:
- **Entrada:** el peso sube de 0 a 1 sin que los brazos se muevan (0,00°).
- **Golpes de 0,15 s:** la mano baja ~0,2 m, con un retraso de seguimiento de hasta 13°. Es el PD de kp 80, y en
  el robot será parecido.
- **Salida:** con el peso en 0, los brazos quedan a 0,03° de la postura de Regular.
- **Contactos:** el hombro roll del brazo izquierdo hacia dentro lleva la mano y la muñeca contra la cadera (10–24 N).

**Con el bongo, probado el 2026-12-02** (`prueba_parches.py`, 4 golpes), en tiempo real:

| Bongo | Parches (centro) | Contactos |
|---|---|---|
| a 0,30 m, 0° (por defecto) | x 0,326, z 0,977 m | solo `right_rubber_hand - parche_grande` (42 N) y `left_rubber_hand - parche_pequeno` (40 N) |
| a 0,42 m, 30° | x 0,294, z 0,950 m | solo los dos parches (144 y 93 N: el golpe va a lo largo de la normal) |
| a 0,30 m, 30°, altura 0,05 | x 0,174, z 1,000 m | demasiado cerca: la IK cruza los brazos por el cuerpo |

## 5. Qué hay aquí

```
g1_bongo/
├── README.md
├── g1.py                       orden de los motores, índices de arm_sdk, ganancias, postura de Regular medida
├── modelo/
│   ├── generar_modelo.py       URDF → g1_manos_goma.xml
│   ├── g1_manos_goma.xml       (generado) el G1 .152 fijo en Regular, 17 juntas y 17 motores
│   ├── escena.xml              robot, bongo, suelo, luz y cámaras
│   ├── escena.py               carga la escena con el bongo donde se quiera (distancia, altura, inclinación)
│   ├── bongo_stand.xml         (generado) el stand con el bongo para la escena, sin juntas
│   ├── postura_regular_152.json  la medida en el robot
│   └── bongo/
│       ├── generar_bongo.py    modelos de Autodesk → mallas, texturas, URDF y MJCF, ajustados al real
│       ├── mallas.py           leer y escribir OBJ, reducir triángulos, normales, piezas simples
│       ├── bongo_stand.urdf    (generado) el stand y el bongo, con las juntas de altura e inclinación
│       ├── mallas/             (generado) OBJ en metros, uno por eslabón y material, y bongo.mtl
│       └── texturas/           (generado) madera de los tambores y de la unión, cuero de los parches
├── sim/
│   ├── sim_bongo.py            simulador: MuJoCo + rt/arm_sdk + rt/lowstate + contactos
│   ├── prueba_parches.py       golpes en los dos parches (solo simulador)
│   └── prueba_arm_sdk.py       entrada, golpes a una postura fija y salida (solo simulador)
└── robot/
    └── medir_postura.py        SOLO LECTURA, en el PC2: postura y IMU desde rt/lowstate
```

## 6. Pendiente

1. **Distancia e inclinación del bongo:** buscarlas en simulación (§3, `escena.cargar`). Después, colocar el bongo
   real con esas medidas y estimar su posición con la cámara del robot.
2. **Bongo:**
   - **Altura total de los tambores:** no se midió. La da el estiramiento del modelo hasta los 145 mm: 185 mm del
     parche a la parte baja del aro inferior, y en la foto se estiman unos 180. Si importa, medirla y ajustar
     `generar_bongo.py`.
   - **Masas:** pesar el stand y el bongo.
   - **Parches:** el contacto es el de MuJoCo por defecto, no el de un parche de cuero.
3. ~~¿Muñeca 4010 o 5010?~~ **Resuelto el 2026-12-01: es la 5010**, así que el modelo del modo 15 es el
   correcto. `rt/lowstate` dice `mode_machine` 5 (muñecas 4010) y la app dice 15 (5010). En la cinemática, lo único
   que cambia entre los dos es la **distancia entre el eje de muñeca pitch y el de muñeca yaw**: 51 mm con la 5010
   y 46 mm con la 4010; o, del eje pitch a la cara donde se monta la mano, 92 mm frente a 87,5 mm. Se midió con
   calibre en el robot real y coincide con la 5010. El 5 de `rt/lowstate` es lo que publica el robot, no su muñeca.
4. El código del bongo para el PC2, con las comprobaciones de `lanzar_teleop.py` antes de mover el robot:
   `robot.conf` y MAC, `CheckMode`, FSM 501 y nadie publicando en `rt/arm_sdk`.
