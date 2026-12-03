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
>
> **Colocación recomendada (§4):** el stand a **0,56 m** (eje del tubo, desde el centro de la pelvis) y el bongo
> inclinado **35° hacia el robot**, con la altura en el mínimo. Así las puntas de los 4 dedos de cada mano alternan
> entre el centro del parche y su parte baja, casi en el borde. Vale con 0,40–0,68 m y 10°–55°.
>
> **Bongo real medido con la cámara del robot (2026-12-03, §4):** a **0,56 m** y **32°**, 1,5 cm a la izquierda
> del robot y sin giro, con la altura en el mínimo. Ahí se cumplen las 4 tareas del análisis. Se midió sin marcas:
> el suelo corrige el montaje de la cámara y los logos de los parches dan sus centros.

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

## 4. Dónde colocar el bongo

**Pregunta:** con la altura del stand en el mínimo, ¿a qué distancia y con qué inclinación las **puntas de los 4
dedos** (sin el pulgar) pueden alternar entre tocar el **centro** del parche y su **parte baja, casi al borde**?
La mano derecha toca el parche grande y la izquierda el pequeño. «Casi al borde» se toma así: el centro de las 4
puntas a 20 mm del borde del parche, del lado del robot, que es lo más bajo del parche cuando está inclinado hacia
él.

**Cómo** (`analisis/colocacion.py`, unos 17 min con 16 procesos): se prueban 36 distancias (0,10 a 0,80 m) por 23
inclinaciones (−20° a 90°), con el bongo centrado. Una colocación vale si, con IK y la cintura fija en Regular,
cada mano llega a sus dos puntos cumpliendo todo esto:
- **Puntas:** cada punta de dedo es una esfera de 6,3 mm ajustada a la malla de la mano de goma. Las 4 tocan el
  plano del parche (±3 mm) y su centro cae en el punto pedido (±5 mm), dentro del parche.
- **Yema, no dorso:** la dirección al parche está a menos de 35° de la dirección de la punta de cada dedo.
- **El resto de la mano en el aire:** el resto de los dedos, al menos 3 mm por encima del parche; **la palma y el
  pulgar, al menos 20 mm**.
- **Sin choques** con el bongo, el stand, el cuerpo ni el otro brazo. Se comprueban las posturas, y también el
  camino de cada golpe (desde 6 cm por encima, a lo largo de la normal) y el de ir del centro al borde.
- **Las dos manos a la vez,** en las 4 combinaciones de centro y borde.

**Resultado** (`analisis/resultados/mapa.png`): la región en la que se puede es una banda diagonal. Cuanto más se
inclina el bongo, más hay que alejarlo, porque al inclinarse los parches se acercan al robot.

| Inclinación | Distancias que valen (eje del stand, m) |
|---|---|
| −20° / −10° / 0° | 0,18–0,38 / 0,28–0,46 / 0,34–0,52 |
| 10° / 20° / 30° | 0,40–0,58 / 0,42–0,62 / 0,38–0,66 |
| **35°** / 40° / 50° | **0,40–0,68** / 0,42–0,70 / 0,44–0,70 |
| 55° | 0,46–0,66 |
| 60°–65° | ninguna |
| 70°–90° | islas pequeñas entre 0,52 y 0,68 |

**Colocación recomendada:** la más alejada del borde de esa región, para que aguante mejor los errores al colocar
el bongo real. Se cuenta 1 paso de distancia (2 cm) igual que 1 de inclinación (5°) y, a igualdad, se elige la de
más margen en las juntas.

> **Distancia 0,56 m, inclinación 35° hacia el robot, altura en el mínimo, bongo centrado.**
> - **Distancia:** el eje del tubo del stand está a 0,56 m por delante del centro de la pelvis, es decir, a unos
>   0,41 m de las puntas de los pies del robot.
> - **Inclinación:** el tubo de la U y los parches inclinados 35°.
> - **Altura:** 47 mm del soporte al eje de giro.
> - **Dónde quedan los parches:** sus centros en x = 0,411 m y z = 0,938 m; el grande en y = −0,128 y el pequeño
>   en y = +0,113.
> - **Patas del trípode:** las dos delanteras en x = 0,41 m e y = ±0,26 m, lejos de los pies del robot; la
>   tercera, detrás.

Cuánto error de colocación aguanta:
- **Distancia:** con 35° vale de 0,40 a 0,68 m.
- **Inclinación:** a 0,56 m vale de 10° a 55°.
- **Lateral:** ±6 cm, todo lo que se probó.
- **Zona robusta:** se puede con ±4 cm y ±10° de error en una zona de 0,46 a 0,62 m y de 5° a 45°.

**Postura de los brazos** en la recomendada:
- 38° de margen hasta los límites de las juntas;
- el par de gravedad, como mucho el 18 % del máximo de cada motor;
- para ir del centro al borde, ninguna junta se mueve más de 20° (derecha) o 17° (izquierda).

Imágenes en `analisis/resultados/posturas.png`.

**Comprobado en el simulador dinámico** (2026-12-02):
- `sim_bongo.py --distancia 0.56 --inclinacion 35` y `prueba_parches.py` con `--posturas`.
- 8 golpes por `rt/arm_sdk`, alternando las manos y, en cada una, el centro y el borde.
- Golpes de 0,25 s de bajada, 0,1 s abajo y 0,3 s de subida.

| Golpe | Previsto (mm del centro) | En el simulador |
|---|---|---|
| centro, mano derecha y mano izquierda | 0 | 10–12 mm |
| borde, parche grande (mano derecha) | 85 | 81 mm |
| borde, parche pequeño (mano izquierda) | 68 | 64 mm |

Solo hay contactos de cada mano con su parche, de 15–18 N, sin roces con los aros, el cuerpo ni el otro brazo.
`sim_bongo.py` dice en cada contacto con un parche a cuántos mm de su centro cae.

**Lo que no cubre:**
- **El cuerpo:** el análisis es cinemático y con el cuerpo fijo; en Regular, el robot real se balancea un poco.
- **La mano:** la de goma es rígida en el modelo.
- **Los golpes rápidos:** con la ganancia del teleop (kp 80), golpes de 0,18 s se quedan cortos. El control del
  bongo tendrá que tenerlo en cuenta.
- **El camino desde Regular** hasta la postura de tocar hay que planearlo, porque en línea recta las manos pasan
  por debajo de los tambores. `prueba_parches.py` lo hace con dos puntos de paso.
- **Errores mayores:** si el bongo real queda fuera de la zona robusta, se repite el análisis con la colocación
  medida.

### Medida del bongo real con la cámara del robot

**Cómo,** sin marcas ni calibración previa:
1. **Captura** (`robot/capturar_camara.py`, en el PC2, solo lectura): la D435i de la cabeza (la mediana de 60
   cuadros de profundidad a 848×480, una foto de color y su acelerómetro) y `rt/lowstate` (la cintura y la IMU).
2. **Medida** (`analisis/medir_bongo.py`, en el PC):
   - **Cámara:** se coloca con la cadena del URDF, con la pelvis inclinada según su IMU, la cintura medida y
     `d435_joint`. MuJoCo y Pinocchio dan la misma pose.
   - **Corrección con el suelo:** con el montaje del URDF, el suelo sale inclinado 2,4–2,8°: la cámara mira más
     hacia abajo de lo que dice el URDF. El acelerómetro de la cámara da lo mismo en cabeceo (−2,7°).
     - Se gira la cámara sobre sí misma hasta que el suelo sale horizontal (2,6–3,0°), y se sube 14–16 mm para que
       salga a z = 0.
     - Después, el acelerómetro queda a 0,3° en cabeceo y a 1,4° en alabeo.
     - El giro alrededor de la vertical no se puede corregir así.
   - **Parches:** la profundidad da el plano de cada uno, y el centro sale del logo negro de Meinl, que está en el
     centro del parche: su elipse en la foto, llevada al plano.
     - En la profundidad, el borde del parche pequeño sale mal (radio 77–79 mm en lugar de 88, por la sombra y
       porque el cuero se curva en el borde). Solo queda como comprobación.
     - Con el centro del logo y el radio del modelo, el borde dibujado cae sobre el borde real de la foto.
   - **Stand:** se busca la distancia, el lateral, el giro, la inclinación y la altura que ponen los parches del
     modelo donde se midieron.

**Resultado, 2026-12-03:** el bongo se colocó a mano a «unos 0,56 m y 33°».

| | Captura 1 | Captura 2 |
|---|---|---|
| Distancia | 0,561 m | 0,556 m |
| Inclinación | 32,2° | 31,8° |
| Lateral | +1,5 cm (a la izquierda del robot) | +1,5 cm |
| Giro sobre el suelo | +0,2° | +0,4° |
| Altura | +3 mm | +2 mm |
| Lo que no encaja con el modelo | 3,2 mm y 1,0° | 3,3 mm y 1,1° |

- **Parches (captura 1, marco del robot con el suelo en z = 0):**
  - grande: centro en (0,424; −0,111; 0,949) m, inclinado 31,6°;
  - pequeño: centro en (0,425; +0,124; 0,948) m, inclinado 32,8°;
  - entre sus normales hay 1,7°;
  - entre sus centros hay 235 mm, frente a 241,5 en el modelo.
- **Tareas del análisis:** en esa colocación se cumplen las 4, sin choques, con 38–49° de margen en las juntas
  (`medir_bongo.py --evaluar`, en 5 s).
- **Sin la corrección del suelo** saldría 0,581 m y 34,7°. Con ella coincide con lo medido a mano.

**Lo que queda incierto:**
- **Giro de la cámara alrededor de la vertical:** el suelo no lo dice, y afecta al lateral y al giro del bongo.
- **Los 14–16 mm en z:** no se sabe si vienen del montaje de la cámara o de la altura real de la pelvis. Para el
  bongo respecto a los brazos, eso deja 1–2 cm de duda en altura.
- **Golpes en el borde:** apuntan a 20 mm del borde. Antes hay que calibrar las manos respecto a la cámara, viendo
  las manos sobre el parche (moviendo los brazos) o con una marca ArUco en la muñeca.

## 5. Uso

Con el `python3` del sistema (mujoco 3.x, `unitree_sdk2py`):

```bash
cd ~/Documents/g1_utec/g1_play/g1_bongo
python3 sim/sim_bongo.py                 # el simulador con el visor; el bongo, donde dice bongo_stand.xml
python3 sim/prueba_parches.py            # en otra terminal: golpes alternando las manos en los dos parches

python3 sim/sim_bongo.py --distancia 0.42 --inclinacion 30          # el bongo en otro sitio...
python3 sim/prueba_parches.py --distancia 0.42 --inclinacion 30     # ...y la prueba, con los mismos valores

# §4: en la colocacion recomendada, golpes con las puntas de los dedos (centro y borde) con las posturas del analisis
python3 sim/sim_bongo.py --distancia 0.56 --inclinacion 35
python3 sim/prueba_parches.py --distancia 0.56 --inclinacion 35 --golpes 8 --posturas analisis/resultados/colocacion.json

python3 analisis/colocacion.py          # el analisis de §4 (~17 min) -> analisis/resultados/colocacion.json
python3 analisis/colocacion.py --solo-resumen && python3 analisis/mapa.py   # resumen y mapa, sin repetirlo

# §4: medir el bongo real con la camara del robot (la captura es solo lectura: no mueve nada)
scp robot/capturar_camara.py unitree@192.168.0.152:/tmp/
ssh unitree@192.168.0.152 '~/utec/teleoperacion/env_tv/bin/python /tmp/capturar_camara.py --salida /tmp/captura.npz'
scp unitree@192.168.0.152:/tmp/captura.npz analisis/capturas/
python3 analisis/medir_bongo.py analisis/capturas/captura.npz --evaluar
```

- `medir_bongo.py` escribe `analisis/resultados/bongo_medido.json` (la colocación, los parches y los puntos de
  centro y borde en el marco del robot) y `medicion_bongo.png` (la foto con lo medido y el modelo superpuesto).
- Las capturas y la foto anotada no van al repo, que es público (`.gitignore`).
- La cámara no puede estar abierta por otro programa, como el teleop.

- `sim_bongo.py`:
  - **Bongo:** `--distancia`, `--lateral`, `--altura`, `--inclinacion` y `--giro` (§3), o `--medido
    analisis/resultados/bongo_medido.json` (el bongo real, §4).
  - **Ejecución:** `--sin-visor` y `--segundos N`.
  - **Registro:** `--log sim.csv` guarda a 100 Hz el peso, `q`, `q_des` y el par de los 17 motores, y la fuerza y
    la posición de cada mano.
  - **Escena y DDS:** `--escena`, `--dominio`, `--iface` y `--hz-estado`.
  - **Contactos:** escribe cada contacto nuevo de un brazo con su fuerza, con el nombre de la pieza del bongo
    (`parche_grande`, `tambor_pequeno`...), y al final un resumen.
- `prueba_parches.py --posturas`: los golpes con las puntas de los dedos de §4, con las posturas del análisis.
- `prueba_parches.py` sin `--posturas`: una IK de posición, sin colisiones, en el modelo de la escena.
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

## 5b. Tocar el bongo: `robot/tocar_bongo.py`

**El plan** (`analisis/plan_bongo.py`, en el PC, 5 s) sale del bongo medido (`bongo_medido.json`):
- las posturas de contacto y de alzada (6 cm sobre el parche) de cada mano en el centro y en el borde;
- los puntos de paso desde Regular, con las manos delante del pecho y después sobre su espera;
- comprobado sin choques, con los dos brazos a la vez, también desde la postura real de inicio.

Va a `analisis/resultados/plan_bongo.json`.

**El programa** reproduce el plan por `rt/arm_sdk`. Por defecto habla con el simulador; con `--robot`, con el G1.

| Etapa | Qué hace |
|---|---|
| `espera` | las dos manos a 6 cm sobre el centro de su parche, quietas `--quieto` s, y vuelta; no toca |
| `toques` | una mano cada vez, despacio, las puntas hasta el parche y `--pausa` s abajo: derecha centro y borde, izquierda centro y borde |
| `golpes` | `--golpes` golpes alternando derecha centro, izquierda centro, derecha borde e izquierda borde, a `--tempo` golpes/s como mucho |

- **Entrada y salida:** siempre igual. El peso sube de 0 a 1 en 2 s sin mover los brazos, y los brazos van
  inicio → pecho → paso → espera. Al terminar, el mismo camino al revés y el peso baja en 2 s.
- **El mensaje** es el del teleop: los 29 motores en la postura medida al arrancar, con kp y kd de `g1.py`. Solo
  cambian los brazos, con el par de gravedad de Pinocchio. La consigna se queda como mucho a 0,12 rad de la posición
  medida, lo que acota la fuerza.
- **Con `--robot`, antes de publicar nada,** comprueba:
  - que `robot.conf` es de este robot (MAC) y dice `MANOS=goma`;
  - CheckMode y la FSM 501 (Regular);
  - que nadie más publica en `rt/arm_sdk`;
  - que los brazos están cerca de la postura de Regular.

  `--comprobar` hace solo eso.
- **Vuelta segura:** se activa con Ctrl-C, SIGTERM o SIGHUP, si deja de llegar `rt/lowstate`, o si una junta se
  aparta 20° de su consigna durante 0,3 s. La mano que estaba abajo sube, y los brazos vuelven por el camino de ida.
  Otra señal durante la vuelta baja el peso en 1 s.
- **Registro:** a 50 Hz, en `logs/`.

**En el simulador** (2026-12-03, con el bongo medido: `sim_bongo.py --medido analisis/resultados/bongo_medido.json`):

| Etapa | Contactos | Dónde cae (previsto) | Fuerza |
|---|---|---|---|
| `espera` | ninguno | — | — |
| `toques` | solo cada mano con su parche | centro 12–16 mm; borde 78–83 (85) y 60–66 mm (68) | ≤ 8 N |
| `golpes` (8) | solo cada mano con su parche | centro 8–10 mm; borde 81–82 (85) y 63–64 mm (68) | ~20 N |

El error de seguimiento máximo fue de 2,4° en `espera` y `toques`, y de 8° en `golpes`.

**En el robot** (`~/utec/bongo`, con `g1.py` y `plan_bongo.json` al lado):

```bash
python3 analisis/plan_bongo.py
ssh unitree@192.168.0.152 'mkdir -p ~/utec/bongo'
scp robot/tocar_bongo.py g1.py analisis/resultados/plan_bongo.json unitree@192.168.0.152:~/utec/bongo/
ssh unitree@192.168.0.152 'cd ~/utec/bongo && ~/utec/teleoperacion/env_tv/bin/python tocar_bongo.py --robot --etapa espera'
```

**Antes de moverlo, comprobado el 2026-12-03 sin publicar nada:**
- `--comprobar` pasa: MAC, `MANOS=goma`, CheckMode `ai`, FSM 501, nadie en `rt/arm_sdk`, y los brazos a 8° como
  mucho de la postura de Regular.
- En la postura de Regular, el par de gravedad del modelo coincide con el que mide el robot en los brazos: mismo
  signo y a menos de 0,7 Nm.

**Etapa 1 en el robot (2026-12-03, `--etapa espera --quieto 15 --lento 1.5`):** salió bien, sin aborto.
- **Antes:** el bongo, medido otra vez, estaba a 5–7 mm y menos de 1° de la referencia.
- **Seguimiento:** en movimiento, el brazo real va 7–10° por detrás de la consigna, y como mucho 13° (el codo).
  Quieto, como mucho 1,4°. Es la fricción de las juntas, con la consigna limitada a 0,12 rad de la posición, como
  en el teleop. En la simulación eran 2,4°.
- **Cintura:** con los brazos delante, la cintura pitch cede 1,5° (kp 300, sin par de gravedad, como el teleop).

**Calibración de las manos** (`analisis/medir_manos.py`, con la captura hecha en la espera):
- **Método:** el modelo con la `q` medida, visto desde la cámara (profundidad y segmentación de MuJoCo), y un ICP de
  traslación contra la nube real. Encaja con un rms de 3 mm.
- **Resultado:**

  | Mano | Respecto al modelo | Normal del parche | Hacia el robot | A lo ancho |
  |---|---|---|---|---|
  | Derecha | 14 mm | 6 mm más baja | 8 mm | 10 mm |
  | Izquierda | 15 mm | 11 mm más baja | 10 mm | 2 mm |

- **Comprobación:** en la misma captura, los parches salen a menos de 1,3 mm de la referencia, así que es la mano, no
  la cámara.
- **Corrección:** `plan_bongo.py --manos ...` calcula las posturas de cada mano con el bongo del modelo movido al
  revés. Los puntos de paso no cambian: son los mismos que recorrió el robot en la etapa 1.

**Etapa 2 en el robot (2026-12-03, `--etapa toques --pausa 6 --lento 1.5`):** salió bien, sin aborto.
- **Antes:** el bongo, medido dos veces, estaba quieto. En 5 capturas da 0,550–0,563 m y 31,1–32,5°, y lo que varía
  es la corrección del suelo.
- **Toques:** cuatro, con una captura de la cámara en cada uno (`medir_manos.py` da dónde quedan las puntas de los
  dedos en el parche).

  | Toque | Previsto | Centro de las 4 puntas, medido |
  |---|---|---|
  | derecha, centro | (0, 0) | a 11 mm |
  | derecha, borde | a 85 mm del centro | a 84 mm |
  | izquierda, centro | (0, 0) | a 7 mm |
  | izquierda, borde | a 68 mm del centro | a 67 mm |

- **Apoyo:** las puntas quedaron 5–8 mm por debajo del plano del parche, apoyadas. Por el error de las juntas, la
  fuerza fue de unos 5 N.

**La calibración de la etapa 1 se quedaba corta.** Con los brazos delante, la pelvis se inclina 1° más (la IMU pasa
de 2,5° a 3,5°) y la cintura pitch cede 1,5°.
- **Por qué faltaba:** el modelo con la `q` medida ya incluye eso, y el ICP solo veía el resto (6–11 mm).
- **Lo que cuenta para el plan:** la mano real menos la planeada (`medir_manos.py --plan`, con la espera del plan, la
  pelvis y la cintura de Regular).
- **En las 6 manos que estaban en la espera** (3 capturas por mano), la mano real queda:

  | Mano | Más baja | Más cerca del robot | A lo ancho | Dispersión |
  |---|---|---|---|---|
  | Derecha | 24–27 mm | 9 mm | 12–14 mm | 1 mm |
  | Izquierda | 24–28 mm | 8–11 mm | −1 a 3 mm | 2 mm |

- **Efecto en los toques:** la mano iba unos 20 mm más abajo de lo planeado, y el parche la paró antes de llegar a su
  consigna. Por eso los toques cayeron donde se quería, pero apoyando de más.
- **Corrección nueva:** `correccion_manos.py` las promedia en `correccion_manos.json`, y `plan_bongo.py --manos
  analisis/resultados/correccion_manos.json` es el plan actual.

**Etapa 2 repetida con la corrección completa (2026-12-03):** salió bien, sin aborto.

| | Con la primera corrección | Con la completa (previsto) |
|---|---|---|
| Puntas en la espera | 35–45 mm sobre el parche | 58–64 mm (60) |
| Derecha, centro | a 11 mm del centro | a 10 mm |
| Derecha, borde | a 84 mm | a 89 mm (85) |
| Izquierda, centro | a 7 mm | a 3 mm |
| Izquierda, borde | a 67 mm | a 71 mm (68) |
| Altura de las puntas al tocar | 5–8 mm por debajo del plano | de −3 a +5 mm |

En una captura (izquierda, borde) la cámara salió 12–14 mm desplazada. Las alturas de esa captura se cuentan
respecto al parche medido en ella misma.

**Etapa 3, golpes lentos (2026-12-03, `--etapa golpes --golpes 8 --tempo 0.5 --lento 2`):** salió sin aborto.
- **Precisión** (`analisis/analizar_golpes.py`, con la `q` medida y la corrección de las manos): los 8 llegaron al
  parche donde se quería. El centro, a 1–12 mm; el borde, a 86 y 68 mm (previsto: 85 y 68).
- **Velocidad:** llegan a 0,10–0,15 m/s, y algunos en el borde del parche pequeño no sonaron.
- **Por qué:** el brazo real no sigue la consigna como el simulador. Es como un filtro de primer orden de ~0,2 s más
  ~0,1 s de retraso, y la mano toca el parche al final de la bajada, casi parada.

**Identificación del brazo real (`--etapa identificar`, `analisis/identificar_brazo.py`):** con las manos delante del
pecho, escalones de 6° en 0,2 s del codo y del hombro pitch.

| kp | τ real | τ en el simulador (`--real`) |
|---|---|---|
| 40 | 0,17–0,28 s | 0,23–0,28 s |
| 80 | 0,10–0,12 s | 0,11–0,12 s |
| 120 | 0,08–0,09 s | 0,07–0,08 s |

- **El robot sí usa el kp que se le manda:** la respuesta cambia con él.
- **Retraso fijo:** de rt/arm_sdk al movimiento hay ~0,1 s.
- **Modelo:** equivale a 6 N·m·s/rad de amortiguamiento de más en cada junta de los brazos.
- **`sim_bongo.py --real`** añade eso y el retraso. Reproduce la identificación, y también los golpes lentos y el
  aborto que habría en el robot con traslados más rápidos.
- **Consecuencia:** mover el codo a 2,8 rad/s cuesta ~17 N·m solo por ese amortiguamiento. El recorte de 0,12 rad del
  teleop deja 9,6 N·m.

**Compensación** (`tocar_bongo.py --adelanto 0.11 --max-error 0.35`, solo en los golpes y en los cambios entre
centro y borde): la consigna se adelanta `q + 0,11 dq/dt`, la inversa del filtro.
- **Traslados:** van siempre a 0,4 rad/s, sin adelanto y con el recorte del teleop.
- **Seguimiento en los golpes:** se mide contra la consigna de hace 0,1 s, el retraso del robot.
- **En el simulador `--real`**, velocidad de la mano al tocar:

  | Golpes | Al tocar | Fuerza | Par máximo |
  |---|---|---|---|
  | sin compensar, `--lento 2` (como en el robot) | 0,08 m/s | 7–9 N | — |
  | `--adelanto 0.11`, `--lento 1.5` | 0,27–0,30 m/s | 25–30 N | 13 N·m |
  | `--adelanto 0.11`, `--lento 1` | 0,28–0,33 m/s | 24–34 N | 16 N·m |
  | `--adelanto 0.21`, `--lento 1` | 0,34–0,40 m/s, pero 7–10 mm desviado | 31–41 N | 20 N·m |

- **Precisión con 0,11:** el centro a 7–12 mm; el borde a 85–86 y 68–70 mm.

## 6. Qué hay aquí

```
g1_bongo/
├── README.md
├── g1.py                       orden de los motores, índices de arm_sdk, ganancias, postura de Regular medida
├── modelo/
│   ├── generar_modelo.py       URDF → g1_manos_goma.xml
│   ├── g1_manos_goma.xml       (generado) el G1 .152 fijo en Regular, 17 juntas y 17 motores
│   ├── escena.xml              robot, bongo, suelo, luz y cámaras
│   ├── escena.py               carga la escena con el bongo donde se quiera (distancia, lateral, altura,
│   │                           inclinación y giro)
│   ├── bongo_stand.xml         (generado) el stand con el bongo para la escena, sin juntas
│   ├── postura_regular_152.json  la medida en el robot
│   └── bongo/
│       ├── generar_bongo.py    modelos de Autodesk → mallas, texturas, URDF y MJCF, ajustados al real
│       ├── mallas.py           leer y escribir OBJ, reducir triángulos, normales, piezas simples
│       ├── bongo_stand.urdf    (generado) el stand y el bongo, con las juntas de altura e inclinación
│       ├── mallas/             (generado) OBJ en metros, uno por eslabón y material, y bongo.mtl
│       └── texturas/           (generado) madera de los tambores y de la unión, cuero de los parches
├── analisis/
│   ├── colocacion.py           §4: distancia e inclinación del bongo con las que las puntas de los dedos llegan
│   ├── mapa.py                 el mapa de resultados
│   ├── medir_bongo.py          §4: dónde está el bongo real, con una captura de la cámara del robot
│   ├── plan_bongo.py           §5b: posturas para tocar el bongo medido -> resultados/plan_bongo.json
│   ├── medir_manos.py          §5b: dónde están las manos reales respecto al modelo (cámara, sin marcas)
│   ├── correccion_manos.py     §5b: media de "mano real - planeada" -> resultados/correccion_manos.json
│   ├── analizar_golpes.py      §5b: dónde y a qué velocidad llega cada golpe, desde el registro del robot
│   ├── identificar_brazo.py    §5b: respuesta del brazo real (etapa identificar)
│   ├── capturas/               (local, no va al repo) capturas de robot/capturar_camara.py
│   └── resultados/             colocacion.json (posturas de cada colocación), mapa.png, posturas.png y
│                               bongo_medido.json (el bongo real medido)
├── sim/
│   ├── sim_bongo.py            simulador: MuJoCo + rt/arm_sdk + rt/lowstate + contactos
│   ├── prueba_parches.py       golpes en los dos parches (solo simulador)
│   └── prueba_arm_sdk.py       entrada, golpes a una postura fija y salida (solo simulador)
└── robot/
    ├── tocar_bongo.py          §5b: toca el bongo por rt/arm_sdk (simulador, o el robot con --robot)
    ├── medir_postura.py        SOLO LECTURA, en el PC2: postura y IMU desde rt/lowstate
    └── capturar_camara.py      SOLO LECTURA, en el PC2: la D435i (profundidad, color, acelerómetro) y rt/lowstate
```

## 7. Pendiente

1. ~~Colocar el bongo real~~ **Hecho el 2026-12-03:** medido con la cámara a 0,56 m y 32° (§4), dentro de la
   zona robusta.
   - **Falta calibrar las manos respecto a la cámara** antes de golpear el borde. Hay que mover los brazos.
   - **Distancia entre los centros de los parches:** se midieron 235 mm, y el modelo tiene 241,5. Comprobarla con
     cinta métrica.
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
4. **El código del bongo para el PC2:**
   - con las comprobaciones de `lanzar_teleop.py` antes de mover el robot: `robot.conf` y MAC, `CheckMode`, FSM 501
     y nadie publicando en `rt/arm_sdk`;
   - con golpes que lleguen pese al retraso del PD (kp 80);
   - con el camino desde Regular planeado (§4).
