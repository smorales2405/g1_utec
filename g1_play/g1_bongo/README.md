# G1 tocando el bongo: simulación en MuJoCo

El G1 EDU-U6 **.152** (`192.168.0.152`, el de las **manos de goma**) de pie en **modo Regular** (R1+Y, FSM 501),
moviendo los brazos por **`rt/arm_sdk`** para tocar un bongo con las manos. Aquí está el entorno de simulación: el
robot en MuJoCo recibe y publica por DDS lo mismo que el real, así que el código de control (que correrá en el
**PC2 del robot**) se prueba primero contra el simulador.

> **Estado (2026-12-10):** el .152, de pie con la política de piernas nueva, **toca la partitura extendida entera**
> (el martillo, 501 golpes): cada mano en su tambor, los golpes abiertos cerca del borde y los suaves en el centro;
> suenan todos y los abiertos destacan. La partitura simple, preparada para la misma inclinación (~16°). Las dos
> versiones, cómo tocarlas (`robot/tocar_version.sh`) y cómo repetir la configuración, en **§5e**.
> **2026-12-11:** tras reiniciar el robot y recolocar el bongo, los dos planes rehechos para el bongo movido; **la
> simple, entera en el robot (251/251)**, y 4 compases de la extendida (33/33), pero los golpes de la mano derecha en
> el borde del grande suenan ~7 dB más flojos que el día anterior. El robot golpea igual (medido con la cámara y el
> registro); los dos tambores suenan un 5–8 % más graves: hay que afinarlos (§5e, «Después de reiniciar el robot»).
>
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
> **Con la política de piernas (2026-12-03, §5c):** en Regular el robot empezó a oscilar, así que ahora se sostiene
> con la política de piernas del laboratorio y los brazos van por `rt/arm_reference`. Con la política el cuerpo se
> mueve con los brazos (en la espera, la pelvis 6–7 cm atrás y 5–6° más inclinada), así que el bongo va **más cerca:
> 0,52 m y 33°**. **En el robot (2026-12-04), los 8 golpes tocan el parche y suenan, y una secuencia de 10 golpes
> alternados, uno cada 0,5 s, suena entera y fuerte con el golpe que gira, en el centro y en el borde de abajo** (§5c).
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

**Cuando la cámara ve poco suelo** (2026-12-07): la corrección con el suelo necesita verlo bien. De día y con el bongo
delante, el plano del suelo salió con menos de 1000 puntos (normalmente 15 000–20 000), girado 9–10° y distinto en cada
captura: el bongo salía a 0,45 m y 26°, cuando con el nivel del celular medía 32°. El acelerómetro de la cámara, en
cambio, da lo mismo en todas las sesiones. Ahora, si el plano del suelo tiene menos de 5000 puntos o difiere más de 2°
del acelerómetro, el giro de la cámara sale del acelerómetro con su desvío de siempre (calibrado en 14 capturas con el
suelo bien visto: cabeceo −0,4 ± 0,35°, alabeo −0,9 ± 0,1°) y la altura es la típica (+15 mm). Con eso, ese día:
0,515 m y 32,4° en las dos capturas (a 0,1 mm y 0,1° una de otra). Una captura del 2026-12-04 con poco suelo pasa de
35,3° a 32,4°: algunos «el bongo se movió» de ese día eran este error.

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


## 5c. Con la política de piernas (Loco-Split): `robot/tocar_bongo_politica.py`

**Por qué (2026-12-03):** en Regular el robot empezó a oscilar a 2 Hz (la pelvis 0,5° de pico a pico, sobre todo la
pierna derecha) y siguió después de apagarlo. Se cambió por la política de piernas del laboratorio, ya probada en el
.152: su paquete de simulación está en `~/Documents/g1_sim_goma_20261203_legs9500_brazos2bc/...` (fuera del repo: el
código y las políticas no son de este proyecto) y en el robot en `~/utec/g1_split_goma_20261203_legs9500_brazos2bc`.
Los dos son iguales (mismos `deploy.py`, políticas, pose de reposo y URDF; en `policies.py` solo cambia una ruta). En
el robot corre `./lanzar.sh brazos` = `deploy.py --arms none --arm_input`: la política mantiene al robot de pie y la
cintura y los brazos van a lo que se publique en `rt/arm_reference`. Quieto, el robot ya no oscila: la pelvis cabecea
0,13° de pico a pico (antes 0,52–0,56°) y las piernas 0,01°.

**Qué cambia respecto a `rt/arm_sdk`:**

| | Regular (`tocar_bongo.py`) | Política (`tocar_bongo_politica.py`) |
|---|---|---|
| Tópico | `rt/arm_sdk`, con el peso en `motor_cmd[29].q` | `rt/arm_reference`: `q` y `mode = 1` en los motores 12–28 |
| Par | el programa manda el de gravedad (Pinocchio) | ninguno: lo suma `deploy.py` |
| Ganancias | kp 80 (muñecas 40), del teleop | las del entrenamiento (kp 60 hombros, 40 codo, 20 muñecas; kd 1,5 / 1 / 0,5); `--kp` / `--kd` de 0,25 a 3 y de 0,2 a 4 veces; la cintura, siempre kp 200 |
| Frecuencia | 250 Hz | se publica a 100 Hz; `deploy.py` lee a 50 Hz y limita a 3 rad/s |
| Entrada y salida | el peso sube y baja en 2 s | `deploy.py` mezcla en 1 s desde su pose de reposo; se entra y se sale en esa pose |
| Si el programa se cae | (sin probar) | a los 0,25 s, `deploy.py` lleva los brazos a su reposo **en línea recta**: desde los parches, las manos pasan por ellos (2–13 mm). Aceptado (opción a, 2026-12-04): el programa siempre sale por los puntos de paso, también con Ctrl-C o si se corta el SSH |
| Comprobaciones | MAC, CheckMode, FSM 501, nadie en `rt/arm_sdk` | MAC; `deploy.py` corriendo con `--arm_input --arms none` y su registro en `Policies running`; `rt/lowcmd` a ~50 Hz; nadie en `rt/arm_reference`; brazos en el reposo; pelvis a menos de 8° |
| Parada | Damp con el mando | **select**: amortiguado y el robot cae al arnés |

### Simulación con la política: `sim/sim_politica.py`

Es su simulador (`sim_robot_mujoco.py` con el mismo `deploy.py` y las mismas políticas), sin cambiarlo y con lo mismo
que su `simular.sh`. La escena se arma desde su modelo del G1 (mismas masas y cinemática que el nuestro, muñeca 5010):
- las manos de goma chocan con el bongo (en su modelo son solo visuales);
- el bongo se pone donde se pidió respecto a la pelvis 2 s después de que el robot quede de pie, como en el robot (el
  bongo se mide con la cámara con el robot ya de pie con la política). Sin masa: el simulador suma todas las masas
  como peso del robot;
- escribe cada contacto de una mano con el bongo: duración, fuerza, dónde cayeron las puntas y **a qué velocidad
  llegaban**.

Necesita `torch`, que el `python3` del sistema no tiene: va en `~/venvs/g1sim` (mujoco 3.3.6, numpy 2.2.6, scipy
1.15.3, torch CPU, como su `requirements.txt`). Se hizo así, porque el sistema no tiene `ensurepip`:
`python3 -m venv --without-pip --system-site-packages ~/venvs/g1sim`, después `~/venvs/g1sim/bin/python -m pip install
-r <paquete>/requirements.txt` y `... install torch --index-url https://download.pytorch.org/whl/cpu`.

### El cuerpo se mueve: `modelo/cuerpo.py`

Con los brazos adelante la política lleva la pelvis **hacia atrás y la inclina**. En la simulación, con las manos en la
espera (bongo a 0,58 m), la pelvis va 62 mm hacia atrás, baja 4 mm y se inclina 5,3° más (de −2,3° a −7,6°); con el
plan de cuerpo quieto las puntas quedaban a 138 mm del parche (plan, 60) y 55 mm más cerca del robot. En reposo, además,
la pelvis está a 0,753 m y 2,3° hacia atrás (en Regular, 0,764 m y 2,4° hacia delante).

`cuerpo.py` calcula la pelvis con la cinemática de las piernas (del modelo de la política) y los pies quietos en el
suelo. Lo comprobé contra la simulación: en reposo, 0,6 mm y 0,2°; de reposo a espera, −61,9 mm y −5,31° (simulado,
−61,8 mm y −5,29°). Con eso:
- `plan_bongo.py --cuerpo cuerpo.json`: `cuerpo.json` trae dos posturas de los 29 motores, `reposo` (brazos en el
  reposo de la política, cuando se mide el bongo) y `trabajo` (manos en la espera). Las tareas y los caminos cerca del
  bongo se calculan con la de trabajo; la subida, con la de reposo. El inicio es la pose de reposo de la política;
- `cuerpo_politica.py` saca `cuerpo.json` del registro de `tocar_bongo_politica.py --etapa espera` (robot o
  simulación; el registro trae las piernas), o, antes de la primera espera en el robot, `--desde` el de la simulación
  `--reposo` el `bongo_medido.json` del robot;
- `colocacion.py --cuerpo`: el barrido de §4 con la postura de trabajo → `resultados/colocacion_politica.json`;
- `medir_bongo.py --politica` y `medir_manos.py`: la pelvis por las piernas también al medir con la cámara. Si no, en la
  espera la pelvis se habría supuesto 6 cm más adelante de donde está, y la calibración de las manos saldría con eso.

### Dónde va el bongo con la política

`colocacion.py --cuerpo` (con la postura de trabajo de la simulación a 0,58 m): factibles 190 de 828, por ejemplo con
30° de 0,34 a 0,56 m y con 35° de 0,36 a 0,58 m. Recomienda **0,44 m y 30°**, pero ese barrido no mira el camino de
entrada, y con el bongo tan cerca las manos chocan con los tambores al subir:
- la línea recta en las juntas del reposo al pecho abomba la mano hasta x = 0,24 m a la altura de los tambores, y el
  tambor grande empieza en x ≈ 0,21 m. Ahora la mano **sube en línea recta** (3 puntos de paso de IK, `subida` en el
  plan), separándose 3 cm del cuerpo para no rozar las caderas, hasta el pecho, que sube a 1,05 m;
- así, con 30° y con 35°, de **0,48 a 0,56 m** todo queda libre; a 0,44 m la subida roza el tambor grande (3–7 mm) y a
  0,40 m el pecho choca.

**Colocación elegida: 0,52 m y 33°** (desde el centro de la pelvis al eje del tubo del stand; unos 38 cm desde la
punta de los pies). Deja ±4 cm de distancia libres y mantiene la inclinación que ya tiene el bongo (33°): hay que
acercarlo unos 6 cm.

### Probado en la simulación con la política (0,52 m y 33°)

- **Espera:** dos iteraciones de plan → simulación → postura del cuerpo (`cuerpo_politica.py`). Con la última
  (`resultados/cuerpo_sim_politica.json`: la pelvis −67 mm y −5,7°), las puntas quedan a 64 mm del parche (plan 60) y a
  1–3 mm del centro. El seguimiento, a 3,3° como mucho.
- **Toques** (`--pausa 2`): derecha en el centro a 3 mm y en el borde a 84 mm (objetivo 85); izquierda a 3 y 67 mm
  (68). Apoyan con 1–2,5 N. Solo tocan los parches.
- **Golpes** (8, uno cada 2 s, `--lento 1.5 --max-error 0.35`):

  | Golpe | Velocidad al tocar | Fuerza | Dónde |
  |---|---|---|---|
  | bajada que frena (coseno, como `tocar_bongo.py`) | 0,15–0,26 m/s | 4–8 N | centro a 5–6 mm; borde 84 / 65 mm |
  | lo mismo con kp ×2, kd ×1,5 | 0,12–0,28 m/s | 4–10 N | parecido |
  | **bajada que acelera** (`s = τ²`, por defecto aquí) | **0,18–0,25 m/s en el centro, 0,30–0,32 en el borde** | 5–10 N | centro a 5–6 mm; borde 85 / 66–67 mm |
  | que acelera, kp ×2, kd ×1,5 | 0,21–0,30 m/s | 6–14 N | centro a 3–5 mm; borde 83–85 / 66 mm |
  | que acelera, `--lento 1 --tempo 1` | 0,19–0,38 m/s | 3–11 N | borde a 81–82 / 61 mm |

  El golpe con bajada de coseno frena al final: el parche está al 80 % del recorrido, donde la mano ya va a poco
  más de la mitad de su velocidad. Par máximo 8–10 N·m. El robot no se cae ni da pasos; durante todo, la pelvis va de
  −8,8° a +1,6° de pitch.
- **Identificación** (`--etapa identificar`, kp ×1, ×2, ×3): el brazo sigue la consigna con 40–80 ms de retraso y
  casi sin filtro (τ ≈ 0,01 s). Con `rt/arm_sdk`, el brazo real iba con ~0,1 s de retraso y τ 0,10–0,12 s. Falta
  medirlo en el robot.

### En el robot (2026-12-04): los 8 golpes suenan

Con `./lanzar.sh brazos` (`deploy.py --arms none --arm_input`). Con `./lanzar.sh` o solo `--arm_input` corre también
la red de brazos: ignora el kp / kd de `rt/arm_reference` y suma desfases, y `tocar_bongo_politica.py` no arranca.

- **Bongo medido** (`medir_bongo.py --politica`, captura p7): 0,513–0,514 m y 32,1–32,2°, 1,6 cm a la izquierda,
  giro 1,8°. La pelvis por las piernas y la IMU difieren ~1,2° de pitch; la corrección con el suelo sale de 3,5–4°.
- **La postura de reposo de la política no es siempre la misma:** después de mover los brazos la pelvis quedó
  13 mm más atrás (de −3,0° a −0,2° de IMU). Respecto a los pies (`cuerpo.py`), el bongo sigue donde estaba (1–4 mm
  entre medidas), así que antes de cada etapa se comprueba así.
- **Identificar** (en el pecho): retraso 0,11 s y τ 0,05–0,07 s con kp ×1 (0,04 con ×2, 0,03 con ×3); con
  `rt/arm_sdk` era τ 0,10–0,12 s. `sim_politica.py --latencia-ms 70` reproduce el retraso (0,11 s, τ 0,01–0,03).
  Con los brazos en el pecho la pelvis fue 55–61 mm atrás y 3,6–4,5° más inclinada (simulación: 48–53 mm, 4,8–5,1°).
- **Espera alta** (12 cm, `plan_bongo.py --alzada 0.12`, libre aunque el cuerpo no se incline): las manos a
  1–4 mm de lo planeado; la pelvis 72 mm atrás y a −8,5° (plan, con la simulación: −66 mm, −10°).
- **Toques, primera vez:** tocaron los cuatro, pero 12–13 mm (derecha) y 22–25 mm (izquierda) hacia el robot; el borde
  izquierdo en el aro (93 mm, radio 88). Con las manos a 6 cm la pelvis va 77–80 mm atrás y a −9°, más que a 12 cm,
  y la mano real queda ~(−5, −3, −10) mm del modelo con lo medido. Plan nuevo con ese cuerpo
  (`cuerpo_politica.py <registro de toques> --reposo bongo_medido.json`) y esa corrección
  (`correccion_manos.py --respecto modelo`, quitando el error de la cámara de cada captura).
- **Toques, segunda vez:** derecha a 3 mm del centro y a 81 mm en el borde (85); izquierda a 5 y 73 mm (68).
- **Golpes** (8, uno cada 2 s; bajada que acelera y 0,25 s de pausa después de cada cambio de punto):

  | | Sonaron | Velocidad máxima de las puntas al bajar | Par máximo |
  |---|---|---|---|
  | `--lento 1.5 --pasar 0.4` | 6 de 8 (no, uno en el borde de cada mano) | 0,28–0,43 m/s | 8 N·m |
  | `--lento 1 --pasar 0.6` | **8 de 8** | 0,32–0,61 m/s | 9 N·m |

  Los 8 tocan el parche en los dos casos. La velocidad al tocar no se puede sacar bien del registro: la altura del
  parche en el modelo tiene unos milímetros de error (en el centro, el modelo deja las puntas 0–7 mm por encima y
  sí tocaron). El brazo va hasta 35° detrás de la consigna de hace 0,1 s durante el golpe (por encima de 20°, 0,66 s en
  total, nunca 0,3 s seguidos): con golpes más rápidos podría saltar la vuelta por seguimiento.

### Ritmo en el robot (2026-12-04): 10 golpes alternados, uno cada 0,5 s

- **Etapa `ritmo`** (`tocar_bongo.py`, también con la política): `--golpes` golpes solo en los centros, alternando
  derecha (parche grande, primero) e izquierda, uno cada `--periodo` s. Cada golpe dura más que el periodo, así que
  se solapan: una mano baja mientras la otra sube. Antes del primero, 1 s quietos en la espera para que se asienten el
  brazo y el cuerpo. La consigna se limita a `--max-error` de la medida en cada brazo por separado (antes, los dos a
  la vez: el retraso de uno frenaba al otro).
- **Primer intento, con el golpe de antes:** se paró tras 2 golpes por seguimiento (el codo izquierdo 32° detrás de
  su consigna más de 0,3 s). Sonaron, pero flojos: −60 dBFS, cuando a mano llegan a −39 / −30. Con el brazo estirado
  hacia el bongo, bajar la mano 6 cm **sin girarla** pide ~42° de codo, ~25° de muñeca yaw y ~14° de hombro, y
  `deploy.py` limita cada junta de `rt/arm_reference` a 3 rad/s (`--arm_speed`): las puntas no pasan de ~0,25 m/s.
- **Golpe que gira** (`plan_bongo.py --golpe giro`, `colocacion.GOLPE`): la alzada es la postura con el menor
  movimiento de las juntas que sube las puntas 6 cm; la mano puede girar hasta 35°, y en el contacto la postura es la
  misma. El golpe pasa a ~10° de codo, ~13° de muñeca yaw y ~5° de hombro, y baja en 0,15 s (`--bajar 0.15`). En la
  simulación, con el retraso real: 9 de 10 golpes a 0,4–1,0 m/s y 23–32 N (con el golpe de antes, 0,16–0,27 m/s).
- **El cuerpo de esta sesión:** tras relanzar la política, el reposo cambió (piernas hasta 4°, IMU −1° en vez de
  −3°), y el bongo quedó a 0,549 m y 35,7°, girado −3°. Con las manos en la espera la pelvis fue −54 mm y −9,8°; el
  plan con el cuerpo de la sesión anterior suponía −81 mm y −7,1°, y las manos quedaron ~15 mm más altas. El plan
  del robot se hizo con el cuerpo medido en la espera de ese primer intento (`cuerpo_politica.py <registro> --reposo
  bongo_medido.json`).
- **En el robot, dos veces:** los 10 golpes, sin que saltara la vuelta (como mucho 22,6–22,9° detrás de la consigna
  de hace 0,1 s, nunca 0,3 s seguidos). Par máximo 9,7 N·m; la pelvis entre −60 y −67 mm y entre −8,3 y −10,2°, sin
  girar. El micrófono (`grabar_micro.sh`, ganancia 60) los registra todos, separados 0,48–0,51 s, a −30 / −35 dBFS:
  al tope del micrófono, como los golpes fuertes a mano.
- **Qué tambor sonó, por el micrófono:** `clasificar_golpes.py` descartaba los golpes a menos de 0,5 s del anterior
  y aquí detectaba 6–7 de 10. Ahora la separación mínima es 0,4 s (`--separacion`; de 0,35 a 0,45 las pruebas a mano
  de `--reproducir` dan lo mismo, y con 0,3 un golpe a mano sale doble), y salen los 10. Con las referencias de
  golpes a mano acierta 9/10 y 8/10, pero con confianza 0,50–0,58, casi al azar. Los golpes del robot llegan al tope
  del micrófono y suenan distinto.
- **Referencias tocadas por el robot** (2026-12-04, `--patron GGGGGGGGGG` y `PPPPPPPPPP` con `--periodo 1.0`: los
  mismos golpes que en el ritmo, cada mano uno por segundo): 10 y 10 golpes, a −30 / −39 dBFS. Antes, el bongo se
  movió (o se ajustó la rótula) a 0,519 m y 32,9°: se midió y se rehízo el plan, con el cuerpo de la espera del
  último ritmo. Con estas referencias, dejando uno fuera, 20/20; y en los dos ritmos alternados, grabados con el bongo
  a 0,549 m y 35,7°, 9/10 y 10/10 (confianza 0,51–0,69):
  ```bash
  python3 analisis/clasificar_golpes.py --hembra analisis/capturas/audio/<fecha>_robot_ref_grande_g60.wav \
      --macho analisis/capturas/audio/<fecha>_robot_ref_pequeno_g60.wav <ritmo>.wav --orden HMHMHMHMHM
  ```

### El borde de abajo en el robot (2026-12-04, tarde)

- **Sesión nueva:** el robot se reinició y se relanzó la política. El bongo quedó a 0,517 m y 33,6°, girado +1,8°
  (dos capturas: 6 mm y 0,6° entre ellas). Antes de golpear el borde (a 20 mm del aro) se midió el cuerpo y las manos
  con una espera sin tocar (`--etapa espera --quieto 15` y capturas de la cámara):
  - **Cuerpo:** con las manos en la espera, la pelvis 78 mm atrás y a −9,5°; el cuerpo transferido de la sesión
    anterior decía 67 mm. El plan se hace con el medido.
  - **Manos:** sobre el parche (dos capturas, 1–2 mm entre ellas), las puntas de la derecha a −0,6 mm hacia el robot
    y +6 a lo ancho del objetivo, y las de la izquierda a +9,4 y −5,8 mm. Eso se suma, en el plano de cada parche, a
    la corrección de las manos: `resultados/correccion_manos_politica_tarde.json`. La altura no se pudo medir en la
    espera: los brazos tapan el suelo y la corrección de la cámara cambia de una captura a otra (de 3° a 7°).
  - **Cada captura tarda ~7 s:** con 8 s de espera la segunda salió con los brazos ya volviendo. Con 15 s caben dos.
- **Ritmo en el borde** (`--punto borde`; las manos van de la espera a las alzadas del borde y, al acabar, vuelven por
  la espera). En la simulación, los 10 golpes a 80–88 mm del centro (objetivo 85) en el grande y a 71 (68) en el
  pequeño, a 0,9–1,1 m/s y sin tocar el aro. **En el robot, los 10 suenan**: separados 0,49–0,51 s, a −33 / −42 dBFS
  (de media −35; en el centro, −31). Según el modelo, las puntas cruzan el parche a 68–74 mm del centro en el grande
  (objetivo 85) y a 62–63 mm en el pequeño (objetivo 68): a 25–37 mm del aro. Como mucho, 16,6° detrás de la
  consigna. Con las referencias del centro, el micrófono acierta el tambor en 9/10, con confianza 0,51–0,60: para el
  borde harían falta sus propias referencias.
- **1 cm más abajo** (`plan_bongo.py --borde 0.010 0.012`: el centro de las puntas a 10 mm del aro en el grande y a
  12 en el pequeño; con 10 en el pequeño las 4 puntas no caben dentro del parche). En la simulación, los 10 golpes a
  88–98 mm del centro en el grande y 78–81 en el pequeño, sin tocar el aro. **En el robot, los 10 golpes**, ~1 cm más
  abajo que antes: según el modelo, a 77–81 mm del centro en el grande (24–28 mm del aro) y a 70–71 en el pequeño
  (17–18 mm del aro); como mucho 16° detrás de la consigna. El micrófono los registra todos, a −32 / −42 dBFS. Con
  las referencias del centro acierta el tambor solo en 7/10: cuanto más cerca del aro, más distinto suena.
- **Referencias del borde** (con ese plan: `--punto borde --patron GGGGGGGGGG --periodo 1.0`, y `PPPPPPPPPP`): 10 y 10
  golpes, a −36 / −43 dBFS; dejando uno fuera, 20/20. Con ellas, los dos ritmos del borde salen 10/10 y 10/10
  (confianza 0,59–0,73), pero los del centro 5/10, al azar: cada juego de referencias sirve solo donde se tocó.
- **Las cuatro referencias a la vez** (`clasificar_golpes.py` con `--hembra` y `--macho` repetidos; cada referencia
  tiene su promedio y se dice a cuál se parece cada golpe): en los cuatro ritmos, el tambor en 39/40 (falla el primer
  golpe de un ritmo del centro) y el sitio, centro o borde, en 40/40; dejando uno fuera, 40/40.
  ```bash
  A=analisis/capturas/audio
  python3 analisis/clasificar_golpes.py --hembra $A/20261204_133518_robot_ref_grande_g60.wav \
      --hembra $A/20261204_160607_robot_ref_borde_grande_g60.wav --macho $A/20261204_133605_robot_ref_pequeno_g60.wav \
      --macho $A/20261204_160655_robot_ref_borde_pequeno_g60.wav <grabacion>.wav --orden HMHMHMHMHM
  ```

### Tocar una partitura (2026-12-04, en la simulación)

- **`--partitura` JSON** (etapa `ritmo`, `--desde` / `--hasta` en s de la partitura): los golpes de
  `robots.unitree_g1_bongo` (`time_s`: cuando debe sonar; `hand` RIGHT / LEFT; `action` HEMBRA / MACHO; `velocity`,
  que aún no se usa). Cada mano toca solo su tambor. Como todos los golpes tardan lo mismo en llegar, se respetan los
  intervalos. La partitura de prueba (`~/Documents/G1 Bongos/Am_blancas_simple_119bpm.json`, «Los peces en el río», no
  está en el repo): 251 golpes alternados, grande y pequeño, cada 0,504 s (119 bpm) durante 126 s; dos intensidades
  (estrofas 0,76 / 0,64 y estribillos 0,95 / 0,80). Su WAV coincide con el JSON (cada golpe a menos de 0,4 ms).
- **El sonido del WAV frente al robot** (micrófono del bongo, ganancia 60):

  | | WAV grande / pequeño | Robot, centro | Robot, borde |
  |---|---|---|---|
  | Frecuencia más fuerte | 251 / 421 Hz | 305 / 358 Hz | 767 / 688 Hz |
  | Hasta caer 20 dB | 369 / 190 ms | 44 / 32 ms | 66 / 76 ms |

  El espectro del WAV se parece más a los golpes del robot en el centro que en el borde. Los golpes del robot se
  apagan antes porque la mano se queda en el parche, y los dos tambores reales suenan más parecidos entre sí que en el
  WAV (en el WAV, el pequeño ~1,7 veces más agudo).
- **Golpe abierto** (`--abajo 0 --subida rebote`: la consigna no se queda abajo y la subida empieza deprisa). En la
  simulación, 10 golpes de la partitura con `--pasar 0.6 --bajar 0.15`: el contacto dura 34–72 ms (mediana 57), en vez
  de 152–164. Con menos `--pasar` (0,45, 0,3, 0,15), una de las dos manos deja de llegar, y con `--subir 0.2` o
  `--bajar 0.12` se pierden golpes.
- **La canción entera en la simulación** (golpe abierto, en los centros): llegan los 251 golpes, alternando, separados
  0,48–0,53 s; respecto a la partitura, dispersión de 7 ms y como mucho 19 ms, sin deriva en los 126 s; entre las dos
  manos, 2 ms. Contacto de 14–98 ms, 0,46–1,15 m/s, como mucho 18,9° detrás de la consigna.
- **Giro del cuerpo:** en la simulación la pelvis giró poco a poco hasta 11° (los pies del modelo, cuatro esferas sin
  fricción de giro, resbalan con los golpes; `deploy.py` solo mantiene el rumbo caminando), y los golpes acabaron hasta
  7–8 cm desplazados a lo ancho. Girar la cintura en contra (`--compensar-giro`) mantuvo el torso, pero la pelvis giró
  el doble (20°): no está por defecto. Ahora el registro guarda el giro de la pelvis y, si pasa de 20°, se vuelve. En
  el robot, en 10 golpes, giró 0,2–0,4°; en una canción entera aún no se ha medido.

- **La intro en el robot** (20 golpes, golpe abierto, en los centros; 2026-12-04): los 20 suenan y el micrófono acierta
  el tambor en los 20 (con las cuatro referencias, todos «centro»). Respecto a la partitura, dispersión de 4,6 ms y
  como mucho 12,9 ms; la derecha suena ~7 ms más tarde que la izquierda. La pelvis giró 0,1°. Pero resuena igual que
  con el golpe de antes: cae 20 dB en 32–39 ms (en el WAV, 190–369 ms). Los golpes a mano (las manos de goma, a mano)
  caen 20 dB en 73–152 ms, y los del robot en el borde en 60–76 ms: en este bongo, el centro suena apagado aunque la mano
  rebote. En la simulación, el golpe abierto en el borde: los 20, contacto de 72–90 ms.
- **La intro en el borde de abajo** (golpe abierto, `--punto borde`): antes, el bongo había quedado ~7 mm más lejos y
  ~1,5° más inclinado (dos capturas; quizá lo movieron los golpes), y se rehízo el plan con esa medida y el cuerpo de
  la última espera. Suenan los 20 (tambor 20/20; sitio «borde» en 18), con dispersión de 4,2 ms respecto a la
  partitura; la pelvis giró 0,3°. Caen 20 dB en 58–59 ms: como en el borde con el golpe de antes (55–61 ms) y más que
  en el centro (32–39 ms), pero lejos del WAV (190–369 ms) y de los golpes a mano (73–152 ms). El golpe abierto no
  alarga el sonido en el robot; lo que cambia es dónde se golpea.
- **La cámara a veces no da el acelerómetro** (`acel_camara` nan): `medir_bongo.py` ya no falla, solo lo comparaba.
- **Dónde golpear para que resuene** (intros de 20 golpes, golpe abierto; el bongo, medido otra vez, a 0,525 m y 33,7°):

  | Las puntas, desde el aro (según el modelo) | Grande: cae 20 dB en | Pequeño: cae 20 dB en |
  |---|---|---|
  | en el centro | 32 ms | 39 ms |
  | ~24–28 / 17–18 mm (`--borde 0.010 0.012`) | 58 ms | 59 ms |
  | **A:** ~22–26 / 27–31 mm (`--borde 0.010 0.020`) | **80 ms** | 54 ms |
  | **B:** ~34–39 / 45–47 mm (`--borde 0.025 0.034`) | 80 ms | 37 ms |

  El grande resuena más de 22 a 39 mm del aro; el pequeño, de 17 a 31 mm (a 45 mm ya suena como en el centro). El
  plan del robot es A. El espectro no se parece más al WAV en ningún sitio: para su resonancia haría falta afinar.
- **La intensidad** (`--dinamica`: cada golpe baja en `--bajar` / `velocity`, y su consigna empieza antes para que
  suene a su tiempo). En la simulación, la velocidad al tocar sale proporcional a `velocity` (0,63–0,92 m/s). En el
  robot, en la estrofa 1 y el estribillo 1 (64 golpes): suenan los 64, dispersión de 4,2 ms respecto a la partitura,
  y en el estribillo el grande suena +2,8 dB y el pequeño +2,2 dB (en el WAV, +1,9 dB los dos). Con
  `--dinamica-exp 2` (bajada / `velocity`²) la diferencia sube a +10–11 dB y los golpes suaves quedan casi sin oírse.
  El micrófono acierta el tambor en 57 de 64: fallan golpes suaves del pequeño (las referencias son de golpes fuertes).
- **Temperatura:** en esos 64 golpes el hombro izquierdo pasó de 60 a 69 °C (y bajó a 61 °C en ~1,5 min). Ahora, si un
  motor de los brazos pasa de `--temp-max` (75 °C por defecto), los brazos vuelven, y al acabar se escribe la
  temperatura máxima. Tras reiniciar el robot, una espera sin golpes leyó 72 °C en el mismo hombro, que no estaba
  caliente al tacto, y la canción entera después, 63 °C: la lectura no parece fiable.
- **La canción entera en el robot** (2026-12-04, noche; tras reiniciar: bongo a 0,520 m y 33,1°, 1,75 cm a la
  izquierda; cuerpo y manos medidos en una espera con dos capturas, `resultados/correccion_manos_politica_noche.json`;
  sitio A, golpe abierto, `--dinamica`, `--temp-max 90`): **suenan los 251 golpes**, en su sitio respecto a la
  partitura con dispersión de 5,3 ms (como mucho 11,8 ms) y sin deriva en los 126 s; el micrófono acierta el tambor en
  250 de 251. Los estribillos suenan +4,1 dB (grande) y +5,3 dB (pequeño) más que las estrofas (en el WAV, +1,9), y el
  grande 0,7 dB menos que el pequeño (en el WAV, 1,7 más). Caen 20 dB en 61–96 ms (en el WAV, 190–369). La pelvis giró
  como mucho 1,7°; como mucho 18,5° detrás de la consigna.

```bash
# en el PC2, con la partitura copiada al lado:
~/utec/teleoperacion/env_tv/bin/python tocar_bongo_politica.py --robot --etapa ritmo --plan plan_politica.json \
    --partitura Am_blancas_simple_119bpm.json --hasta 9.6 --lento 1 --max-error 0.35 --bajar 0.15 --pasar 0.6 \
    --abajo 0 --subida rebote --punto borde --dinamica        # la intro (20 golpes), en el sitio A, con intensidad
# la cancion entera: sin --hasta (y --temp-max 90 si la lectura de temperatura vuelve a dar valores altos)
```

**Todo junto, desde la laptop: `./tocar_cancion.sh`.** Después de encender el robot y dejarlo de pie con la política
(`./lanzar.sh brazos`, start, grúa, A, cuerda floja): copia el programa y la partitura al PC2 y hace sus
comprobaciones; mide el bongo con dos capturas (y avisa si no coinciden); hace la espera sin tocar con dos capturas
para medir el cuerpo y las manos de esa sesión; calcula el plan, lo copia y toca la partitura grabando el micrófono;
al final dice cuántos golpes sonaron y en qué tambor. Pide [Enter] antes de cada movimiento; con Ctrl-C el programa
del PC2 vuelve con los brazos por su camino.
```bash
cd ~/Documents/g1_utec/g1_play/g1_bongo
./tocar_cancion.sh                    # todo (unos 6 min)
./tocar_cancion.sh --hasta 9.6        # solo la intro
./tocar_cancion.sh --sin-espera       # sin la espera: mas rapido, las manos pueden quedar 1-1,5 cm desviadas
./tocar_cancion.sh --solo-preparar    # mide y deja el plan en el PC2, sin mover el robot (con --sin-espera)
```

### Política nueva: `g1_split_bongo152_20261204_legsimp10000` (2026-12-10)

Las piernas del paquete de la pandereta (`g1_split_pandereta_20261204_legsimp10000`, del .151): ajuste fino contra los
picos de fuerza (`legs_impacto`, model_10000) y un `deploy.py` que lee `rt/arm_reference` sin la cola del SDK (en el
.151 la cola atrasaba ~100 ms la entrada de brazos), con `--arm_speed` hasta 12 rad/s (por defecto 3), `--state_hold`,
`--tilt_arms` y el mando del G1. La copia para el .152 (fuera del repo: `~/Documents/G1 Bongos/` y, en el robot,
`~/utec/g1_split_bongo152_20261204_legsimp10000`, junto a la de antes):
- `comun.sh` comprueba 192.168.0.152; `./lanzar.sh brazos` = `--arms none --arm_input --palm_mass 0 0` (el del .151
  pasaba `0 0.4`: la pandereta en la mano derecha);
- `data/pose_reposo.json` = la del .152 (hombros roll ±7,5°, muñecas en 0; la del .151 tiene la muñeca derecha a −90°);
- sin los scripts de la pandereta.

El mando: al lanzar queda en cero par; **L2+B 3 s** → amortiguado → **L2+arriba** pose de inicio → bajar la grúa →
**R2+A** política; **L2+B** o select: amortiguado y salir.

`tocar_bongo_politica.py` busca el registro de `deploy.py` en la carpeta del que corre (vale con los dos paquetes) y no
arranca si `--palm_mass` no es `0 0`. Simulación: `~/Documents/G1 Bongos/sim_bongo152_legsimp10000` (el simulador del
paquete viejo con el `deploy.py`, las piernas y la pose nuevos; su arranque automático pulsa los botones nuevos):
```bash
~/venvs/g1sim/bin/python sim/sim_politica.py --politica "$HOME/Documents/G1 Bongos/sim_bongo152_legsimp10000" \
    --latencia-ms 20 --deploy-args="--sin_voz" --medido analisis/resultados/bongo_medido.json
```
**Retrasos (2026-12-10).** Nuestras medidas del brazo estaban atrasadas por nuestro propio programa: el manejador de
`rt/lowstate` (500 Hz) convertía cada mensaje en Python y atrasaba el hilo de DDS, así que `rt/lowstate` y `rt/lowcmd`
llegaban tarde (`rt/lowcmd` ~200 ms; se contaban 20-34 de sus 50/s). Ahora `tocar_bongo(_politica).py` solo guarda el
mensaje y lo convierte al pedirlo, y sus suscriptores van sin la cola del SDK. El registro lleva además lo que manda
`deploy.py` (`cmd_<junta>`), e `identificar_brazo.py` separa los tramos. Con la política nueva, en el robot:

| | Consigna → `deploy.py` | `deploy.py` → motor | Total (ajuste) |
|---|---|---|---|
| Robot (.152) | 110-120 ms | 0-30 ms (muñecas 50-110) | 0,13-0,16 s |
| Simulación, `--latencia-ms 20` | 22 ms | 50 ms | 0,05-0,08 s |
| Simulación, además `tocar_bongo_politica.py --retraso-sim 90` | 112 ms | 50-58 ms | 0,14-0,17 s |

En el robot, `deploy.py` aplica la consigna ~90 ms más tarde que en la simulación (el mismo código): la CPU del PC2
(sin investigar; su registro `.npz` solo se guarda al pararlo). `--latencia-ms` del simulador retrasa también las
piernas (con 90 ms el robot se cae), por eso el retraso de los brazos va en `--retraso-sim` (por defecto 0; 80-90 para
parecerse al robot).

### El aplauso al terminar (opcional, `--aplauso`, 2026-12-14)

```bash
./version.sh tocar simple --aplauso          # también con extendida y con todo
```
El gesto es la acción `clap` de Unitree (id 17), grabada en el .152 en control normal con `robot/grabar_gesto.py`
(solo lee) mientras `robot/gesto_sdk.py` la lanzaba. No hay política nueva: son otras posturas por `rt/arm_reference`.
`analisis/aplauso.py` deja en `robot/gesto_aplauso.json` solo las 3 palmadas (1,3 s), con ajustes constantes en las 7
juntas de cada brazo para que en cada palmada las palmas queden paralelas y centradas, una sobre otra, con 6 mm de
hueco. Tras el último golpe los brazos van directo desde las alzadas a la primera palmada, en un arco de 2,5 s sin
paradas (sin echar los hombros atrás), aplauden, van a `pecho` y siguen la vuelta de siempre.

**En el robot (2026-12-14), con la simple hasta 9,6 s: 20/20 golpes y las manos centradas una sobre otra** (medido: 3 mm
de desfase en el plano de la palma, 5° entre palmas), sin rozar el bongo; del último golpe a la primera palmada, 3,6 s.
Dos versiones anteriores se vieron abierta y lenta (hombros separados, entrada por `paso` y `pecho`) y desalineada
(65 mm en el plano de la palma). La canción entera y la extendida con `--aplauso`, sin probar.

### El martillo (partitura «extendida»): geometría (2026-12-07, análisis)

La partitura `Am_blancas_extendida_119bpm.json` es un martillo de bongó: 501 golpes, uno cada 0,252 s alternando las
manos (cada mano cada 0,504 s), y en cada compás de 8: las dos manos en el pequeño (abierto y 5 suaves) y las dos en el
grande (abiertos) en los golpes 7 y 8. En el WAV: grande abierto a 251 Hz con resonancia larga, pequeño abierto a 423
Hz (cae 20 dB en ~225 ms) y pequeño suave ~4 dB más bajo (cae en ~100 ms).

`analisis/martillo.py` (con `colocacion.mano()` y `colocacion.tarea(..., tambor=, rt=)`: cualquier mano en cualquier
punto de cualquier parche):
- **Alcance:** cada mano llega a todo su tambor; al del otro lado, solo a la mitad del puente (la derecha en el
  pequeño con t de +15 a +60 mm; la izquierda en el grande con t de −30 a −60).
- **Compartir parche, quietas:** las dos manos en lados opuestos quedan a 41–46 mm en el pequeño y a 47–52 mm en el
  grande.
- **Un compás, moviéndose** (golpe abierto: bajar 0,15 s, subir 0,30): **las manos se cruzan** al volver del grande al
  pequeño (la derecha tiene que pasar sobre la izquierda, que está tocando el grande, y luego al revés), con −35 a −44
  mm de penetración, también pasando por puntos de paso 12 cm más altos. A 0,252 s entre golpes las manos tienen que
  alternarse, así que con este patrón el cruce no se evita con otro reparto de manos.
- **Sin cruces, cambiando un golpe por compás (el «martillo adaptado», elegido):** la izquierda siempre en el pequeño
  (mitad de fuera), y la derecha en el pequeño (mitad del puente) y en el grande (mitad del puente, un salto de 11–15°);
  el golpe 8 (izquierda, grande) pasa a ser en el pequeño. En cinemática no choca nada y las manos quedan a 19–22 mm como
  poco (con `pasar` 0,6 las puntas pasan unos mm por el casco del pequeño solo por debajo del parche: en la simulación
  dinámica no lo tocan).

### El martillo adaptado en la simulación con la política (2026-12-07)

`tocar_bongo_politica.py --etapa ritmo --partitura ... --martillo`: cada golpe con su mano, su tambor (con el remapeo
del plan), su tipo (`SUAVE`: la mano se queda 50 ms abajo) y su intensidad (`--dinamica`). La mano que cambia de tambor
viaja durante la subida, estirada hasta 0,35 s (si no, el torso gira y la otra mano se desvía), y `--estirar 2` toca la
partitura a la mitad de tempo con los mismos golpes. Con el retraso del brazo del robot (`--latencia-ms 70`) y el límite
de 3 rad/s de `deploy.py` (sin tocarlo):

| Martillo adaptado, simulación | Resultado |
|---|---|
| Golpes en su tambor (canción entera, 501) | **501 / 501** (solo los parches) |
| Respecto a la partitura | dispersión **5,4 ms**, como mucho 15 ms, sin retraso acumulado |
| Distancia mínima entre las manos | **14 mm** |
| Velocidad al tocar | 0,67–0,92 m/s, 22–36 N |
| Giro de la pelvis | como mucho 2,8° |
| Error de seguimiento | como mucho 24° (no salta la vuelta automática) |

Cómo se llegó, y lo que hace cada paso:
1. `analisis/martillo.py --plan plan.json --salida-plan plan_martillo.json`: el plan del martillo adaptado (posturas de
   cada mano en cada tambor, el remapeo del golpe 8).
2. Tocarlo en la simulación (`sim/sim_politica.py --log sim.csv --latencia-ms 70`) y
   `analisis/martillo_corregir.py --sim sim.csv --partitura ...`: mide dónde tocan las puntas en cada golpe y
   1. a las posiciones del compás que caen a más de 10 mm de las demás de esa mano les da su propia postura
      (`izq_pequeno@6`: el golpe 6 de la izquierda caía 17 mm hacia el aro mientras la derecha salía hacia el grande);
   2. guarda el desfase de tiempo de cada posición del compás, que el reproductor adelanta o atrasa (de 11 a 5 ms de
      dispersión).
3. `--alzada-lateral 15`: en el pequeño, las dos manos se acercan en el aire (puntas a 30–60 mm del parche), no al
   tocar. Las alzadas, 15 mm hacia el lado de cada mano, dejan las manos a 14 mm como poco (antes 5–10). Con 25 mm quedan
   a 17 mm, pero la derecha cae a 85–90 mm del centro del pequeño, en el aro. Solo con la izquierda, a 9 mm.

El plan resultante (con el cuerpo de la simulación) es `analisis/resultados/plan_martillo_sim.json`.

### El martillo adaptado en el robot (2026-12-08)

Cómo se prepara (después de `./tocar_cancion.sh --solo-preparar`, que mide el bongo, hace la espera normal y deja
`plan_politica.json`; con el bongo cerca, `plan_bongo.py --borde 0.020 0.020` si el borde a 10 mm no sale):
1. `martillo.py --cuerpo C --manos M --plan plan_politica.json --salida-plan p.json --puntos 40,45 60,-45 20,-60` y
   `martillo_corregir.py --plan p.json --cuerpo C --manos M --alzada-lateral 5 15` (la derecha 5 mm hacia el puente, la
   izquierda 15 hacia fuera; los desfases de tiempo, de `plan_martillo_sim.json`) -> `plan_martillo.json`.
2. **Espera del martillo** (`tocar_bongo_politica.py ... --martillo --solo-alzadas 15`, sin golpear) con dos capturas:
   `cuerpo_politica.py <registro> --fase alzadas` (con las dos manos sobre el pequeño el cuerpo se inclina distinto que en
   la espera normal: con el cuerpo de la espera normal las manos quedaron 25-40 mm bajas) y `medir_manos.py` +
   `correccion_manos.py --respecto modelo`; el plan otra vez con ese cuerpo y esas manos (C y M).
3. Por partes, grabando: `--estirar 2`, `1.5` y `1`; después de cada una, `martillo_corregir.py --registro <registro del
   robot> --estirar E` dice dónde cruzan las puntas el parche (juntas medidas, pelvis desde las piernas) y corrige: las
   posiciones del compás que se desvían (`--umbral 9`) y la mano que se abre (`--centrar --centrar-lados izq
   --centrar-max 8`); a tempo real, también los desfases.

**La colocación del bongo importa mucho:** a 0,51 m con el bongo 2 cm a la izquierda, la derecha en el pequeño se abría
hacia el puente al ir más rápido (76-86 mm del centro) aunque se apuntara más adentro; a 0,539 m la derecha solo
llegaba a 5 puntos del pequeño y las manos compartiéndolo quedaban a 14 mm; **a 0,497 m y centrado (−0,2 cm, giro
−2,2°)**, a 41-47 mm, y:

| Martillo, bongo a 0,497 m centrado | Derecha en el pequeño | Izquierda en el pequeño | Golpes en el audio | Manos (modelo) |
|---|---|---|---|---|
| `--estirar 2`, 2 compases | 59–62 mm del centro | 55–69 | 17 / 17 | ≥ 25 mm |
| `--estirar 1.5` (izquierda corregida) | 65–69 | 71–78 | 17 / 17 | ≥ 18 mm |
| Tempo real, 4 compases | 65–77 | 80–82; golpe 6 a 95 (aro) | 26 / 33 | ≥ 17 mm |
| Tempo real, corregido | 69–77 | 66–79 | 31 / 33 | ≥ 13 mm |

(El parche pequeño mide 88 mm de radio; las manos reales quedan ~10 mm más separadas que en el modelo, por lo que mide la
cámara.) A tempo real: error de seguimiento ≤ 27°, par ≤ 9,6 N m, el cuerpo gira < 1°. Los golpes que no salen en el
audio son suaves (velocity 0,48). El micrófono no distingue bien el tambor en el martillo (referencias de cada mano en
su tambor; aquí la derecha toca el pequeño).

Así se toca ahora (en el PC2, con la política activa en `./lanzar.sh brazos`). `plan_politica.json` es el del golpe
que gira para el bongo a 0,517 m y 33,6°, con el cuerpo y las manos medidos en la espera de la tarde, y el borde a
10 / 12 mm del aro (`--borde 0.010 0.012`). Con él se probó el ritmo en el borde; el ritmo en el centro se probó con
los planes anteriores (0,549 m), y la etapa `golpes` (centro y borde en la misma secuencia) no se ha probado con el
golpe que gira:
```bash
~/utec/teleoperacion/env_tv/bin/python tocar_bongo_politica.py --robot --etapa ritmo --plan plan_politica.json \
    --lento 1 --golpes 10 --periodo 0.5 --max-error 0.35 --pasar 0.6 --bajar 0.15          # en el centro
# en el borde de abajo: --punto borde
# una sola mano (referencias): --patron GGGGGGGGGG --periodo 1.0   (o PPPPPPPPPP)
```

```bash
cd ~/Documents/g1_utec/g1_play/g1_bongo
~/venvs/g1sim/bin/python sim/sim_politica.py --distancia 0.52 --inclinacion 33        # terminal 1 (o --medido ...)
python3 analisis/plan_bongo.py --colocacion 0.52 33 --cuerpo analisis/resultados/cuerpo_sim_politica.json \
        --salida analisis/resultados/plan_politica_sim.json
python3 robot/tocar_bongo_politica.py --etapa espera --plan analisis/resultados/plan_politica_sim.json   # terminal 2
python3 analisis/cuerpo_politica.py robot/logs/tocar_bongo_politica_espera_<fecha>.csv --sim sim.csv --salida c.json
python3 analisis/colocacion.py --cuerpo analisis/resultados/cuerpo_sim_politica.json    # el barrido (~23 min)
```
En el PC2, con la política activa: `~/utec/teleoperacion/env_tv/bin/python tocar_bongo_politica.py --robot --etapa
espera --plan plan_politica.json` (con `tocar_bongo.py`, `g1.py` y el plan al lado; `--comprobar`: solo las
comprobaciones).

### El martillo con cada mano en su tambor (2026-12-10, la canción entera en el robot)

Con la política nueva y el stand inclinado ~16° (el teléfono marcaba 17–18°) a ~0,45 m, la **opción B**
(`martillo.py --variante b`: la derecha da también los golpes 3 y 5 en el grande) no salió: el golpe 1 de la derecha,
que llega del grande con un salto de 26–28° de hombro (a 32° de inclinación eran ~14°), entraba al pequeño de lado
(0,35–0,49 m/s) y no sonaba en 4 de 5 compases, también con `--cambio-margen 0.10` (la consigna llega a la alzada
nueva 0,10 s antes de bajar). La simulación no lo reproduce: su brazo sigue mejor la consigna.

**Elegido por el usuario: cada mano en su tambor** (`--variante propio`): la derecha siempre en el grande y la izquierda
siempre en el pequeño (4 y 4 por compás; la partitura pide 6 en el pequeño y 2 en el grande), en el punto con las
puntas más centradas; el plan, con el cuerpo y las manos de la espera normal:
```bash
python3 analisis/martillo.py --variante propio --cuerpo C --manos M --plan analisis/resultados/plan_politica.json \
    --salida-plan analisis/resultados/plan_martillo.json      # sin saltos; martillo_corregir.py no hace falta
# en el PC2:
~/utec/teleoperacion/env_tv/bin/python tocar_bongo_politica.py --robot --etapa ritmo --plan plan_martillo.json \
    --partitura Am_blancas_extendida_119bpm.json --martillo --dinamica --dinamica-exp 0.5 --lento 1 \
    --max-error 0.35 --bajar 0.15 --subir 0.2 --pasar 0.6 --abajo 0 --subida rebote --descanso 0 --temp-max 90
```
`martillo.py` marca un choque con `tambor_grande` durante el `--pasar`: es la consigna atravesando el parche y
entrando en el cilindro macizo del modelo (en el contacto, la mano queda a 10–13 mm del casco).

| Cada mano en su tambor, en el robot | Golpes en el audio | Ritmo (dispersión) | Puntas más lejanas (grande / pequeño) | Error de seguimiento |
|---|---|---|---|---|
| 4 compases | 33 / 33 | 10,1 ms (derecha −8, izquierda +8) | 52 / 53 mm | 7,8° |
| 16 compases, desfase corregido con el audio | 129 / 129 | 5,1 ms | 51 / 59 mm | 7,7° |
| La canción entera (501 golpes), con `--compensar-giro` | 501 / 501 | 5,6 ms; deriva −13 ms en 126 s | 72 / 52 mm | 7,9° |
| La canción entera, sin `--compensar-giro` | 501 / 501 | 5,6 ms; deriva −13 ms | 54 / 52 mm | 7,7° |

(Bordes útiles: 99 mm en el grande, 82 en el pequeño.) El desfase de cada posición del compás sale del audio
(`desfase_ms` del plan: lo que llega tarde, que se adelanta), centrado en cero. El bongo no se movió respecto al robot
(±2 mm, 0,1°); los brazos llegaron a 75 °C. El micrófono duda en algunos golpes fuertes de la izquierda (confianza
0,50–0,55), que el registro confirma en el pequeño.

**`--compensar-giro` no conviene en el robot:** en la primera canción, la IMU marcó que la pelvis giraba en línea
recta hasta +2,9°; la cintura giró −2,3° para compensarlo y las dos manos se fueron ~15 mm hacia la derecha del robot
(de t +21 a +36 en el grande). Ni la cinemática de las piernas (+0,02–0,06°, sin tendencia) ni la cámara (el bongo
igual respecto al robot antes y después) vieron ese giro: probablemente deriva de la IMU. Sin compensación, la IMU
marcó −0,6° como mucho, la cintura se quedó en 0 y cada mano cayó en el mismo sitio toda la canción (±1 mm entre
cuartos).

### El martillo con los abiertos en el borde y los suaves en el centro (2026-12-10, la canción entera)

En este bongo el centro suena apagado: en la canción en el centro, cada golpe caía 20 dB en 22 ms (grande) y 28 ms
(pequeño). **Todo en el borde** (`martillo.py --variante propio --punto borde`, las posturas «borde» de
`plan_bongo.py --borde 0.030 0.030 --dedos-borde -172 172`) resuena más (38 / 43 ms) pero suena más bajo. Hizo falta:
- **el cuerpo con el que golpea en el borde:** al golpear cerca del borde el robot se inclina 2,8° más hacia atrás
  (pitch de la pelvis −7,3° frente a −4,5° en la espera; quieto en las alzadas del borde, no). Con el cuerpo de la
  espera, el contacto planeado quedaba 13 mm por encima del parche y 27 de 33 golpes sonaban flojos. El cuerpo, la
  media de piernas y cintura durante los golpes de una prueba;
- **las manos medidas en la postura del borde** (`--solo-alzadas` con dos capturas): con los brazos más recogidos, las
  manos reales quedan 11–14 mm más altas que con la corrección del centro. Las capturas ahí son más ruidosas (en una,
  el ajuste de la izquierda falló por 45 mm);
- **los dedos hacia el centro del parche** (`--dedos-borde`): con el cuerpo del robot salían girados ~35° y las
  puntas escalonadas (el índice a 6 mm del aro).

**Los abiertos en el borde y los suaves en el centro, como la partitura** (`--punto mixto`): los golpes 1 y 7 de la
derecha y 8 de la izquierda con las posturas del borde de `--plan-borde`; los demás, en el centro. Las dos familias de
posturas tienen que ser la misma: con el cuerpo de la espera y el del borde, el brazo salía con configuraciones
distintas y el paso del centro al borde pedía 55–69° en una articulación; con el cuerpo de los golpes en el borde para
los dos planes, 18–26° (hombro y codo). Al principio los abiertos sonaban 3–7 dB más bajos que los suaves: la alzada
del borde a 9 cm (`plan_bongo.py --alzada 0.09`) y los suaves más lentos (`--bajar 0.115 --dinamica-exp 1.0`: 0,24 s
frente a 0,15–0,16 de los abiertos; con los 0,05 s abajo de los suaves y la subida, 0,49 s de los 0,50 de cada mano),
más el desfase de cada golpe del compás medido en el audio:
```bash
python3 analisis/plan_bongo.py --golpe giro --borde 0.030 0.030 --dedos-borde -172 172 --cuerpo CUERPO_BORDE \
    --manos MANOS_CENTRO --salida plan_base.json                       # la ida, la vuelta y los suaves
python3 analisis/plan_bongo.py --golpe giro --borde 0.030 0.030 --dedos-borde -172 172 --alzada 0.09 \
    --cuerpo CUERPO_BORDE --manos MANOS_BORDE --salida plan_borde.json # los abiertos
python3 analisis/martillo.py --variante propio --punto mixto --cuerpo CUERPO_BORDE --manos MANOS_CENTRO \
    --plan plan_base.json --plan-borde plan_borde.json --salida-plan analisis/resultados/plan_martillo.json
# en el PC2, como el martillo de cada mano en su tambor, con --dinamica-exp 1.0 --bajar 0.115
```

| Martillo en el robot | Golpes | Ritmo | Grande: abiertos / suaves | Pequeño: abierto / suaves |
|---|---|---|---|---|
| Todo en el centro, 4 compases | 33 / 33 | 10,1 ms | −36,8 dBFS, 24 ms / −35,4, 21 ms | −39,5, 24 ms / −38,6, 32 ms |
| Mixto, sin ajustes | 32 / 33 | 11,0 ms | −41,3, 48 ms / −37,9, 20 ms | −41,1, 34 ms / −35,9, 21 ms |
| Mixto, ajustado, 16 compases | 129 / 129 | 7,4 ms | −36,0, 44 ms / −39,4, 20 ms | −35,3, 39 ms / −38,6, 25 ms |
| **Mixto, ajustado, la canción entera** | **501 / 501** | 8,1 ms | **−34,2, 43 ms / −40,0, 21 ms** | **−35,1, 34 ms / −38,6, 26 ms** |

(Volumen medio del pico y tiempo en caer 20 dB.) En la canción, cada clase de golpe cayó en el mismo sitio de
principio a fin (±1 mm): los abiertos a ~20 mm del aro del grande y ~27 del pequeño. El error de seguimiento llega a
37° por los cambios de postura; los brazos, a 70 °C.

## 5d. El micrófono del bongo

Un micrófono inalámbrico Hippo en el bongo, con su receptor USB-C conectado al PC2 del .152. Sirve para saber
**cuándo sonó cada golpe y en qué tambor**; la fuerza de los golpes fuertes no se puede medir.

- **El receptor** aparece como la tarjeta ALSA `WXMH mini` (`CARD=mini`), 48 kHz, 16 bits, dos canales iguales.
  No hace falta instalar nada en el PC2.
- **Grabar** (desde la laptop; el WAV queda en `analisis/capturas/audio/`, que no va al repo):
  ```bash
  cd ~/Documents/g1_utec/g1_play/g1_bongo/analisis
  ./grabar_micro.sh 3 prueba            # SEGUNDOS y NOMBRE; empezar al salir ">>> GRABANDO <<<"
  ```
  Apaga el control automático de ganancia (viene encendido) y pone la ganancia en 60 (`GANANCIA=`).
- **Tope del micrófono:** con ganancia 60 los golpes fuertes llegan todos a −29,6 dBFS. Bajar la ganancia del
  receptor solo baja el volumen del sonido ya recortado, y poner el micrófono más abajo en el stand tampoco lo quitó.
- **Posición:** en el centro, entre los dos tambores. Si se mueve, grabar otra vez las referencias.
- **Silencio total (todo ceros):** el micrófono está apagado, sin enlazar con el receptor o silenciado.
- **No desconectar el adaptador USB `eth0` en caliente:** el kernel se queda esperando
  (`unregister_netdevice: waiting for eth0`), `lsusb` se cuelga y no se reconocen USB nuevos hasta apagar y encender.

**Clasificar:** `clasificar_golpes.py` compara el espectro de cada golpe (bandas entre 150 y 3000 Hz) con el promedio
de una grabación de referencia de cada tambor. La confianza va de 0,5 (dudoso) a 1. Con varias referencias por tambor
(`--hembra` y `--macho` se repiten), cada una tiene su promedio y se dice a cuál se parece cada golpe: con las del
robot en el centro y en el borde salen el tambor y el sitio (§5c). Dos golpes tienen que estar al menos a
`--separacion` (0,4 s) uno del otro.

```bash
python3 clasificar_golpes.py --hembra capturas/audio/<ref_grande>.wav --macho capturas/audio/<ref_pequeno>.wav \
    capturas/audio/<grabacion>.wav --orden HMHMHMHMHM      # H: hembra (grande), M: macho (pequeño)
python3 clasificar_golpes.py --reproducir                  # la tabla de abajo (necesita los WAV locales)
```

**Pruebas a mano** (2026-12-03 y 04, con las manos de goma del otro G1, ganancia 60). Cada posición: 6 golpes en la
hembra, 6 en el macho (los de referencia) y 10 alternados empezando por la hembra:

| Micrófono | Referencias y mezcla (hora del WAV) | Mezcla | Dejando uno fuera |
|---|---|---|---|
| En el centro | 215927, 220052, 220127 | 10/10 | 11/12 |
| Más abajo en el stand | 120556, 120645, 120804 | 9/10 | 9/12 |

- Con las referencias del centro, los golpes grabados abajo salen 13/22: no se transfieren entre posiciones.
- Una sola banda no basta: la parte de energía en 610–660 Hz separaba los tambores en una posición y en la otra
  daba todo como hembra.
- La confianza en la mezcla del centro fue de solo 0,56–0,66.
- Antes, con ganancia 140 (los fuertes saturaban en 0 dBFS), los golpes quedaron 43–64 dB sobre el ruido de los
  ventiladores del robot.

**Con el robot tocando** las referencias tienen que ser también golpes del robot: ver el ritmo en §5c.

## 5e. La configuración que funciona (2026-12-10): las dos partituras, con el bongo a ~16°

Dos versiones listas, con el mismo bongo y los mismos planes de base:
- **la extendida** (`Am_blancas_extendida_119bpm.json`, el martillo, 501 golpes): el .152 la tocó entera; suenan
  todos, con 8 ms de dispersión, y los golpes abiertos suenan más fuertes y resuenan el doble que los suaves (§5c,
  «El martillo con los abiertos en el borde»);
- **la simple** (`Am_blancas_simple_119bpm.json`, 251 golpes, todos abiertos, la derecha en el grande y la izquierda
  en el pequeño, uno cada 0,504 s): todos cerca del borde de abajo, con las posturas de los abiertos de la extendida.
  Probada en la simulación (los primeros 20 s: 40/40 en los parches, el centro de las puntas a 33–35 mm del aro, la
  punta más lejana a 12–15 mm); falta probarla en el robot con esta inclinación (el 2026-12-04, a 32°, sonó entera).

`robot/tocar_version.sh` (en el PC2, al lado de `tocar_bongo_politica.py`) toca cualquiera de las dos con su plan y
sus parámetros, y avisa si el plan no es el de esta configuración:
```bash
cd ~/utec/bongo
./tocar_version.sh extendida               # la canción entera (--hasta 8.1 / 32.3: 4 / 16 compases)
./tocar_version.sh simple                  # la canción entera (--hasta 9.6: la intro de 20 golpes)
./tocar_version.sh simple --comprobar      # solo las comprobaciones
```
Desde la laptop, `./version.sh preparar` lo deja todo listo después de reiniciar el robot, y `./version.sh tocar
simple` toca grabando el micrófono (al final de §5e).

**El robot y la política.** El .152 con las manos de goma y el paquete de piernas
`~/utec/g1_split_bongo152_20261204_legsimp10000` en el PC2. El usuario lo lanza con `./lanzar.sh brazos`
(`deploy.py --arms none --arm_input --palm_mass 0 0`) y lo pone de pie con el mando: L2+B 3 s, L2+arriba, bajar la
grúa, R2+A.

**El bongo.** Centrado delante del robot, a **0,46 m** (del centro de la pelvis al tubo del stand), inclinado **~16°**
hacia el robot (el teléfono marcaba 17–18°), con la altura en el mínimo. Medido: 0,460 m, 16,0°, lateral −1,6 cm, giro
−3,0°. A 0,436 m ya no cabía el golpe de borde de la mano izquierda; entre 0,44 y 0,46 m sí.

**Cada mano en su tambor:** la derecha siempre en el grande y la izquierda siempre en el pequeño. La partitura pide 6
golpes en el pequeño y 2 en el grande por compás; así suenan 4 y 4, alternando. Cada golpe va a su sitio:

| Golpe del compás | Mano | Tipo en la partitura | Dónde |
|---|---|---|---|
| 1 y 7 | derecha | abierto | grande, cerca del borde de abajo (centro de las puntas a 30 mm del aro) |
| 3 y 5 | derecha | suave | grande, cerca del centro |
| 8 | izquierda | abierto | pequeño, cerca del borde de abajo (a 30 mm del aro) |
| 2, 4 y 6 | izquierda | suave | pequeño, en el centro |

**Los archivos** (`analisis/resultados/`):

| Archivo | Qué es | md5 (12) |
|---|---|---|
| `plan_martillo_mixto.json` | la extendida (en el PC2, `plan_extendida.json`) | `da66a04f3694` |
| `plan_simple_borde.json` | la simple (en el PC2, `plan_simple.json`) | `dfc064bd7b5e` |
| `plan_politica_mixto_base.json` | la base de la extendida: la ida, la vuelta y los suaves | `33df9dace68f` |
| `plan_politica_borde_alzada09.json` | de donde salen los abiertos de la extendida (= `plan_simple_borde.json`) | `dfc064bd7b5e` |
| `cuerpo_robot_borde_golpes.json` | el cuerpo con el que golpea (pitch de la pelvis −7,3°), para los dos planes | `e84bb278498f` |
| `correccion_manos_politica_ultima.json` | las manos medidas en la espera sobre el centro (para los suaves) | `5fc25426ff4d` |
| `correccion_manos_politica_borde.json` | las manos medidas en las alzadas del borde (para los abiertos) | `b747769d8c4d` |
| `bongo_medido.json` | el bongo con el que se hizo el plan | `13e03b2dc220` |

`plan_martillo.json` y `plan_politica.json` se reescriben en cada sesión; las copias con nombre son las de esta
configuración. Al PC2: `scp plan_martillo_mixto.json unitree@192.168.0.152:~/utec/bongo/plan_extendida.json` y
`scp plan_simple_borde.json unitree@192.168.0.152:~/utec/bongo/plan_simple.json`, más `robot/tocar_version.sh`.

**Lo que hace `tocar_version.sh extendida`** (en el PC2, con la política de pie):
```bash
cd ~/utec/bongo
~/utec/teleoperacion/env_tv/bin/python tocar_bongo_politica.py --robot --etapa ritmo --plan plan_martillo.json \
    --partitura Am_blancas_extendida_119bpm.json --martillo --dinamica --dinamica-exp 1.0 --bajar 0.115 \
    --subir 0.2 --pasar 0.6 --abajo 0 --subida rebote --descanso 0 --lento 1 --max-error 0.35 --temp-max 90 \
    --hasta 127            # la canción entera; 4 compases: --hasta 8.1; 16: --hasta 32.3; solo mirar: --comprobar
```
- `--martillo`: las posturas por golpe del compás y la reasignación de tambores del plan.
- `--dinamica --dinamica-exp 1.0 --bajar 0.115`: cada golpe baja en 0,115 / velocity s: los abiertos en 0,15–0,16
  s y los suaves en 0,24 (más lentos, más bajos). Un suave dura 0,49 s con su subida, de los 0,50 s de cada mano: con
  `--bajar` mayor, el programa no arranca.
- `--pasar 0.6 --abajo 0 --subida rebote`: el golpe abierto (la consigna pasa del contacto y rebota).
- **Sin `--compensar-giro`:** la IMU deriva y la cintura movía las manos (§5c).
- Grabar desde la laptop a la vez: `GANANCIA=60 analisis/grabar_micro.sh 175 nombre` (§5d).

**`tocar_version.sh simple`:** `--plan plan_simple.json --partitura Am_blancas_simple_119bpm.json --punto borde
--dinamica --bajar 0.15 --pasar 0.6 --abajo 0 --subida rebote --lento 1 --max-error 0.35 --temp-max 90`, sin
`--martillo` (cada mano en su tambor) y sin `--dinamica-exp` (1: la bajada es 0,15 / velocity, de 0,15 a 0,23 s).
Cada mano golpea cada 1,008 s, así que sobra tiempo. Si el bongo se mueve, `plan_simple_borde.json` se rehace con el
segundo `plan_bongo.py` de abajo (el de `borde.json`).

**Antes de tocar:** medir el bongo con 3 capturas (solo lectura; el ajuste del suelo a veces salta ~1,5° y la
distancia 15–20 mm: quedarse con las que coinciden). Si se movió más de ~5 mm o 1°, rehacer los dos planes con la
medida nueva y el mismo cuerpo y manos:
```bash
R=analisis/resultados
python3 analisis/plan_bongo.py --golpe giro --borde 0.030 0.030 --dedos-borde -172 172 \
    --cuerpo $R/cuerpo_robot_borde_golpes.json --manos $R/correccion_manos_politica_ultima.json --salida base.json
python3 analisis/plan_bongo.py --golpe giro --borde 0.030 0.030 --dedos-borde -172 172 --alzada 0.09 \
    --cuerpo $R/cuerpo_robot_borde_golpes.json --manos $R/correccion_manos_politica_borde.json --salida borde.json
python3 analisis/martillo.py --variante propio --punto mixto --cuerpo $R/cuerpo_robot_borde_golpes.json \
    --manos $R/correccion_manos_politica_ultima.json --plan base.json --plan-borde borde.json --salida-plan mixto.json
# y copiar al plan "desfase_ms" de plan_martillo_mixto.json (el desfase de cada golpe, medido en el audio)
```
`martillo.py` dice cuánto cambia el brazo del centro al borde: con 18–26° va bien; si salen 50° o más, el brazo ha
cambiado de configuración (§5c) y no hay que tocar ese plan.

**Si se relanza la política o se reinicia el robot,** el cuerpo puede cambiar: medir otra vez el bongo y hacer la
espera con capturas (`tocar_cancion.sh --solo-preparar`, que da el cuerpo y las manos del centro); la espera en las
alzadas del borde con dos capturas (`--solo-alzadas 15 --estirar 2 --lento 1.5`), que da las manos del borde; y el
cuerpo con el que golpea, de una prueba corta en el borde (la media de piernas y cintura durante los golpes).

**Lo que da en el robot:** la canción entera, 501/501 golpes; dispersión de 8,1 ms y 4 ms de deriva en 126 s; grande:
abiertos −34,2 dBFS y 43 ms (en caer 20 dB), suaves −40,0 dBFS y 21 ms; pequeño: abierto −35,1 dBFS y 34 ms, suaves
−38,6 dBFS y 26 ms; cada clase de golpe, en el mismo sitio de principio a fin (±1 mm). Error de seguimiento hasta
38° (por los cambios de postura entre centro y borde) y los brazos a 70 °C. El bongo se movió 4 mm en la canción.

### Después de reiniciar el robot (2026-12-11): el bongo movido, los planes rehechos y la simple entera

El robot se reinició y el usuario volvió a colocar el bongo. Las comprobaciones, la política y los programas del PC2,
iguales que el día anterior.

**El bongo, medido sin el ajuste del suelo.** Con el ajuste del suelo, `medir_bongo.py --politica` daba 0,487 m y
19,2° (tres capturas, dos válidas: la primera no recibió imagen), pero ese ajuste corregía la cámara 1,5° y el día
anterior 4,8°: no se puede comparar entre sesiones. Con `--sin-suelo` (la cámara del URDF y la cinemática de las
piernas) sobre las capturas de los dos días, la diferencia es lo que se movió el bongo respecto al robot: la misma
inclinación (−0,3°), 7 mm más cerca, los parches 16–18 mm a la derecha del robot y girado 2,2° (el pequeño 10 mm más
cerca, el grande 1,5 mm). El bongo de hoy, `bongo_medido_20261211.json` = el documentado (`13e03b2dc220`) más esa
diferencia: 0,453 m, 15,7°, lateral −3,0 cm, giro −0,8° (y sus parches, movidos lo mismo). Así sirven el cuerpo y las
manos medidos el día anterior con su ajuste del suelo. `analisis/bongo_movido.py` lo hace (mide cada captura con
`--sin-suelo` y deja `bongo_medido.json` como estaba):
```bash
python3 analisis/bongo_movido.py --antes analisis/capturas/bongo_20261210_183056_{1,2}.npz \
    --ahora analisis/capturas/bongo_o_{2,3}.npz --medido analisis/resultados/bongo_medido.json \
    --salida analisis/resultados/bongo_medido_20261211.json        # --medido: el documentado (13e03b2dc220)
```

**Los planes rehechos** con los mismos comandos de arriba (`--medido` con el bongo de hoy; en los planes figura como
`bongo_hoy.json`), el mismo cuerpo y las mismas manos, y los desfases por golpe del plan documentado:

| Archivo (`analisis/resultados/`) | Qué es | md5 (12) |
|---|---|---|
| `plan_extendida_20261211.json` | la extendida (en el PC2, `plan_extendida.json`) | `544b4bf1f963` |
| `plan_simple_20261211.json` | la simple (en el PC2, `plan_simple.json`) | `b897b2c5560e` |
| `bongo_medido_20261211.json` | el bongo de estos planes | `7d9699fe6dfa` |
| `cuerpo_robot_simple_20261211.json` | el cuerpo mientras golpea, de la intro de la simple | `614074783111` |

Las mismas posturas que el día anterior, con 2–5° de diferencia en las juntas, y la misma configuración del brazo (del
centro al borde, 19° y 25°). En el PC2, los planes del día anterior quedan como `plan_*_20261210.json`;
`tocar_version.sh` reconoce los dos y avisa si el plan no es ninguno de ellos.

**El cuerpo mientras golpea**, igual que el día anterior: la pelvis 5 mm más atrás, 4 mm a la izquierda y 0,3° más
inclinada (`cuerpo_politica.py <registro de la intro> --fase golpes --comparar cuerpo_robot_borde_golpes.json`).

**Cómo se analizó** (los números de abajo):
```bash
R=analisis/resultados
# el sonido: cada golpe de la partitura con el detectado, su pico y lo que resuena (por mano y velocity; --compas 8:
# por posición del compás)
python3 analisis/sonido_golpes.py analisis/capturas/audio/<fecha>_<nombre>_g60.wav \
    --partitura Am_blancas_extendida_119bpm.json --hasta 8.1 --compas 8
# dónde caen las puntas y cómo llega la mano (la simple: todo en el borde; el martillo: por posición, con las manos del
# centro y las del borde)
python3 analisis/puntas_golpes.py robot/logs/tocar_bongo_politica_ritmo_<fecha>.csv \
    --cuerpo $R/cuerpo_robot_simple_20261211.json --medido $R/bongo_medido_20261211.json \
    --manos $R/correccion_manos_politica_ultima.json --manos-borde $R/correccion_manos_politica_borde.json \
    --plan $R/plan_extendida_20261211.json --partitura Am_blancas_extendida_119bpm.json --hasta 8.1 --juntas --angulo
# si el bongo esta afinado como otro dia: el espectro de cada grupo de golpes (picos y centroide)
python3 analisis/sonido_golpes.py <wav> --partitura Am_blancas_extendida_119bpm.json --hasta 8.1 --compas 8 --espectro
```
`sonido_golpes.py`, con la canción entera del 2026-12-10, da lo de arriba (abiertos del grande −33,7 dBFS y 43 ms;
suaves −39,8 y 21; abierto del pequeño −34,8 y 34; suaves −38,5 y 26; 501/501). Su umbral (−53 dB de la envolvente)
deja fuera el ruido de los brazos (hasta −55): con −50 se perdían 4 suaves de esa canción.

**La simple, en el robot:**
- La intro (20 golpes): suenan todos, dispersión de 8 ms.
- **La canción entera: 251/251 golpes**, dispersión de 6,6 ms (la derecha 4 ms adelantada, la izquierda 4 ms
  atrasada) y 4,6 ms de deriva en 126 s. Cada mano en el mismo sitio de principio a fin: el centro de las puntas a
  25–26 mm del aro en el grande y a 27–28 en el pequeño, la punta más lejana a 7–8 mm. Error de seguimiento hasta
  15,9°, los brazos a 62 °C. El giro de 1,9° de la IMU es su deriva: por las piernas, −0,1°. El bongo se movió 3–5 mm.
- **Sin contraste de intensidad:** el grande suena −40,7 dBFS en la intro y −40,2 en los estribillos; el pequeño,
  −34,8 y −34,6 (todos resuenan 37–38 ms). La bajada de los estribillos es un 25 % más rápida (0,15 frente a 0,20 s),
  pero la mano llega a 0,91 m/s en vez de 0,85: los brazos van al límite de `deploy.py`. Con 32° (2026-12-04) los
  estribillos sonaban 4–5 dB más. Para recuperarlo, bajar más despacio las partes suaves (`--dinamica-exp` > 1).
- **El grande suena unos 6 dB menos que el pequeño** (en la partitura la derecha va algo más fuerte).

**La extendida, 4 compases en el robot:** 33/33 golpes, dispersión de 10,2 ms, error de seguimiento hasta 32,2°, 64 °C.
Los suaves y el abierto del pequeño, como el día anterior o mejor; **los abiertos del grande, 7 dB más flojos**:

| | 2026-12-10 (la canción entera) | 2026-12-11 (4 compases) |
|---|---|---|
| grande, abiertos (1 y 7) | −34,2 dBFS, 43 ms | −41,4 dBFS, 47–54 ms |
| grande, suaves (3 y 5) | −40,0 dBFS, 21 ms | −39,4 dBFS, 26 ms |
| pequeño, abierto (8) | −35,1 dBFS, 34 ms | −32,8 dBFS, 56 ms |
| pequeño, suaves (2, 4 y 6) | −38,6 dBFS, 26 ms | −38,6 dBFS, 26 ms |

Como los suaves del centro suenan igual, el micrófono oye lo mismo: lo que cambió es el golpe de la mano derecha en el
borde del grande, el mismo que en la simple. Según el registro y el modelo, cae donde el día anterior (el centro de
las puntas a 78–84 mm del centro del parche) y a la misma profundidad, y el codo se mueve más (8° a 138°/s, frente a
5,4° a 117°/s).

**La espera en las alzadas del borde, con dos capturas** (`tocar_version.sh simple --solo-alzadas 20 --estirar 2
--lento 1.5`: las dos manos en sus alzadas del borde, 9 cm sobre el parche, sin golpear). Con los brazos delante la
cámara apenas ve el suelo (~1900 puntos) y su ajuste saltaba (4,0° y 1,7° en las dos capturas): las manos y el bongo,
medidos los dos sin el ajuste del suelo (`medir_manos.py --sin-suelo`, con el bongo de la misma sesión medido con
`medir_bongo.py --sin-suelo`), y lo mismo con las capturas de la espera del día anterior:

| Centro de las puntas en la alzada (r, mm desde el centro del parche) | 2026-12-10: modelo / cámara | 2026-12-11: modelo / cámara |
|---|---|---|
| derecha, grande (aro a 105) | 72,8 / 79 | 84,7 / 88 |
| izquierda, pequeño (aro a 88) | 56,1 / 58 | 66,5 / 66 |

La diferencia entre el modelo y la cámara es la misma los dos días (a menos de 3 mm): el bongo estimado y las manos del
plan valen. (Entre los dos días cambia la altura de la alzada, 8 y 10 cm sobre el parche, y con ella r.) La mano real
menos la del modelo, igual que el día anterior (1–2 mm). Resultados: `analisis/resultados/manos_alzadas_borde_o_*.json`
(hoy) y `manos_borde_alzadas_ayer_sinsuelo_*.json`, con los bongos sin el ajuste del suelo `libre_bongo_o_2.json` y
`libre_bongo_20261210_183056_1.json`.

**Dos tandas más de 4 compases de la extendida:**
- con el plan de hoy otra vez: 32/33 (un abierto del grande no sonó; los abiertos del grande, −40,8 y −44,6 dBFS). La
  derecha cayó ~6 mm más cerca del aro que en la primera: entre corridas el robot cambia de postura (golpeando, la
  pelvis 3,5 mm más atrás; un pie se deslizó ~5 mm respecto al otro a lo largo de la tarde);
- con los abiertos de la derecha a 40 mm del aro en vez de 30 (`plan_bongo.py --borde 0.040 0.030`, el resto igual):
  33/33, la derecha donde se pedía (el centro de las puntas a 26–30 mm del aro) y **los abiertos del grande igual de
  flojos** (−40,8 dBFS, como sus suaves). No es la distancia al aro.

El robot golpea igual que el día anterior: además de dónde caen las puntas, el ángulo con que llega la mano (de la muñeca
a las puntas, 19–20° respecto al parche; la muñeca a 43–48 mm sobre él; `puntas_golpes.py --angulo`), la dirección de
los dedos, el seguimiento y el par de las juntas, iguales. **Lo que cambió son los tambores:** el espectro de los golpes
(la media de cada clase, 80 ms desde el golpe; `sonido_golpes.py --espectro`) está un 5–8 % más grave en los dos:

| Picos del espectro (Hz) | 2026-12-10 | 2026-12-11 (las tres tandas) |
|---|---|---|
| grande, abiertos | 516, 270 | 475, 252–258 |
| grande, suaves | 311, 527 | 281–299, 492 |
| pequeño, abierto | 656, 311 | 609–621, 299 |
| pequeño, suaves | 340, 580 | 316–322, 568–615 |

Los parches están algo más flojos (nadie los tocó: los parches de piel cambian con la humedad y la temperatura). En el
grande, el abierto del borde perdió el modo de 516 Hz que lo hacía sonar fuerte. **Para que suene como el 2026-12-10,
afinar los tambores a esos picos** (el grande, ~516 y 270 Hz; el pequeño, ~656 y 311), midiéndolos con el micrófono
(golpes a mano en el borde de cada tambor, `grabar_micro.sh 10 <nombre>` y `sonido_golpes.py <wav> --espectro`).
De momento el bongo se queda así: las dos versiones tocan enteras, pero en la extendida los abiertos del grande no
destacan y en la simple el grande suena más bajo que el pequeño.

### Preparar y tocar desde la laptop: `version.sh`

Después de reiniciar el robot o de mover el bongo, con la política de pie (`./lanzar.sh brazos` y el mando):
```bash
./version.sh preparar                # NO mueve el robot; 1-2 min
./version.sh tocar simple            # o extendida; --hasta 9.6: la intro de la simple; --hasta 8.1: 4 compases
./version.sh todo simple             # las dos cosas seguidas
```
**`preparar`** hace lo de «Después de reiniciar el robot» de arriba:
1. Copia al PC2 el programa, las dos partituras y `tocar_version.sh`, solo los que cambiaron, y hace sus comprobaciones.
   Las comprobaciones no publican nada: miran que la política esté de pie y los brazos en su reposo.
2. Toma dos capturas de la cámara (solo lectura). Mide cuánto se movió el bongo respecto a las capturas del
   2026-12-10, sin el ajuste del suelo (`bongo_movido.py`), y se lo suma al bongo documentado
   (`bongo_medido_20261210.json`, `13e03b2dc220`).
3. Si el bongo se movió más de 5 mm o 1° respecto al de los planes del PC2, rehace los dos planes con los comandos de
   arriba, con el mismo cuerpo, las mismas manos y los mismos desfases (con `--rehacer`, aunque no se haya movido):
   - Antes comprueba el md5 de esos archivos, porque `tocar_cancion.sh` reescribe la corrección de las manos.
   - No instala los planes si el martillo choca, si un brazo pasa del centro al borde con 50° o más (§5c), o si
     las posturas cambian más de 30° respecto al plan anterior.
   - Los planes nuevos se guardan en `analisis/resultados/`, como `plan_simple_<sesión>.json`,
     `plan_extendida_<sesión>.json` y `bongo_medido_<sesión>.json`.
   - En el PC2 se instalan con una copia fechada y se apuntan en `planes_conocidos.txt`. Así `tocar_version.sh` los
     reconoce y muestra «preparado el …».
4. Repite las comprobaciones de las dos versiones con los planes que quedan.

**`tocar`** pide dos [Enter]:
1. Copia el programa al PC2 si cambió y comprueba que el receptor del micrófono está conectado.
2. **Primer [Enter]:** lanza `./tocar_version.sh <versión>` en el PC2 y muestra su salida. Las manos van a las alzadas
   del primer golpe y se quedan quietas ahí (`tocar_bongo_politica.py --esperar-inicio`).
3. **Segundo [Enter],** cuando el robot avisa «LISTO PARA GOLPEAR»: empieza a grabar el micrófono y, ya grabando, crea
   en el PC2 el archivo que da la salida (`/tmp/tocar_bongo_empezar`). Los golpes empiezan.
   - Los [Enter] pulsados antes de ese aviso no cuentan.
   - Sin el segundo [Enter] en 110 s, o con Ctrl-C, el robot vuelve sin golpear. El programa del PC2 vuelve solo a los
     120 s (`--esperar-max`) aunque se corte la conexión con la laptop.
4. Trae el registro del robot a `robot/logs/` y cuenta con `sonido_golpes.py` los golpes de la partitura que sonaron.

Con Ctrl-C en cualquier momento, los brazos vuelven por su camino. Opciones:
- `--sin-esperar`: el comportamiento anterior, que golpea en cuanto llega y graba desde el principio;
- `--sin-grabar`: no graba el micrófono;
- lo que no es `--desde`, `--hasta`, `--sin-grabar` ni `--sin-esperar` pasa a `tocar_version.sh`.

Desde el PC2, `./tocar_version.sh simple` toca sin esperar y sin grabar. Probado en el simulador de la política con los
planes del 2026-12-11 15:37 y la intro de la simple:
- con la señal a los 13 s, empezó al crearse el archivo: 20/20 contactos, 10 por mano;
- sin la señal (`--esperar-max 6`), volvió a los 6 s sin golpear.

`preparar` no vuelve a medir el cuerpo ni las manos, porque para eso hay que mover los brazos. Tras el reinicio del
2026-12-11 seguían valiendo: la cámara y el modelo coincidían en 3 mm. Si los golpes no caen donde deben, se repite la
espera en las alzadas del borde con dos capturas (más arriba).

**Comprobado sin el robot:** con las capturas de hoy, `./version.sh planes analisis/capturas/bongo_o_{2,3}.npz
--salida DIR` rehace en 50 s el bongo de hoy y los dos planes. Salen iguales a los que tocaron hoy (`544b4bf1f963` y
`b897b2c5560e`), salvo la fecha y el nombre del archivo del bongo.

**En el robot (2026-12-11, 15:37), `preparar`:** con la política recién relanzada y el robot y el bongo colocados en
otro sitio del laboratorio, el bongo estaba 29 mm a un lado y girado 3,7° respecto al de los planes de la mañana.
- Las dos capturas coincidían en 0,1 mm.
- Rehízo los dos planes en 1 min 15 s: `plan_simple_20261211_153713.json` (`58bb84b25ccd`) y
  `plan_extendida_20261211_153713.json` (`2444b4a7b517`).
- Las posturas cambian como mucho 6–7° y la configuración del brazo es la misma: 22° y 25° del centro al borde.
- Pasaron las comprobaciones de las dos versiones.

`tocar` aún no se ha probado en el robot.

## 6. Qué hay aquí

```
g1_bongo/
├── README.md
├── tocar_cancion.sh           §5c: desde la laptop, todo lo de una sesión hasta tocar la partitura
├── version.sh                 §5e: desde la laptop, las dos versiones: preparar (tras reiniciar; no mueve el
│                               robot), tocar, o todo
├── g1.py                       orden de los motores, índices de arm_sdk, ganancias, postura de Regular medida
├── modelo/
│   ├── generar_modelo.py       URDF → g1_manos_goma.xml
│   ├── cuerpo.py               §5c: la pelvis con la política, por la cinemática de las piernas y los pies quietos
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
│   ├── medir_manos.py          §5b: dónde están las manos reales respecto al modelo (cámara, sin marcas;
│   │                           --sin-suelo: con los brazos delante, en el marco del bongo medido igual)
│   ├── correccion_manos.py     §5b: media de "mano real - planeada" -> resultados/correccion_manos.json
│   ├── analizar_golpes.py      §5b: dónde y a qué velocidad llega cada golpe, desde el registro del robot
│   ├── identificar_brazo.py    §5b: respuesta del brazo real (etapa identificar)
│   ├── cuerpo_politica.py      §5c: postura del cuerpo con la política (reposo y espera; --fase golpes: mientras
│   │                           golpea) -> cuerpo.json; --comparar: con otro cuerpo.json
│   ├── bongo_movido.py         §5e: cuánto se movió el bongo entre sesiones (sin el ajuste del suelo) y el bongo de
│   │                           ahora en el marco del medido antes
│   ├── grabar_micro.sh         §5d: graba desde la laptop el micrófono conectado al PC2
│   ├── clasificar_golpes.py    §5d: cuándo sonó cada golpe y en qué tambor
│   ├── sonido_golpes.py        §5e: cuánto suena y resuena cada golpe; con la partitura, si sonó y cuándo;
│   │                           --espectro: los picos de cada grupo de golpes (si el bongo está afinado igual)
│   ├── puntas_golpes.py        §5e: dónde caen las puntas y cómo llega la mano en cada golpe, por clase de golpe;
│   │                           --juntas (cada junta en la bajada), --angulo (cómo llega la mano al parche)
│   ├── golpes_sim.py           dónde tocan las puntas y cuándo, del registro de sim/sim_politica.py
│   ├── martillo.py             el martillo (partitura extendida): alcance, espacio entre manos, plan; variantes
│   │                           adaptado, b y propio (cada mano en su tambor: --punto centro, borde o mixto)
│   ├── martillo_corregir.py    el martillo: postura y desfase por golpe del compás, alzadas separadas
│   ├── martillo_dedos.py       el martillo en el robot: dónde tocan las 4 puntas en cada golpe
│   ├── capturas/               (local, no va al repo) capturas de robot/capturar_camara.py y audio/
│   └── resultados/             colocacion.json (posturas de cada colocación), mapa.png, posturas.png,
│                               bongo_medido.json (el bongo real medido) y, con la política (§5c),
│                               colocacion_politica.json, cuerpo_sim_politica.json, plan_politica_sim.json
│                               y plan_martillo_sim.json; la configuración de §5e (plan_martillo_mixto.json y
│                               los planes, el cuerpo y las manos de los que sale)
├── sim/
│   ├── sim_bongo.py            simulador: MuJoCo + rt/arm_sdk + rt/lowstate + contactos
│   ├── sim_politica.py         §5c: el simulador de la política (su paquete) con el bongo (~/venvs/g1sim)
│   ├── prueba_parches.py       golpes en los dos parches (solo simulador)
│   └── prueba_arm_sdk.py       entrada, golpes a una postura fija y salida (solo simulador)
└── robot/
    ├── tocar_bongo.py          §5b: toca el bongo por rt/arm_sdk (simulador, o el robot con --robot)
    ├── tocar_bongo_politica.py §5c: lo mismo por rt/arm_reference, con la política de piernas
    ├── medir_postura.py        SOLO LECTURA, en el PC2: postura y IMU desde rt/lowstate
    ├── capturar_camara.py      SOLO LECTURA, en el PC2: la D435i (profundidad, color, acelerómetro) y rt/lowstate
    └── tocar_version.sh        §5e: en el PC2, toca la versión extendida o la simple con su plan y sus parámetros
                                (reconoce los planes documentados y los que apunta version.sh en planes_conocidos.txt)
```

## 7. Pendiente

- **El martillo (§5e), hecho el 2026-12-10:** la canción entera con abiertos y suaves. Siguiente:
  - el abierto del pequeño resuena menos que los del grande (34 ms frente a 43): probar su alzada más alta o más cerca
    del aro;
  - guardar en el plan los parámetros con los que se toca (`--dinamica-exp`, `--bajar`...), para no pasarlos a mano;
  - el ajuste del suelo de `medir_bongo.py` a veces salta entre dos valores (−3,1° y −4,8°) en la misma escena;
  - la IMU deriva en el giro (hasta ~1,4°/min); el giro real del robot respecto al bongo es <1° en una canción.
- **Las dos versiones tras reiniciar (§5e, 2026-12-11):** los abiertos del grande suenan ~7 dB más flojos que el día
  anterior porque los tambores se desafinaron (5–8 % más graves), no por el robot: afinarlos a los picos del
  2026-12-10 (grande ~516 y 270 Hz, pequeño ~656 y 311) y repetir 4 compases. En la simple, el contraste de los
  estribillos (`--dinamica-exp` > 1). Comparar el bongo entre sesiones sin el ajuste del suelo (`--sin-suelo`), que
  cambia de una sesión a otra; con los brazos delante, medir las manos también con `--sin-suelo`. El robot se recoloca
  unos mm entre corridas (la postura de reposo y los pies).

0. **Con la política (§5c):** hecho en el robot: los golpes (8 de 8 suenan) y el ritmo de 10 golpes cada 0,5 s con
   el golpe que gira, en el centro (suenan al tope del micrófono) y en el borde de abajo (suenan los 10). Con
   referencias tocadas por el robot en el centro y en el borde, el micrófono dice qué tambor sonó y dónde (39/40 y
   40/40). La partitura entera (251 golpes, 126 s) en el robot: suenan todos, a 5 ms de su tiempo, con intensidad y en
   el sitio que más resuena. Siguiente: afinar el bongo (para resonar y sonar como el WAV); ajustar el contraste de
   intensidad y el equilibrio entre tambores; centro y borde en la misma secuencia y, si hace falta más fuerza o tempo,
   subir
   `--arm_speed` de `deploy.py` (3 rad/s; hay que relanzar la política). Si se relanza la política o se mueve el
   bongo: medirlo otra vez y comprobarlo respecto a los pies; el cuerpo y las manos se miden con una espera con
   capturas.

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
