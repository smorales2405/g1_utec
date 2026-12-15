#!/usr/bin/env bash
# Desde la laptop: las dos versiones de la partitura (README §5e) en el G1 .152. ANTES, en el robot: la politica de pie
# (en el PC2, ./lanzar.sh brazos; con el mando, L2+B 3 s, L2+arriba, bajar la grua, R2+A) y el bongo delante.
#
#   ./version.sh preparar                     tras reiniciar el robot o mover el bongo; NO mueve el robot
#   ./version.sh tocar simple|extendida       lleva las manos sobre el bongo, espera tu [Enter] y toca la cancion,
#                                             grabando el microfono; al final cuenta los golpes que sonaron
#   ./version.sh todo simple|extendida        preparar y despues tocar
#
#   ./version.sh tocar simple --hasta 9.6     solo hasta ese segundo de la partitura (simple 9.6: la intro de 20
#                                             golpes; extendida 8.1 / 32.3: 4 / 16 compases); tambien --desde S
#   ./version.sh tocar extendida --sin-grabar sin el microfono
#   ./version.sh tocar simple --aplauso       despues del ultimo golpe, el robot aplaude (opcional; tambien con todo)
#   ./version.sh tocar simple --sin-esperar   sin el segundo [Enter]: empieza a golpear en cuanto llega a las alzadas
#   ./version.sh preparar --rehacer           rehace los planes aunque el bongo no se haya movido
#   ./version.sh planes CAP1.npz CAP2.npz     solo los planes, con capturas del bongo ya tomadas (sin el robot)
#
# preparar:
#   1. el programa, las dos partituras y tocar_version.sh al PC2 (solo los que cambiaron); las comprobaciones de
#      tocar_version.sh (no publican nada: la politica de pie y los brazos en su reposo);
#   2. dos capturas de la camara (solo lectura) y el bongo de ahora: lo que se movio respecto a las capturas del
#      2026-12-10, medido sin el ajuste del suelo (analisis/bongo_movido.py), sumado al bongo documentado;
#   3. si se movio mas de 5 mm o 1 grado respecto al bongo de los planes del PC2 (o con --rehacer), rehace los dos
#      planes con el mismo cuerpo, las mismas manos y los mismos desfases (los comandos de §5e), los guarda en
#      analisis/resultados/ y los instala en el PC2 (plan_simple.json y plan_extendida.json, y una copia con la
#      fecha); si no se movio, se quedan los que hay;
#   4. las comprobaciones de las dos versiones con los planes que quedan.
# tocar: copia el programa al PC2 si cambio; pide [Enter] y lanza ./tocar_version.sh en el PC2, que lleva las manos a
#   las alzadas del primer golpe y las deja quietas ahi (--esperar-inicio); entonces pide otro [Enter]: empieza a
#   grabar el microfono (GANANCIA 60) y los golpes empiezan. Sin ese [Enter] en 110 s (o con Ctrl-C), el robot vuelve
#   sin golpear (y si no, el programa del PC2 vuelve solo a los 120 s). Al final cuenta los golpes de la partitura que
#   sonaron (analisis/sonido_golpes.py). Con --aplauso, al acabar aplaude antes de volver.
#   Ctrl-C en cualquier momento: el programa del PC2 vuelve con los brazos por su camino (una segunda vez sale de este script; el robot sigue volviendo). Lo que no es --desde, --hasta,
#   --sin-grabar ni --sin-esperar va a tocar_version.sh (y de ahi a tocar_bongo_politica.py).
#
# Variables: ROBOT (192.168.0.152), PARTITURAS (~/Documents/G1 Bongos), GANANCIA (60).
# Escribe: capturas en analisis/capturas/ y el audio en analisis/capturas/audio/ (no van al repo), los registros del
# robot en robot/logs/ y, si rehace los planes, bongo_medido_<sesion>.json, plan_simple_<sesion>.json y
# plan_extendida_<sesion>.json en analisis/resultados/.
set -Eeuo pipefail
trap 'echo "ERROR: el script se detuvo en la linea $LINENO (ver arriba); el robot no se mueve por esto" >&2' ERR

AQUI=$(cd "$(dirname "$0")" && pwd)
cd "$AQUI"
ROBOT=${ROBOT:-192.168.0.152}
R="unitree@$ROBOT"
PARTITURAS=${PARTITURAS:-"$HOME/Documents/G1 Bongos"}
export GANANCIA=${GANANCIA:-60}
export MUJOCO_GL=egl                      # sin esto, en esta laptop el render de MuJoCo puede fallar (GLX)
MAC=f8:f6:b7:f1:79:76
PY='~/utec/teleoperacion/env_tv/bin/python'
RES=analisis/resultados
CAP=analisis/capturas
MOVIDO_MM=5                               # si el bongo se movio mas que esto (o MOVIDO_GRADOS), se rehacen los planes
MOVIDO_GRADOS=1
SESION=$(date +%Y%m%d_%H%M%S)
INICIO_PC2=/tmp/tocar_bongo_empezar       # en el PC2: al crearlo, empiezan los golpes (--esperar-inicio)
ESPERAR_MAX=120                           # s: el programa del PC2 espera ese archivo como mucho esto

# Lo documentado (README §5e): el bongo medido el 2026-12-10 y sus capturas, el cuerpo con el que golpea, las manos
# medidas en la espera (centro) y en las alzadas del borde, y los desfases por golpe del plan de la extendida.
BONGO_DOC=$RES/bongo_medido_20261210.json
CAP_DOC=("$CAP/bongo_20261210_183056_1.npz" "$CAP/bongo_20261210_183056_2.npz")
CUERPO=$RES/cuerpo_robot_borde_golpes.json
MANOS_CENTRO=$RES/correccion_manos_politica_ultima.json
MANOS_BORDE=$RES/correccion_manos_politica_borde.json
DESFASES=$RES/plan_martillo_mixto.json
DOCUMENTADOS=("$BONGO_DOC 13e03b2dc220" "$CUERPO e84bb278498f" "$MANOS_CENTRO 5fc25426ff4d"
              "$MANOS_BORDE b747769d8c4d" "$DESFASES da66a04f3694")

paso() { printf '\n\033[1m=== %s\033[0m\n' "$*"; }
aviso() { printf '\033[33m>>> %s\033[0m\n' "$*"; }
pc2() { ssh -n -o BatchMode=yes -o ConnectTimeout=8 "$R" "$1"; }   # -n: que no se coma las respuestas de confirmar
confirmar() { read -r -p "$* [Enter para seguir, Ctrl-C para salir] " _; }
md5_12() { md5sum "$1" | cut -c1-12; }
sin_avisos() { grep -v -i "warn\|np_min" "$@" || true; }
partitura() { echo "$PARTITURAS/Am_blancas_${1}_119bpm.json"; }
TMP=$(mktemp -d /tmp/version.XXXXXX)
trap 'rm -rf "$TMP"' EXIT

conectar() {
    pc2 "grep -q $MAC /sys/class/net/wlan0/address" \
        || { echo "$ROBOT no responde, o no es el G1 .152 (MAC)" >&2; exit 1; }
}

version_valida() {
    case ${1:-} in
        simple|extendida) ;;
        *) echo "falta la version: simple o extendida (./version.sh --help)" >&2; exit 1 ;;
    esac
}

comprobar() {   # comprobar <version>: ./tocar_version.sh <version> --comprobar en el PC2 (no publica nada)
    local out
    out=$(pc2 "cd ~/utec/bongo && ./tocar_version.sh $1 --comprobar 2>&1" | grep -v -i "warn\|multicast" || true)
    if ! printf '%s\n' "$out" | grep -q "comprobaciones bien"; then
        printf '%s\n' "$out" | tail -15 | sed 's/^/  /'
        echo "las comprobaciones de la $1 no pasan (la politica de pie con ./lanzar.sh brazos? los brazos en reposo?)" >&2
        exit 1
    fi
    printf '%s\n' "$out" | grep -E "^version|AVISO|brazos a" | sed 's/^/  /' | cut -c1-150 || true
}

COPIADOS=0
al_pc2() {   # el programa, las dos partituras y tocar_version.sh al PC2, solo los que cambiaron (COPIADOS: cuantos)
    local locales=(robot/tocar_bongo.py robot/tocar_bongo_politica.py robot/capturar_camara.py g1.py
                   robot/tocar_version.sh robot/gesto_aplauso.json
                   "$(partitura simple)" "$(partitura extendida)")
    local f n remoto
    COPIADOS=0
    for f in "${locales[@]}"; do [ -f "$f" ] || { echo "falta $f (PARTITURAS=...)" >&2; exit 1; }; done
    remoto=$(pc2 "cd ~/utec/bongo && md5sum tocar_bongo.py tocar_bongo_politica.py capturar_camara.py g1.py \
                  tocar_version.sh gesto_aplauso.json Am_blancas_simple_119bpm.json Am_blancas_extendida_119bpm.json 2>/dev/null" || true)
    for f in "${locales[@]}"; do
        n=$(basename "$f")
        if ! printf '%s\n' "$remoto" | grep -q "^$(md5sum "$f" | cut -d' ' -f1)  $n$"; then
            scp -q "$f" "$R:~/utec/bongo/$n"
            echo "  copiado al PC2: $n"
            COPIADOS=$((COPIADOS + 1))
        fi
    done
    pc2 "chmod +x ~/utec/bongo/tocar_version.sh"
}

# ------------------------------------------------------------------------------------------------------------------
# Los planes: el bongo de ahora (bongo_movido.py) y, con el, los dos planes (plan_bongo.py y martillo.py, §5e)

medir_bongo() {   # medir_bongo <salida.json> <capturas...>
    local salida=$1; shift
    local f
    for f in "${CAP_DOC[@]}"; do
        [ -f "$f" ] || { echo "falta $f: las capturas del 2026-12-10 solo estan en la laptop" >&2; exit 1; }
    done
    if ! python3 analisis/bongo_movido.py --antes "${CAP_DOC[@]}" --ahora "$@" --medido "$BONGO_DOC" \
            --salida "$salida" > "$TMP/movido.txt" 2>&1; then
        sin_avisos "$TMP/movido.txt" | tail -5; echo "no se pudo medir el bongo" >&2; exit 1
    fi
    sin_avisos "$TMP/movido.txt" | grep -v "^  ->" | sed 's/^/  /' || true
    if grep -q "AVISO: las capturas de ahora" "$TMP/movido.txt"; then
        confirmar "Las capturas de ahora no coinciden (ver arriba): el bongo se movio entre ellas? Seguir con su promedio?"
    fi
}

hacer_planes() {   # hacer_planes <bongo.json> <directorio de salida>: plan_simple_<sesion>.json y plan_extendida_...
    local B=$1 D=$2 x f m
    for x in "${DOCUMENTADOS[@]}"; do
        f=${x% *}; m=${x##* }
        [ -f "$f" ] || { echo "falta $f" >&2; exit 1; }
        if [ "$(md5_12 "$f")" != "$m" ]; then
            echo "$f no es el documentado (md5 $(md5_12 "$f"), no $m): lo reescribio otro script?" \
                 "(git checkout -- $f lo devuelve)" >&2
            exit 1
        fi
    done
    local comun=(--medido "$B" --golpe giro --borde 0.030 0.030 --dedos-borde -172 172 --cuerpo "$CUERPO")
    echo "  la base de la extendida (la ida, la vuelta y los suaves en el centro)..."
    python3 analisis/plan_bongo.py "${comun[@]}" --manos "$MANOS_CENTRO" --salida "$TMP/base.json" \
        > "$TMP/plan_base.txt" 2>&1 || { sin_avisos "$TMP/plan_base.txt" | tail -5; echo "el plan no sale" >&2; exit 1; }
    echo "  el borde (la simple, y los abiertos de la extendida)..."
    python3 analisis/plan_bongo.py "${comun[@]}" --alzada 0.09 --manos "$MANOS_BORDE" --salida "$TMP/borde.json" \
        > "$TMP/plan_borde.txt" 2>&1 || { sin_avisos "$TMP/plan_borde.txt" | tail -5; echo "el plan no sale" >&2; exit 1; }
    grep -E "grados de margen" "$TMP/plan_borde.txt" | sed 's/^ */    borde, /' || true
    echo "  el martillo (cada mano en su tambor; los abiertos en el borde y los suaves en el centro)..."
    python3 analisis/martillo.py --medido "$B" --variante propio --punto mixto --cuerpo "$CUERPO" \
        --manos "$MANOS_CENTRO" --plan "$TMP/base.json" --plan-borde "$TMP/borde.json" --salida-plan "$TMP/mixto.json" \
        --salida "$TMP/martillo_geometria.json" > "$TMP/martillo.txt" 2>&1 \
        || { sin_avisos "$TMP/martillo.txt" | tail -5; echo "el martillo no sale" >&2; exit 1; }
    # los desfases por golpe del plan documentado; las comprobaciones; la diferencia con los planes de antes
    python3 - "$TMP/mixto.json" "$TMP/borde.json" "$DESFASES" "$D/plan_extendida_$SESION.json" \
        "$D/plan_simple_$SESION.json" "$TMP/pc2_extendida.json" "$TMP/pc2_simple.json" "$(date '+%Y-%m-%d %H:%M')" <<'EOF' || exit 1
import json, os, sys
import numpy as np
mixto, borde, desfases, sal_e, sal_s, ant_e, ant_s, fecha = sys.argv[1:9]
e, s = json.load(open(mixto)), json.load(open(borde))
mt, doc = e["martillo"], json.load(open(desfases))["martillo"]
mt["desfase_ms"] = doc["desfase_ms"]
mt["desfase_origen"] = doc["desfase_origen"] + f"; copiado al plan del {fecha} (version.sh)"
mal = []
if mt["choques"]:
    mal.append(f"el martillo choca: {mt['choques'][:2]}")
print(f"    martillo: la derecha en el grande {tuple(mt['puntos_mm']['der_grande'])} (puntas a "
      f"{mt['radios_mm']['der_grande']:.0f} mm del centro), la izquierda en el pequeño "
      f"{tuple(mt['puntos_mm']['izq_pequeno'])} ({mt['radios_mm']['izq_pequeno']:.0f} mm); manos a "
      f"{mt['manos_mm']:.0f} mm")
for lado, tb in (("der", "grande"), ("izq", "pequeno")):
    c = np.array(mt["posturas"][f"{lado}_{tb}"]["alzada"])
    salto = max(np.degrees(np.abs(np.array(mt["posturas"][f"{lado}_{tb}@{p}"]["alzada"]) - c)).max()
                for p in mt["abiertos"][lado])
    print(f"    {lado}: de la alzada del centro a la del borde, {salto:.0f} grados (el 2026-12-11: der 19, izq 25)")
    if salto >= 50:
        mal.append(f"{lado}: {salto:.0f} grados del centro al borde: el brazo cambio de configuracion (README §5c)")


def posturas(p):
    if "martillo" in p:
        return {k: np.array(v["q"]) for k, v in p["martillo"]["posturas"].items()}
    return {f"{l}_{t}": np.array(v["q"]) for l, x in p["manos"].items() for t, v in x.items()}


for nombre, nuevo, ant in (("extendida", e, ant_e), ("simple", s, ant_s)):
    if not os.path.exists(ant):
        continue
    a, n = posturas(json.load(open(ant))), posturas(nuevo)
    dif = [np.degrees(np.abs(n[k] - a[k])).max() for k in n if k in a and n[k].shape == a[k].shape]
    if dif:
        print(f"    {nombre}: las posturas, como mucho {max(dif):.1f} grados distintas de las del plan del PC2")
        if max(dif) > 30:
            mal.append(f"{nombre}: posturas {max(dif):.0f} grados distintas de las del plan del PC2 (otra configuracion?)")
if mal:
    print("NO SE INSTALAN LOS PLANES:\n  " + "\n  ".join(mal))
    sys.exit(3)
json.dump(e, open(sal_e, "w"), indent=1)
json.dump(s, open(sal_s, "w"), indent=1)
EOF
    cp "$B" "$D/bongo_medido_$SESION.json"
    echo "  $D/plan_simple_$SESION.json ($(md5_12 "$D/plan_simple_$SESION.json")), plan_extendida_$SESION.json" \
         "($(md5_12 "$D/plan_extendida_$SESION.json")) y bongo_medido_$SESION.json"
}

colocacion() {   # colocacion <bongo.json>: "bongo a 0.453 m, 15.7 grados"
    python3 -c 'import json, sys; c = json.load(open(sys.argv[1]))["colocacion"]
print("bongo a %.3f m, %.1f grados" % (c["distancia"], c["inclinacion"]))' "$1"
}

planes_solos() {   # ./version.sh planes CAP1.npz CAP2.npz [--salida DIR]
    local D=$RES caps=()
    while [ $# -gt 0 ]; do
        case $1 in
            --salida) D=${2:?--salida DIR}; shift ;;
            *) [ -f "$1" ] || { echo "no existe $1" >&2; exit 1; }; caps+=("$1") ;;
        esac
        shift
    done
    [ ${#caps[@]} -ge 1 ] || { echo "uso: $0 planes CAP1.npz [CAP2.npz ...] [--salida DIR]" >&2; exit 1; }
    paso "El bongo de esas capturas (sin el ajuste del suelo)"
    medir_bongo "$TMP/bongo_medido_$SESION.json" "${caps[@]}"
    paso "Los dos planes"
    hacer_planes "$TMP/bongo_medido_$SESION.json" "$D"
}

# ------------------------------------------------------------------------------------------------------------------
preparar() {   # preparar [--rehacer]
    local rehacer=0 x
    for x in "$@"; do
        case $x in
            --rehacer) rehacer=1 ;;
            *) echo "preparar: opcion desconocida: $x" >&2; exit 1 ;;
        esac
    done

    paso "1. Al PC2 ($ROBOT): el programa, las partituras y tocar_version.sh; las comprobaciones"
    conectar
    al_pc2
    [ $COPIADOS = 0 ] && echo "  el PC2 ya tenia todo igual"
    comprobar simple

    paso "2. El bongo: dos capturas de la camara (solo lectura) y lo que se movio"
    local caps=() k
    for k in 1 2 3 4; do
        [ ${#caps[@]} -ge 2 ] && break
        if pc2 "cd ~/utec/bongo && rm -f /tmp/captura_bongo_$k.npz && timeout 60 $PY capturar_camara.py --cuadros 30 \
                --salida /tmp/captura_bongo_$k.npz > /tmp/captura_bongo_$k.txt 2>&1 && test -s /tmp/captura_bongo_$k.npz"
        then
            scp -q "$R:/tmp/captura_bongo_$k.npz" "$CAP/bongo_${SESION}_$k.npz"
            caps+=("$CAP/bongo_${SESION}_$k.npz")
            echo "  captura $k: $CAP/bongo_${SESION}_$k.npz"
        else
            aviso "la captura $k fallo: $(pc2 "grep -v -i warn /tmp/captura_bongo_$k.txt | tail -1" || true)"
        fi
    done
    [ ${#caps[@]} -ge 2 ] || { echo "no salieron dos capturas de la camara" >&2; exit 1; }
    local B=$TMP/bongo_medido_$SESION.json
    medir_bongo "$B" "${caps[@]}"

    # el bongo de los planes que hay en el PC2
    local v rc=0
    for v in simple extendida; do
        scp -q "$R:~/utec/bongo/plan_$v.json" "$TMP/pc2_$v.json" 2>/dev/null || rm -f "$TMP/pc2_$v.json"
    done
    python3 - "$B" "$TMP/pc2_simple.json" "$TMP/pc2_extendida.json" $MOVIDO_MM $MOVIDO_GRADOS <<'EOF' || rc=$?
import json, os, sys
b = json.load(open(sys.argv[1]))["colocacion"]
mm, gr = float(sys.argv[4]), float(sys.argv[5])
rehacer = False
for v, f in (("simple", sys.argv[2]), ("extendida", sys.argv[3])):
    if not os.path.exists(f):
        print(f"  la {v}: no hay plan en el PC2")
        rehacer = True
        continue
    c = json.load(open(f))["colocacion"]
    d = {k: b[k] - c[k] for k in ("distancia", "lateral", "altura", "giro", "inclinacion")}
    lejos = (max(abs(d[k]) * 1000 for k in ("distancia", "lateral", "altura")) > mm
             or max(abs(d[k]) for k in ("giro", "inclinacion")) > gr)
    print(f"  respecto al bongo del plan de la {v}: distancia {d['distancia'] * 1000:+.1f} mm, lateral "
          f"{d['lateral'] * 1000:+.1f} mm, altura {d['altura'] * 1000:+.1f} mm, giro {d['giro']:+.2f} e inclinacion "
          f"{d['inclinacion']:+.2f} grados" + (f": SE MOVIO (mas de {mm:.0f} mm o {gr:.0f} grado)" if lejos else ""))
    rehacer |= lejos
sys.exit(3 if rehacer else 0)
EOF
    [ $rc = 0 ] || [ $rc = 3 ] || { echo "no se pudo comparar con los planes del PC2" >&2; exit 1; }

    paso "3. Los planes"
    if [ $rc = 3 ] || [ $rehacer = 1 ]; then
        [ $rc = 3 ] || echo "  --rehacer: se rehacen aunque el bongo no se movio"
        hacer_planes "$B" "$RES"
        local desc
        desc="preparado el $(date '+%Y-%m-%d %H:%M') ($(colocacion "$B"))"
        for v in simple extendida; do
            f=$RES/plan_${v}_$SESION.json
            scp -q "$f" "$R:~/utec/bongo/plan_${v}_$SESION.json"
            # el plan que habia: si no tiene ya una copia con nombre, se guarda como plan_<v>_antes_<sesion>.json
            pc2 "cd ~/utec/bongo && [ -f plan_$v.json ] || exit 0; for g in plan_${v}_*.json; do \
                 [ \$g != plan_${v}_$SESION.json ] && cmp -s \$g plan_$v.json && exit 0; done; \
                 cp plan_$v.json plan_${v}_antes_$SESION.json && echo '  el plan de la $v que habia: plan_${v}_antes_$SESION.json'"
            pc2 "cd ~/utec/bongo && cp plan_${v}_$SESION.json plan_$v.json && \
                 echo '$(md5_12 "$f") $v $desc' >> planes_conocidos.txt"
            echo "  en el PC2: plan_$v.json = plan_${v}_$SESION.json ($(md5_12 "$f"))"
        done
    else
        echo "  el bongo esta donde estaba: se quedan los planes del PC2"
    fi

    paso "4. Las comprobaciones de las dos versiones (no se publica nada)"
    comprobar simple
    comprobar extendida
    paso "Listo para tocar: ./version.sh tocar simple  o  ./version.sh tocar extendida"
}

# ------------------------------------------------------------------------------------------------------------------
PARADAS=0
parar_pc2() {
    PARADAS=$((PARADAS + 1))
    if [ $PARADAS -eq 1 ]; then
        aviso "Ctrl-C: se le pide al programa del PC2 que vuelva (los brazos vuelven por su camino)"
        pc2 'pkill -INT -f "[t]ocar_bongo_politica.py --robot"' || true
    else
        aviso "se sale del script; el robot sigue volviendo solo"; exit 130
    fi
}

tocando() { pc2 "pgrep -f '[t]ocar_(version\.sh|bongo_politica\.py --robot)' > /dev/null"; }

# Al pulsar [Enter] con las manos sobre el bongo: el microfono y, en el PC2, el archivo que da la salida a los golpes
empezar() {
    if pc2 "grep -q VUELTA $LOG_PC2"; then aviso "el robot ya esta volviendo: no se empieza"; return; fi
    if [ $GRABAR = 1 ] && ! grabar "$SEG_GOLPES"; then
        aviso "el microfono no graba: el robot vuelve sin tocar (--sin-grabar para tocar sin el)"
        parar_pc2
        return
    fi
    pc2 "touch $INICIO_PC2"
}

grabar() {   # grabar <s>: el microfono en segundo plano (GRAB: su pid); falla si no empieza en 12 s
    analisis/grabar_micro.sh "$1" "$NOMBRE_AUDIO" > "$TMP/grab.out" 2> "$TMP/grab.err" &
    GRAB=$!
    for _ in $(seq 1 60); do grep -q GRABANDO "$TMP/grab.err" 2>/dev/null && break; sleep 0.2; done
    if ! grep -q GRABANDO "$TMP/grab.err"; then
        cat "$TMP/grab.err" >&2
        kill "$GRAB" 2>/dev/null || true
        GRAB=""
        return 1
    fi
    echo "  grabando $1 s"
}

OCULTAR='warn\|multicast\|^[[:space:]]*$\|golpe [0-9]*: mano'
seguir_pc2() {   # seguir_pc2 <log>: muestra la salida del programa del PC2 hasta que acaba (y pide el segundo [Enter])
    local n=0 crudo vueltas=0 listo=0
    trap parar_pc2 INT
    while true; do
        crudo=$(pc2 "tail -n +$((n + 1)) $1" 2>/dev/null || true)
        if [ -n "$crudo" ]; then
            n=$((n + $(printf '%s\n' "$crudo" | wc -l)))
            printf '%s\n' "$crudo" | grep -v -i "$OCULTAR" || true
            if [ $ESPERAR = 1 ] && [ $listo = 0 ] && printf '%s' "$crudo" | grep -q "LISTO PARA GOLPEAR"; then
                listo=1
                if [ -t 0 ]; then while read -r -t 0.05 _; do :; done; fi   # los Enter pulsados antes no cuentan
                if read -r -t $((ESPERAR_MAX - 10)) -p "$(printf '\033[1m>>> Las manos estan sobre el bongo: [Enter] para empezar a tocar (Ctrl-C: vuelve sin tocar)\033[0m ')" _; then
                    empezar
                elif [ $PARADAS = 0 ]; then
                    echo
                    aviso "sin [Enter]: el robot vuelve sin tocar"
                    parar_pc2
                fi
            fi
        fi
        vueltas=$((vueltas + 1))
        if [ $((vueltas % 3)) = 0 ] && ! tocando; then
            crudo=$(pc2 "tail -n +$((n + 1)) $1" 2>/dev/null || true)
            if [ -n "$crudo" ]; then printf '%s\n' "$crudo" | grep -v -i "$OCULTAR" || true; fi
            break
        fi
        sleep 1
    done
    trap - INT
}

GRABAR=1; ESPERAR=1; GRAB=""; SEG_GOLPES=0; NOMBRE_AUDIO=""; LOG_PC2=""
tocar() {   # tocar <version> [--desde S] [--hasta S] [--sin-grabar] [--sin-esperar] [argumentos de tocar_version.sh]
    local v=$1; shift
    local desde=0 hasta="" extra=()
    GRABAR=1; ESPERAR=1
    while [ $# -gt 0 ]; do
        case $1 in
            --sin-grabar) GRABAR=0 ;;
            --sin-esperar) ESPERAR=0 ;;
            --desde) desde=${2:?--desde S}; extra+=(--desde "$2"); shift ;;
            --hasta) hasta=${2:?--hasta S}; extra+=(--hasta "$2"); shift ;;
            *) extra+=("$1") ;;
        esac
        shift
    done
    local P
    P=$(partitura "$v")
    [ -f "$P" ] || { echo "no encuentro la partitura: $P (PARTITURAS=...)" >&2; exit 1; }

    paso "Tocar la $v${hasta:+ hasta $hasta s}${extra[*]:+ (${extra[*]})}"
    conectar
    if tocando; then echo "en el PC2 ya hay un tocar_version.sh o tocar_bongo_politica.py: no se lanza otro" >&2; exit 1; fi
    al_pc2
    if [ $GRABAR = 1 ] && ! pc2 "test -e /proc/asound/mini"; then
        echo "el receptor del microfono no esta conectado al PC2 (--sin-grabar para tocar sin el)" >&2; exit 1
    fi
    local tramo
    tramo=$(python3 - "$P" "$desde" "${hasta:-1e9}" <<'EOF'
import json, sys
p = json.load(open(sys.argv[1]))
p = p["robots"]["unitree_g1_bongo"] if isinstance(p, dict) else p
t = [g["time_s"] for g in p if float(sys.argv[2]) - 1e-9 <= g["time_s"] <= float(sys.argv[3]) + 1e-9]
print(int(max(t) - min(t)))
EOF
)
    NOMBRE_AUDIO="$v${hasta:+_hasta$hasta}"
    GRAB=""
    if [ $ESPERAR = 1 ]; then
        SEG_GOLPES=$((tramo + 15))                 # desde el [Enter]: los golpes y lo que resuena el ultimo
        extra+=(--esperar-inicio "$INICIO_PC2" --esperar-max "$ESPERAR_MAX")
        confirmar "El robot va a llevar las manos sobre el bongo; alli espera otro [Enter] para tocar la $v (~$tramo s)."
    else
        confirmar "El robot va a tocar la $v (~$((tramo + 55)) s con la ida y la vuelta)."
        if [ $GRABAR = 1 ]; then
            grabar $((tramo + 55)) || { echo "el microfono no graba (--sin-grabar para tocar igual)" >&2; exit 1; }
        fi
    fi
    local args="" LOG=logs/version_${v}_$SESION.txt WAV=""
    LOG_PC2="~/utec/bongo/$LOG"
    [ ${#extra[@]} -gt 0 ] && args=$(printf ' %q' "${extra[@]}")
    timeout 20 ssh -n -o BatchMode=yes -o ConnectTimeout=8 "$R" "cd ~/utec/bongo && mkdir -p logs && rm -f $INICIO_PC2 && \
        (setsid nohup ./tocar_version.sh $v$args > $LOG 2>&1 < /dev/null &)" || true
    seguir_pc2 "$LOG_PC2"
    local reg
    reg=$(pc2 "grep -o 'registro: [^;]*' ~/utec/bongo/$LOG | tail -1 | cut -d' ' -f2" || true)
    if [ -n "$reg" ]; then
        mkdir -p robot/logs
        scp -q "$R:$reg" robot/logs/ && echo "  registro del robot: robot/logs/$(basename "$reg")"
    fi
    scp -q "$R:~/utec/bongo/$LOG" robot/logs/ || true
    if [ -n "$GRAB" ]; then
        wait "$GRAB" || true
        sin_avisos "$TMP/grab.out" | grep -v "\.wav$" | sed 's/^/  /' || true
        WAV=$(tail -1 "$TMP/grab.out")
    fi
    if [ -n "$WAV" ] && [ -f "$WAV" ]; then
        paso "El microfono: los golpes de la partitura que sonaron"
        python3 analisis/sonido_golpes.py "$WAV" --partitura "$P" --desde "$desde" ${hasta:+--hasta "$hasta"} 2>&1 \
            | sin_avisos | sed 's/^/  /' || true
        echo "  audio: $WAV"
    fi
}

# ------------------------------------------------------------------------------------------------------------------
orden=${1:-}
[ $# -gt 0 ] && shift
case $orden in
    preparar) preparar "$@" ;;
    planes) planes_solos "$@" ;;
    tocar) version_valida "${1:-}"; tocar "$@" ;;
    todo)
        version_valida "${1:-}"
        v=$1; shift
        prep=(); resto=()
        for x in "$@"; do
            if [ "$x" = --rehacer ]; then prep+=("$x"); else resto+=("$x"); fi
        done
        preparar "${prep[@]}"
        tocar "$v" "${resto[@]}" ;;
    -h|--help) sed -n '2,38p' "$0" ;;
    *) sed -n '2,15p' "$0" >&2; exit 1 ;;
esac
