#!/usr/bin/env bash
# Desde la laptop: el G1 .152 toca la partitura en el bongo, con todo lo que hace falta despues de encenderlo.
#
# ANTES, en el robot: encendido y de pie con la politica (./lanzar.sh brazos, start, grua, A, cuerda floja), en el
# arnes, alguien con el mando ([select]: amortiguado), nadie cerca de los brazos, el bongo delante.
#
# Pasos (pide [Enter] antes de cada movimiento del robot):
#   0. copia el programa y la partitura al PC2 y hace sus comprobaciones (sin publicar nada);
#   1. mide el bongo con dos capturas de la camara (solo lectura) y comprueba que coinciden;
#   2. plan provisional con el cuerpo y las manos de la ultima vez;
#   3. ESPERA sin tocar el bongo (las manos 6 cm sobre los parches, 18 s) con dos capturas de la camara;
#   4. con eso, el cuerpo de esta sesion y la correccion de las manos; plan definitivo, copiado al PC2;
#   5. TOCA la partitura (sitio A del borde de abajo, golpe abierto, intensidad de la partitura) grabando el microfono,
#      y dice cuantos golpes sonaron y en que tambor.
# Ctrl-C mientras el robot se mueve: el programa del PC2 vuelve con los brazos por su camino (una segunda vez sale de
# este script; el robot sigue volviendo).
#
#   ./tocar_cancion.sh                    todo
#   ./tocar_cancion.sh --hasta 9.6        solo hasta ese segundo de la partitura (9.6: la intro de 20 golpes)
#   ./tocar_cancion.sh --sin-espera       sin los pasos 3 y 4 (cuerpo y manos de la ultima vez): mas rapido, pero las
#                                         manos pueden quedar 1-1,5 cm desviadas
#   ./tocar_cancion.sh --solo-preparar    hasta el plan definitivo, sin tocar
#   ./tocar_cancion.sh --sin-grabar       sin el microfono
# Variables: ROBOT (192.168.0.152), PARTITURA (~/Documents/G1 Bongos/Am_blancas_simple_119bpm.json), BORDE ("0.010
# 0.020": distancia del aro en el plan, mano derecha e izquierda; el sitio A), TEMP_MAX (90: la lectura de temperatura
# del hombro izquierdo no parece fiable), GANANCIA (60).
#
# Escribe en analisis/resultados/: bongo_medido.json, cuerpo_robot_politica.json, correccion_manos_politica_ultima.json,
# manos_espera_ultima_{1,2}.json y plan_politica.json; capturas en analisis/capturas/ y el audio en
# analisis/capturas/audio/ (no van al repo).
set -Eeuo pipefail
trap 'echo "ERROR: el script se detuvo en la linea $LINENO (ver arriba); el robot no se mueve por esto" >&2' ERR

AQUI=$(cd "$(dirname "$0")" && pwd)
cd "$AQUI"
ROBOT=${ROBOT:-192.168.0.152}
R="unitree@$ROBOT"
PARTITURA=${PARTITURA:-"$HOME/Documents/G1 Bongos/Am_blancas_simple_119bpm.json"}
BORDE=${BORDE:-"0.010 0.020"}
TEMP_MAX=${TEMP_MAX:-90}
LENTO_ESPERA=${LENTO_ESPERA:-1}           # la espera mas lenta (2026-12-10: con el robot frio la muñeca derecha se atrasaba)
export GANANCIA=${GANANCIA:-60}
MAC=f8:f6:b7:f1:79:76
PY='~/utec/teleoperacion/env_tv/bin/python'
RES=analisis/resultados
CAP=analisis/capturas
AUD=$CAP/audio
REF_GRANDE=("$AUD/20261204_133518_robot_ref_grande_g60.wav" "$AUD/20261204_160607_robot_ref_borde_grande_g60.wav")
REF_PEQUENO=("$AUD/20261204_133605_robot_ref_pequeno_g60.wav" "$AUD/20261204_160655_robot_ref_borde_pequeno_g60.wav")
export MUJOCO_GL=egl                      # sin esto, en esta laptop el render de MuJoCo puede fallar (GLX)

SIN_ESPERA=0; SOLO_PREPARAR=0; GRABAR=1; DESDE=0; HASTA=""
while [ $# -gt 0 ]; do
    case $1 in
        --sin-espera) SIN_ESPERA=1 ;;
        --solo-preparar) SOLO_PREPARAR=1 ;;
        --sin-grabar) GRABAR=0 ;;
        --desde) DESDE=$2; shift ;;
        --hasta) HASTA=$2; shift ;;
        -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
        *) echo "opcion desconocida: $1 (ver --help)" >&2; exit 1 ;;
    esac
    shift
done
[ -f "$PARTITURA" ] || { echo "no encuentro la partitura: $PARTITURA (PARTITURA=...)" >&2; exit 1; }
PART_PC2=$(basename "$PARTITURA" | tr ' ' '_')
TRAMO="--desde $DESDE${HASTA:+ --hasta $HASTA}"
GOLPE="--punto borde --dinamica --lento 1 --max-error 0.35 --bajar 0.15 --pasar 0.6 --abajo 0 --subida rebote --temp-max $TEMP_MAX"
TMP=$(mktemp -d /tmp/tocar_cancion.XXXXXX)
SESION=$(date +%Y%m%d_%H%M%S)
MANOS_ULTIMA=$RES/correccion_manos_politica_ultima.json
[ -f "$MANOS_ULTIMA" ] || MANOS_ULTIMA=$RES/correccion_manos_politica_noche.json

paso() { printf '\n\033[1m=== %s\033[0m\n' "$*"; }
aviso() { printf '\033[33m>>> %s\033[0m\n' "$*"; }
pc2() { ssh -n -o BatchMode=yes -o ConnectTimeout=8 "$R" "$1"; }   # -n: que no se coma las respuestas de confirmar
confirmar() { read -r -p "$* [Enter para seguir, Ctrl-C para salir] " _; }

plan() {   # plan <cuerpo.json> <manos.json> <salida.json>
    if ! python3 analisis/plan_bongo.py --golpe giro --borde $BORDE --cuerpo "$1" --manos "$2" --salida "$3" \
            > "$TMP/plan.txt" 2>&1; then
        grep -v -i "warn\|np_min" "$TMP/plan.txt" | tail -5
        echo "el plan no sale: no se toca" >&2; exit 1
    fi
    grep -E "^bongo medido|cuerpo trabajo|margen" "$TMP/plan.txt" | sed 's/^/  /'
}

# Lanza tocar_bongo_politica.py en el PC2 (sigue aunque se corte el ssh) y deja en LOG la ruta de su salida
lanzar_pc2() {   # lanzar_pc2 <nombre> <argumentos>
    LOG=$(pc2 "cd ~/utec/bongo && mkdir -p logs && L=\$HOME/utec/bongo/logs/$1_\$(date +%Y%m%d_%H%M%S).txt && \
               (setsid nohup $PY tocar_bongo_politica.py --robot $2 > \$L 2>&1 < /dev/null &) && echo \$L")
}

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

# Muestra la salida del programa del PC2 hasta que acaba (y escribe su registro); con "capturas", toma dos de la
# camara en la espera. OCULTAR: lineas que no se muestran (regex de grep).
OCULTAR='warn\|multicast\|^[[:space:]]*$'
seguir_pc2() {   # seguir_pc2 <log> [capturas]
    local n=0 crudo en_espera=0 fin=0 vueltas=0 k
    CAPTURAS_OK=0
    trap parar_pc2 INT
    while true; do
        crudo=$(pc2 "tail -n +$((n + 1)) $1" 2>/dev/null || true)
        if [ -n "$crudo" ]; then
            n=$((n + $(printf '%s\n' "$crudo" | wc -l)))
            printf '%s\n' "$crudo" | grep -v -i "$OCULTAR" || true
            if printf '%s' "$crudo" | grep -q "EN ESPERA"; then en_espera=1; fi
            if printf '%s' "$crudo" | grep -q "fin:"; then fin=1; fi
            if [ $fin = 1 ] && printf '%s' "$crudo" | grep -q "registro:"; then break; fi
        fi
        if [ "${2:-}" = capturas ] && [ $en_espera = 1 ] && [ "$CAPTURAS_OK" = 0 ]; then
            sleep 1.5
            for k in 1 2; do
                if pc2 "grep -q VUELTA $1"; then break; fi
                pc2 "cd ~/utec/bongo && timeout 25 $PY capturar_camara.py --cuadros 20 --salida /tmp/captura_espera_$k.npz 2>&1 | grep -v -i warn | tail -1"
                if pc2 "grep -q VUELTA $1"; then aviso "la captura $k acabo con los brazos ya volviendo"; break; fi
                CAPTURAS_OK=$k
            done
            [ "$CAPTURAS_OK" = 2 ] || CAPTURAS_OK=-1
        fi
        vueltas=$((vueltas + 1))
        if [ $((vueltas % 5)) = 0 ] && ! pc2 "pgrep -f '[t]ocar_bongo_politica.py --robot' > /dev/null"; then
            sleep 1
            crudo=$(pc2 "tail -n +$((n + 1)) $1" 2>/dev/null || true)
            if [ -n "$crudo" ]; then printf '%s\n' "$crudo" | grep -v -i "$OCULTAR" || true; fi
            if [ $fin = 0 ] && ! printf '%s' "$crudo" | grep -q "fin:"; then
                trap - INT; echo "el programa del PC2 termino sin tocar (ver arriba)" >&2; exit 1
            fi
            break
        fi
        sleep 1
    done
    trap - INT
}

# ------------------------------------------------------------------------------------------------------------------
paso "0. Programa y partitura al PC2 ($ROBOT); comprobaciones"
pc2 "grep -q $MAC /sys/class/net/wlan0/address" || { echo "$ROBOT no es el G1 .152 (MAC)" >&2; exit 1; }
scp -q robot/tocar_bongo.py robot/tocar_bongo_politica.py robot/capturar_camara.py g1.py "$R:~/utec/bongo/"
scp -q "$PARTITURA" "$R:~/utec/bongo/$PART_PC2"
comprobar_pc2() {
    pc2 "cd ~/utec/bongo && $PY tocar_bongo_politica.py --robot --etapa ritmo --plan plan_politica.json \
         --partitura $PART_PC2 $TRAMO $GOLPE --comprobar 2>&1 | grep -v -i 'warn\|multicast'" > "$TMP/comprobar.txt" || true
    grep -q "comprobaciones bien" "$TMP/comprobar.txt"
}
if ! comprobar_pc2; then
    sed 's/^/  /' "$TMP/comprobar.txt"
    echo "las comprobaciones del PC2 no pasan (la politica con ./lanzar.sh brazos? de pie?)" >&2; exit 1
fi
grep -E "deploy.py:|lowcmd|brazos a" "$TMP/comprobar.txt" | sed 's/^/  /' | cut -c1-150

paso "1. El bongo, con dos capturas de la camara (solo lectura)"
for k in 1 2; do
    pc2 "cd ~/utec/bongo && timeout 60 $PY capturar_camara.py --cuadros 30 --salida /tmp/captura_bongo_$k.npz 2>&1 | grep -v -i warn | tail -1"
    scp -q "$R:/tmp/captura_bongo_$k.npz" "$CAP/bongo_${SESION}_$k.npz"
    if ! python3 analisis/medir_bongo.py "$CAP/bongo_${SESION}_$k.npz" --politica > "$TMP/medir_$k.txt" 2>&1; then
        grep -v -i "warn\|np_min" "$TMP/medir_$k.txt" | tail -5; echo "no se pudo medir el bongo" >&2; exit 1
    fi
    grep "stand medido" "$TMP/medir_$k.txt" | sed 's/^/  /'
    cp "$RES/bongo_medido.json" "$TMP/bongo_$k.json"
done
python3 - "$TMP" "$RES/bongo_medido.json" <<'EOF' || confirmar "Las dos medidas del bongo difieren. Seguir con su promedio?"
import json, sys, numpy as np
tmp, salida = sys.argv[1], sys.argv[2]
m = [json.load(open(f"{tmp}/bongo_{k}.json")) for k in (1, 2)]
d = {k: m[0]["colocacion"][k] - m[1]["colocacion"][k] for k in m[0]["colocacion"]}
acel = ["correccion_acelerometro" in x.get("comprobaciones", {}) for x in m]
difieren = abs(d["distancia"]) > 0.006 or abs(d["inclinacion"]) > 1.0 or abs(d["giro"]) > 1.0
if difieren and acel[0] != acel[1]:
    # una corregida con el suelo y la otra con el acelerometro (el suelo no cuadro): vale la del suelo (2026-12-08: la
    # del acelerometro salio 12 mm y 1,3 grados mas cerca y menos inclinada que tres con el suelo)
    m = [m[acel.index(False)]] * 2
    print(f"  las dos capturas difieren ({abs(d['distancia']) * 1000:.0f} mm, {abs(d['inclinacion']):.1f} grados): una se "
          "corrigio con el acelerometro; vale la corregida con el suelo")
    d = {k: 0.0 for k in d}
b = m[0]
for k in b["colocacion"]:
    b["colocacion"][k] = (m[0]["colocacion"][k] + m[1]["colocacion"][k]) / 2
for parche in ("grande", "pequeno"):
    for campo in ("centro", "normal", "borde"):
        b["parches"][parche][campo] = list((np.array(m[0]["parches"][parche][campo]) + np.array(m[1]["parches"][parche][campo])) / 2)
b["captura"] = f"{m[0]['captura']} + {m[1]['captura']} (promedio)"
json.dump(b, open(salida, "w"), indent=1, default=float)
c = b["colocacion"]
print(f"  bongo: {c['distancia']:.3f} m, {c['inclinacion']:.1f} grados, lateral {c['lateral'] * 100:+.1f} cm, giro "
      f"{c['giro']:+.1f}; entre las dos capturas {abs(d['distancia']) * 1000:.1f} mm y {abs(d['inclinacion']):.2f} grados")
if abs(d["distancia"]) > 0.006 or abs(d["inclinacion"]) > 1.0 or abs(d["giro"]) > 1.0:
    print("  AVISO: las dos capturas no coinciden (mas de 6 mm o 1 grado)")
    sys.exit(3)
EOF

paso "2. Plan provisional (cuerpo y manos de la ultima vez: $(basename "$MANOS_ULTIMA"))"
python3 analisis/cuerpo_politica.py --desde $RES/cuerpo_robot_politica.json --reposo $RES/bongo_medido.json \
    --salida "$TMP/cuerpo_desde.json" 2>&1 | grep -v -i "warn\|np_min" | sed -n '1s/^/  /p'
plan "$TMP/cuerpo_desde.json" "$MANOS_ULTIMA" "$TMP/plan_provisional.json"
PLAN_FINAL=$TMP/plan_provisional.json

if [ $SIN_ESPERA = 0 ]; then
    paso "3. ESPERA sin tocar el bongo: las manos 6 cm sobre los parches, 18 s, con dos capturas"
    scp -q "$TMP/plan_provisional.json" "$R:~/utec/bongo/plan_politica.json"
    confirmar "El robot va a subir los brazos sobre el bongo (sin tocarlo) y volver."
    lanzar_pc2 espera "--etapa espera --quieto 18 --plan plan_politica.json --lento $LENTO_ESPERA --temp-max $TEMP_MAX --registro-hz 100"
    seguir_pc2 "$LOG" capturas
    [ "$CAPTURAS_OK" = 2 ] || { echo "no salieron las dos capturas de la espera: repetir el script" >&2; exit 1; }

    paso "4. Cuerpo de esta sesion, correccion de las manos y plan definitivo"
    E=$(pc2 'ls -t ~/utec/bongo/logs/tocar_bongo_politica_espera_*.csv | head -1')
    scp -q "$R:$E" robot/logs/
    correr() {   # correr <descripcion> <comando...>: su salida a un archivo; si falla, se muestra y se para
        local que=$1; shift
        if ! "$@" > "$TMP/paso.txt" 2>&1; then
            grep -v -i "warn\|np_min" "$TMP/paso.txt" | tail -8
            echo "fallo: $que (el robot esta en reposo; se puede repetir el script)" >&2; exit 1
        fi
    }
    correr "el cuerpo de la espera" python3 analisis/cuerpo_politica.py "robot/logs/$(basename "$E")" \
        --reposo $RES/bongo_medido.json --salida $RES/cuerpo_robot_politica.json
    grep "pelvis en la espera" "$TMP/paso.txt" | sed 's/^/  /' || true
    for k in 1 2; do
        scp -q "$R:/tmp/captura_espera_$k.npz" "$CAP/espera_ultima_$k.npz"
        correr "las manos en la captura $k de la espera" python3 analisis/medir_manos.py "$CAP/espera_ultima_$k.npz" \
            --plan "$TMP/plan_provisional.json" --salida "manos_espera_ultima_$k.json"
        grep -E "corregida|puntas \(" "$TMP/paso.txt" | sed 's/^/  /' | cut -c1-140 || true
    done
    correr "la correccion de las manos" python3 analisis/correccion_manos.py --respecto modelo \
        $RES/manos_espera_ultima_1.json $RES/manos_espera_ultima_2.json --salida $RES/correccion_manos_politica_ultima.json
    grep "mano " "$TMP/paso.txt" | sed 's/^/  /' || true
    python3 - $RES/correccion_manos_politica_ultima.json <<'EOF' || confirmar "Las dos capturas de las manos difieren mas de 3 mm. Seguir?"
import json, sys
c = json.load(open(sys.argv[1]))["manos"]
sys.exit(3 if max(max(v["desviacion_mm"]) for v in c.values()) > 3.0 else 0)
EOF
    plan $RES/cuerpo_robot_politica.json $RES/correccion_manos_politica_ultima.json $RES/plan_politica.json
    PLAN_FINAL=$RES/plan_politica.json
else
    aviso "sin espera: se toca con el plan provisional"
    cp "$TMP/plan_provisional.json" $RES/plan_politica.json
    PLAN_FINAL=$RES/plan_politica.json
fi
scp -q "$PLAN_FINAL" "$R:~/utec/bongo/plan_politica.json"
comprobar_pc2 || { sed 's/^/  /' "$TMP/comprobar.txt"; echo "las comprobaciones del PC2 no pasan con el plan nuevo" >&2; exit 1; }
echo "  plan en el PC2: $(md5sum "$PLAN_FINAL" | cut -c1-12); comprobaciones bien"
[ $SOLO_PREPARAR = 1 ] && { paso "Listo (--solo-preparar): no se toca"; exit 0; }

paso "5. TOCAR la partitura ($(basename "$PARTITURA")${HASTA:+, hasta $HASTA s})"
SEG=$(python3 - "$PARTITURA" "$DESDE" "${HASTA:-1e9}" <<'EOF'
import json, sys
p = json.load(open(sys.argv[1]))
p = p["robots"]["unitree_g1_bongo"] if isinstance(p, dict) else p
t = [g["time_s"] for g in p if float(sys.argv[2]) - 1e-9 <= g["time_s"] <= float(sys.argv[3]) + 1e-9]
print(int(max(t) - min(t) + 55))
EOF
)
confirmar "El robot va a tocar el bongo (~$SEG s con la ida y la vuelta)."
WAV=""
if [ $GRABAR = 1 ]; then
    analisis/grabar_micro.sh "$SEG" robot_partitura > "$TMP/grab.out" 2> "$TMP/grab.err" &
    GRAB=$!
    for _ in $(seq 1 60); do grep -q GRABANDO "$TMP/grab.err" 2>/dev/null && break; sleep 0.2; done
    grep -q GRABANDO "$TMP/grab.err" || { cat "$TMP/grab.err"; echo "el microfono no graba (--sin-grabar para tocar igual)" >&2; exit 1; }
    echo "  grabando $SEG s"
fi
lanzar_pc2 ritmo "--etapa ritmo --plan plan_politica.json --partitura $PART_PC2 $TRAMO $GOLPE --registro-hz 100"
OCULTAR="$OCULTAR"'\|golpe [0-9]*: mano'
seguir_pc2 "$LOG"
if [ $GRABAR = 1 ]; then
    wait $GRAB || true
    cat "$TMP/grab.out"
    WAV=$(tail -1 "$TMP/grab.out")
fi
scp -q "$R:$(pc2 'ls -t ~/utec/bongo/logs/tocar_bongo_politica_ritmo_*.csv | head -1')" robot/logs/ || true

REFS_OK=1
for f in "${REF_GRANDE[@]}" "${REF_PEQUENO[@]}"; do [ -f "$f" ] || REFS_OK=0; done
if [ -n "$WAV" ] && [ -f "$WAV" ] && [ $REFS_OK = 1 ]; then
    paso "Microfono: golpes y tambor (con las referencias del robot, centro y borde)"
    ORDEN=$(python3 - "$PARTITURA" "$DESDE" "${HASTA:-1e9}" <<'EOF'
import json, sys
p = json.load(open(sys.argv[1]))
p = p["robots"]["unitree_g1_bongo"] if isinstance(p, dict) else p
print("".join(g["action"][0] for g in p if float(sys.argv[2]) - 1e-9 <= g["time_s"] <= float(sys.argv[3]) + 1e-9))
EOF
)
    echo "  la partitura: ${#ORDEN} golpes"
    python3 analisis/clasificar_golpes.py --hembra "${REF_GRANDE[0]}" --hembra "${REF_GRANDE[1]}" \
        --macho "${REF_PEQUENO[0]}" --macho "${REF_PEQUENO[1]}" "$WAV" --orden "$ORDEN" \
        | grep -E "golpes en|aciertos|AVISO" | sed 's/^/  /' || true
fi
paso "Listo"
[ -n "$WAV" ] && echo "  audio: $WAV"
rm -rf "$TMP"
