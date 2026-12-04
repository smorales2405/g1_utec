#!/usr/bin/env bash
# Graba desde la laptop el microfono inalambrico conectado al robot y guarda el WAV aqui, en la laptop.
#   ./grabar_micro.sh SEGUNDOS [NOMBRE]        p. ej.  ./grabar_micro.sh 10 centro_macho_fuerte
#   ROBOT=192.168.0.151 ./grabar_micro.sh 10   para otro robot
#   GANANCIA=40 ./grabar_micro.sh 10          ganancia del receptor, 0..147 (por defecto 60; no evita el tope del microfono)
# Apaga el control automatico de ganancia (AGC) para poder comparar niveles entre grabaciones.
set -euo pipefail

SEG=${1:-}
NOMBRE=${2:-prueba}
ROBOT=${ROBOT:-192.168.0.152}
GANANCIA=${GANANCIA:-60}
[[ $GANANCIA =~ ^[0-9]+$ ]] && ((GANANCIA <= 147)) || { echo "GANANCIA debe estar entre 0 y 147" >&2; exit 1; }
if ! [[ $SEG =~ ^[1-9][0-9]*$ ]]; then
    echo "uso: $0 SEGUNDOS [NOMBRE]" >&2
    exit 1
fi
NOMBRE=${NOMBRE//[^A-Za-z0-9_-]/_}

DIR="$(cd "$(dirname "$0")" && pwd)/capturas/audio"
mkdir -p "$DIR"
WAV="$DIR/$(date +%Y%m%d_%H%M%S)_${NOMBRE}_g$GANANCIA.wav"

if ! ssh -o BatchMode=yes -o ConnectTimeout=6 "unitree@$ROBOT" \
    "amixer -q -c mini cset name='Auto Gain Control' off &&
     amixer -q -c mini cset name='Mic Capture Volume' $GANANCIA &&
     echo '>>> GRABANDO $SEG s <<<' >&2 &&
     arecord -q -D hw:CARD=mini -f S16_LE -r 48000 -c 2 -d $SEG -t wav -" >"$WAV"; then
    rm -f "$WAV"
    echo "ERROR: no se pudo grabar (robot encendido? receptor del microfono conectado?)" >&2
    exit 1
fi

python3 - "$WAV" <<'EOF'
import sys, wave, numpy as np
with wave.open(sys.argv[1]) as w:
    x = np.frombuffer(w.readframes(w.getnframes()), np.int16).reshape(-1, w.getnchannels())[:, 0] / 32768
x = x - x.mean()
db = lambda v: 20 * np.log10(v + 1e-12)
print(f"listo: pico {db(np.abs(x).max()):.1f} dBFS, nivel medio {db(np.sqrt(np.mean(x**2))):.1f} dBFS")
if not x.any():
    print("AVISO: silencio total. El microfono esta apagado, sin enlazar con el receptor o silenciado")
# Con ganancia 60 el tope del microfono se ve en -29.6 dBFS, no en 0: bajar GANANCIA no lo evita.
techo = -30.5 if sys.argv[1].endswith("_g60.wav") else -0.1
if db(np.abs(x).max()) > techo:
    print("AVISO: los golpes llegan al tope del microfono; alejalo del bongo")
EOF
echo "$WAV"
