#!/usr/bin/env bash
# En el PC2 (~/utec/bongo), con la politica de pie (./lanzar.sh brazos): toca una de las versiones preparadas de la
# partitura, con su plan y sus parametros (README §5e). Lo demas que se le pase va a tocar_bongo_politica.py.
#
#   ./tocar_version.sh extendida               la partitura extendida (el martillo, 501 golpes): cada mano en su
#                                              tambor, los abiertos cerca del borde y los suaves en el centro
#   ./tocar_version.sh simple                  la partitura simple (251 golpes abiertos): todos cerca del borde
#   ./tocar_version.sh simple --hasta 9.6      solo hasta ese segundo de la partitura (9.6: la intro de la simple;
#                                              8.1 / 32.3: 4 / 16 compases de la extendida)
#   ./tocar_version.sh extendida --comprobar   solo las comprobaciones, sin mover nada
#
# Los planes (plan_extendida.json y plan_simple.json) se copian desde la laptop (analisis/resultados/
# plan_martillo_mixto.json y plan_simple_borde.json); si su md5 no es el de la configuracion documentada, avisa.
set -euo pipefail
cd "$(dirname "$0")"
PY=${PY:-$HOME/utec/teleoperacion/env_tv/bin/python}

version=${1:-}
[ $# -gt 0 ] && shift
case "$version" in
    extendida)
        PLAN=plan_extendida.json; MD5=da66a04f3694; PARTITURA=Am_blancas_extendida_119bpm.json
        # el martillo: posturas por golpe del compas; los suaves bajan mas despacio (0.115 / velocity) que los abiertos
        GOLPE=(--martillo --dinamica --dinamica-exp 1.0 --bajar 0.115 --subir 0.2 --pasar 0.6 --abajo 0
               --subida rebote --descanso 0) ;;
    simple)
        PLAN=plan_simple.json; MD5=dfc064bd7b5e; PARTITURA=Am_blancas_simple_119bpm.json
        # cada mano en su tambor, en el borde de abajo; la bajada, 0.15 / velocity
        GOLPE=(--punto borde --dinamica --bajar 0.15 --pasar 0.6 --abajo 0 --subida rebote) ;;
    *)
        echo "uso: $0 extendida|simple [--hasta S] [--comprobar] [argumentos de tocar_bongo_politica.py]" >&2
        exit 1 ;;
esac

for f in "$PLAN" "$PARTITURA" tocar_bongo_politica.py; do
    [ -f "$f" ] || { echo "falta $f en $(pwd)" >&2; exit 1; }
done
md5=$(md5sum "$PLAN" | cut -c1-12)
if [ "$md5" != "$MD5" ]; then
    echo "AVISO: $PLAN tiene md5 $md5, no el de la configuracion documentada ($MD5): un plan rehecho?" >&2
fi
echo "version $version: $PLAN ($md5), $PARTITURA"

# sin --compensar-giro: la IMU deriva y la cintura movia las manos (README §5c)
exec "$PY" tocar_bongo_politica.py --robot --etapa ritmo --plan "$PLAN" --partitura "$PARTITURA" "${GOLPE[@]}" \
    --lento 1 --max-error 0.35 --temp-max 90 "$@"
