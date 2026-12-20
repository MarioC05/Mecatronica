#!/usr/bin/env bash
# Generador para la instalacion Snap de FreeCAD 1.1 de este equipo.
# Los caches/configuracion del proceso son temporales; no cambia los del usuario.
set -euo pipefail
planos_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
fc_root=/snap/freecad/current
qt_root=/snap/kf6-core24/current
if [[ ! -f "$fc_root/usr/lib/FreeCAD.so" || ! -d "$qt_root/usr/lib/python3/dist-packages/PySide6" ]]; then
  echo "Se requiere FreeCAD Snap 1.1 y kf6-core24, o ejecutar generar_planos.py con un Python que tenga FreeCAD y PySide6." >&2
  exit 1
fi
planos_tmp=$(mktemp -d /tmp/eltronico_planos.XXXXXX)
trap 'rm -rf -- "$planos_tmp"' EXIT
export XDG_CACHE_HOME="$planos_tmp/cache"
export XDG_CONFIG_HOME="$planos_tmp/config"
export XDG_DATA_HOME="$planos_tmp/data"
mkdir -p "$XDG_CACHE_HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME"
export LD_LIBRARY_PATH="$fc_root/usr/lib:$fc_root/usr/lib/x86_64-linux-gnu:$qt_root/usr/lib:$qt_root/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$fc_root/usr/lib:$qt_root/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
export QT_QPA_PLATFORM=offscreen
export QT_PLUGIN_PATH="$qt_root/usr/lib/x86_64-linux-gnu/qt6/plugins"
python3 "$planos_dir/generar_planos.py" "$@"
