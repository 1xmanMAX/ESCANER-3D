#!/usr/bin/env bash
# Abre cada pantalla de demostración en el simulador, hace una captura y falla si la app se cierra.
#   ./capturas.sh <Escaner3D.app> <carpeta de salida>
set -uo pipefail
APP="$1"; OUT="$2"; ID=com.escaner3d.app
mkdir -p "$OUT"
# El simulador no abre apps que exigen ARKit: quitar el requisito solo en esta copia y volver a firmarla.
/usr/libexec/PlistBuddy -c "Delete :UIRequiredDeviceCapabilities" "$APP/Info.plist" 2>/dev/null
codesign --force --sign - --deep "$APP" 2>/dev/null
DEV=$(xcrun simctl list devices available -j | python3 -c "import json,sys; d=[x for v in json.load(sys.stdin)['devices'].values() for x in v if 'iPhone' in x['name'] and 'Pro' in x['name']]; print(d[-1]['udid'])")
xcrun simctl boot "$DEV" 2>/dev/null; xcrun simctl bootstatus "$DEV" -b >/dev/null
xcrun simctl install "$DEV" "$APP"
xcrun simctl privacy "$DEV" grant camera "$ID" 2>/dev/null
fallos=0
for s in inicio resultado distancia area volumen recortar georef proyectos proyecto conjunto splat entrenar escaneos ajustes_ia comprobar foto ia; do
  xcrun simctl launch --terminate-running-process --stdout="$OUT/$s.log" --stderr="$OUT/$s.err" "$DEV" "$ID" -demo "$s" >/dev/null || echo "no arranca: $s"
  sleep "${ESPERA:-9}"
  xcrun simctl io "$DEV" screenshot --type=png "$OUT/$s.png" >/dev/null 2>&1
  if xcrun simctl spawn "$DEV" launchctl list | grep -q "$ID"; then echo "bien   $s"; else echo "CIERRE $s"; fallos=$((fallos + 1)); fi
done
cp ~/Library/Logs/DiagnosticReports/Escaner3D*.ips "$OUT"/ 2>/dev/null
echo "cierres: $fallos"
exit $((fallos > 0))
