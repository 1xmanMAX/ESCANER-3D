#!/usr/bin/env bash
# Abre cada pantalla de demostración en el simulador, hace una captura y falla si la app se cierra.
#   ./capturas.sh <Escaner3D.app> <carpeta de salida>
set -uo pipefail
APP="$1"; OUT="$2"; ID=com.escaner3d.app
mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"  # simctl exige rutas absolutas para los registros
# El simulador no abre apps que exigen ARKit: quitar el requisito solo en esta copia y volver a firmarla.
/usr/libexec/PlistBuddy -c "Delete :UIRequiredDeviceCapabilities" "$APP/Info.plist" 2>/dev/null
codesign --force --sign - --deep "$APP" 2>/dev/null
DEV=$(xcrun simctl list devices available -j | python3 -c "import json,sys; d=[x for v in json.load(sys.stdin)['devices'].values() for x in v if 'iPhone' in x['name'] and 'Pro' in x['name']]; print(d[-1]['udid'])")
xcrun simctl boot "$DEV" 2>/dev/null; xcrun simctl bootstatus "$DEV" -b >/dev/null
xcrun simctl install "$DEV" "$APP"
xcrun simctl privacy "$DEV" grant camera "$ID" 2>/dev/null
fallos=0
# Si no arranca ni la primera, explicar por qué y parar.
if ! xcrun simctl launch "$DEV" "$ID" -demo inicio; then
  plutil -p "$APP/Info.plist"; ls -la "$APP"; file "$APP"/Escaner3D*; codesign -dv "$APP" 2>&1 | head -8
  xcrun simctl spawn "$DEV" log show --last 3m --style compact --predicate 'eventMessage CONTAINS[c] "escaner3d"' \
    | grep -iE "denied|deny|fail|error|invalid|unable|crash|dyld|exit|reason" | cut -c1-400 | tail -40
  cp ~/Library/Logs/DiagnosticReports/Escaner3D*.ips "$OUT"/ 2>/dev/null
  exit 1
fi
for s in inicio metodos ajustes laboratorio informe experimento resultado distancia area volumen recortar editar georef proyectos proyecto conjunto splat paseo reabrir entrenar escaneos ajustes_ia comprobar foto motores ia lidar hibrido velocidad rapido textura miniatura objeto recorrido foto3d capturar_recorrido capturar_foto3d dos_camaras escanear_dos; do
  # Cerrar antes y esperar: relanzarla al instante hizo fallar una vez el arranque sin que la app tuviera la culpa.
  xcrun simctl terminate "$DEV" "$ID" >/dev/null 2>&1; sleep 2
  xcrun simctl launch --terminate-running-process --stdout="$OUT/$s.log" --stderr="$OUT/$s.err" "$DEV" "$ID" -demo "$s" >/dev/null || echo "no arranca: $s"
  # Los proyectos escanean tres veces la escena sintética.
  case $s in reabrir) sleep 90 ;; proyecto*|conjunto|textura|paseo|recorrido|foto3d) sleep 45 ;; *) sleep "${ESPERA:-12}" ;; esac
  xcrun simctl io "$DEV" screenshot --type=png "$OUT/$s.png" >/dev/null 2>&1
  vivos=$(xcrun simctl spawn "$DEV" launchctl list)
  if [[ "$vivos" == *"$ID"* ]]; then echo "bien   $s"; else echo "CIERRE $s"; fallos=$((fallos + 1)); fi
done
cp ~/Library/Logs/DiagnosticReports/Escaner3D*.ips "$OUT"/ 2>/dev/null
echo "cierres: $fallos"
exit $((fallos > 0))
