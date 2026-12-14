#!/bin/bash
# Runs the prototype on a real PSP through PSPLink (Git Bash on Windows).
# Needs: PSP on USB with PSPLink running ("PSP Type B", libusb-win32 driver).
# host0:/ = proto/psplink_host (nfs5proto.prx + data/; results.txt and shot_*.bmp are written there).
#   proto/psp-run.sh [bench|shots|free] [seconds] [tracks] [traffic cars] [player car]
#   bench (default): benchmark on alps (5 segments: cars/view distance), quits by itself, prints results.txt
#   shots: screenshots of [tracks] (default all) with clip on/off; env SWEEP=N one shot every N slices (SWEEPN=max),
#          HOLES=1 magenta clear colour without the sky (gaps in the geometry show)
#   env CAMERA=N (view of camera slot 1, 1 = driver's view), REARVIEW=1 (mirror) for bench
#   fe: front-end autotest (env KEYS, default quick race; RACESECS race length; IDLE=1 player stands still;
#       SCENE=N loads <track>_stN.scn; SMACKTEST=N drives into the nearest smackable after N s)
#   free: no autotest; menu, runs until START is pressed in the menu
set -u
PROJ="$(cd "$(dirname "$0")/.." && pwd)"
TOOLS="$PROJ/emu/psplinkusb-windows"
HOST="$PROJ/proto/psplink_host"
MODE="${1:-bench}"
SECS="${2:-240}"
TRACKS="${3:-}"
TRAFFIC="${4:-0}"
CAR="${5:-993}"

cp "$PROJ/proto/src/nfs5proto.prx" "$HOST/"
mkdir -p "$HOST/data/tracks" "$HOST/data/cars"
cp -u "$PROJ/proto/data/index.txt" "$HOST/data/"
cp -u "$PROJ"/proto/data/tracks/*.trk "$PROJ"/proto/data/tracks/*.col "$PROJ"/proto/data/tracks/*.ai "$HOST/data/tracks/"
cp -u "$PROJ"/proto/data/cars/*.car "$PROJ"/proto/data/cars/*.sim "$PROJ"/proto/data/cars/*.phy "$HOST/data/cars/"
mkdir -p "$HOST/data/ai" && cp -u "$PROJ"/proto/data/ai/* "$HOST/data/ai/"
mkdir -p "$HOST/data/sound" "$HOST/data/music" && cp -ru "$PROJ"/proto/data/sound/* "$HOST/data/sound/" && cp -u "$PROJ"/proto/data/music/* "$HOST/data/music/"
cp -ru "$PROJ/proto/data/." "$HOST/data/"   # everything else (sims, fe, ai, ...): newer files only
rm -f "$HOST/results.txt" "$HOST"/shot_*.bmp "$HOST/track.bin" "$HOST/car.bin"
case "$MODE" in
  bench) printf 'mode bench
traffic %s
tracks %s
car %s
seconds 20
camera %s
rearview %s
fxoff %s
hud %s
me %s
clip %s
view %s
night %s
music %s
' "$TRAFFIC" "${TRACKS:-alps}" "$CAR" "${CAMERA:-2}" "${REARVIEW:-0}" "${FXOFF:-0}" "${HUD:-2}" "${ME:-1}" "${CLIP:-1}" "${VIEW:--1}" "${NIGHT:--1}" "${MUSIC:-0}" > "$HOST/autotest.txt" ;;
  shots) printf 'mode shots
tracks %s
car 993
camera 2
slice %s
sweep %s
sweepn %s
holes %s
' "${TRACKS:-all}" "${SLICE:--1}" "${SWEEP:-0}" "${SWEEPN:-0}" "${HOLES:-0}" > "$HOST/autotest.txt" ;;
  fe) cp -ru "$PROJ/proto/data/fe" "$HOST/data/"
      printf 'mode fe
keys %s
fetrack %s
seconds %s
camera %s
idle %s
camlog %s
scene %s
smacktest %s
' "${KEYS:-XWDWXWS}" "${TRACKS:-alps}" "${RACESECS:-60}" "${CAMERA:-2}" "${IDLE:-0}" "${CAMLOG:-0}" "${SCENE:-0}" "${SMACKTEST:-0}" > "$HOST/autotest.txt" ;;
  *) rm -f "$HOST/autotest.txt" ;;
esac
if [ -n "${EXTRA:-}" ] && [ -f "$HOST/autotest.txt" ]; then printf '%b\n' "$EXTRA" >> "$HOST/autotest.txt"; fi   # extra autotest lines ("\n"-separated)

if ! tasklist | grep -qi usbhostfs_pc; then
    powershell -NoProfile -Command "Start-Process -WindowStyle Hidden -WorkingDirectory '$(cygpath -w "$HOST")' -FilePath '$(cygpath -w "$TOOLS/usbhostfs_pc.exe")' -ArgumentList '-n','.' -RedirectStandardOutput '$(cygpath -w "$PROJ/proto/usbhostfs.log")' -RedirectStandardError '$(cygpath -w "$PROJ/proto/usbhostfs.err")'" || exit 1
    sleep 3
fi
sh_() { (cd "$TOOLS" && timeout 15 ./pspsh.exe -e "$1" 2>&1); }

sh_ "reset" >/dev/null
ok=0
for i in $(seq 1 30); do
    sleep 1
    if sh_ "ls host0:/" 2>/dev/null | grep -q "nfs5proto.prx"; then ok=1; break; fi
done
[ $ok = 1 ] || { echo "psp-run: PSPLink/host0 antwortet nicht"; sh_ "ls host0:/"; exit 1; }

sh_ "./nfs5proto.prx" | head -5
if [ "$MODE" != free ]; then
    for i in $(seq 1 "$SECS"); do
        sleep 1
        grep -q "^done" "$HOST/results.txt" 2>/dev/null && break
    done
    sleep 2
    cat "$HOST/results.txt" 2>/dev/null || echo "psp-run: keine results.txt"
fi
