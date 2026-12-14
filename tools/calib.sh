#!/bin/sh
# One camera calibration on the arm (cancho-os docs/camera-reach.md, C2 and section 8): the arm walks `poses`' walk,
# and at each pose the angles it reports and the pixel where spot saw the marker make one row; `fitcam` fits them.
#
#   BOARD=user@address SAY='<types its one argument at the board's console, prints what came back>' tools/calib.sh <seed> <count>
#
#   SSH_OPTS  options for ssh to the board (a jump host, a host key's name)
#   PI5       the machine with the front camera and spot (default `pi`); spot and look.sh in its ~/spot
#   CAMERA    the camera on the Pi 5 (default /dev/video0, the front one)
#   COLOUR    the marker's box for spot: ylo yhi ulo uhi vlo vhi least (default the pink sticker of 2026-12-10)
#   BOX       the ten degrees of the box (default round 5's)
#   OUT       where the walk, the rows and the fit are kept (default build/calib/<seed>)
#
# Only numbers leave the Pi 5: look.sh pipes one picture into spot and nothing is written. The camera must be free
# (no preview running). Before anything moves, two looks with the arm still must find the marker within a pixel of
# each other (section 5). Every step is typed at the console as `arm step`; a refusal stops the walk, and the arm
# goes to rest. A look where spot finds too little is left out. Every fifth row is held out of the fit.
# Somebody is at the arm's power the whole time.
set -eu
cd "$(dirname "$0")/.."
seed=$1; count=$2
PI5=${PI5:-pi}
COLOUR=${COLOUR:-40 220 128 155 172 255 50}
BOX=${BOX:--3 18 -102 -80 75 97 -95 -74 -20 40}
OUT=${OUT:-build/calib/$seed}
mkdir -p "$OUT"
log() { echo "$*" | tee -a "$OUT/log.txt"; }
# shellcheck disable=SC2086
board() { ssh ${SSH_OPTS:-} "$BOARD" "$1" < /dev/null 2> /dev/null | tr -d '\r'; }
look1() { ssh "$PI5" "SPOT=\$HOME/spot/spot CAMERA=${CAMERA:-/dev/video0} sh \$HOME/spot/look.sh $COLOUR" < /dev/null 2> /dev/null; }
# Five looks and the median of their centres, as one `spot <count> <x> <y>` line (the count the median's too); the
# last look's line when fewer than three found the marker. One look's centre moves by a pixel in lamplight
# (2026-12-10: 1.03, 1.93 and 3.00 pixels between two looks with nothing moving); the median of five does not.
look() {
  ls=""
  for _ in 1 2 3 4 5; do ls="$ls$(look1)
"; done
  echo "$ls" | awk '
    $1 == "spot" { n++; c[n] = $2; x[n] = $3; y[n] = $4 }
    $1 != "" { last = $0 }
    function median(a,   i, j, t) { for (i = 1; i <= n; i++) for (j = i + 1; j <= n; j++) if (a[j] < a[i]) { t = a[i]; a[i] = a[j]; a[j] = t } return a[int((n + 1) / 2)] }
    END { if (n >= 3) printf "spot %d %d %d\n", median(c), median(x), median(y); else print last }'
}
# The five angles in thousandths of a degree, as `arm pose` prints them, or nothing.
angles() { board "arm pose" | awk '/^joint [1-5]:/ { printf "%s ", $3 }' | sed 's/ $//'; }

[ -x build/poses ] && [ -x build/fitcam ] || { echo "calib.sh: build/poses and build/fitcam first" >&2; exit 2; }

# The camera and the marker, before anything moves.
a=$(look); b=$(look)
set -- $a; [ "${1:-}" = spot ] || { echo "calib.sh: the camera did not see the marker (is a preview holding it?): $a" >&2; exit 1; }
ax=$3; ay=$4
set -- $b; [ "${1:-}" = spot ] || { echo "calib.sh: the second look did not see the marker: $b" >&2; exit 1; }
wander=$(awk -v a="$ax" -v b="$ay" -v c="$3" -v d="$4" 'BEGIN { x = (a - c) / 1000; y = (b - d) / 1000; printf "%.2f", sqrt(x * x + y * y) }')
log "still: the marker at $ax $ay, then $3 $4: $wander pixel"
awk -v w="$wander" 'BEGIN { exit !(w <= 1.0) }' || { log "calib.sh: the marker wanders more than a pixel with nothing moving"; exit 1; }

here=$(angles)
[ "$(echo "$here" | wc -w | tr -d ' ')" = 5 ] || { echo "calib.sh: the arm did not answer" >&2; exit 1; }
start=$(echo "$here" | awk '{ for (i = 1; i <= 5; i++) { v = $i / 1000; printf "%d ", (v < 0 ? int(v - 0.5) : int(v + 0.5)) } }')
# shellcheck disable=SC2086
build/poses "$seed" "$count" $start $BOX > "$OUT/walk.txt"
log "walk: $(grep -c '^step' "$OUT/walk.txt") steps, $(grep -c '^look' "$OUT/walk.txt") looks, from $start"

printf "calib.sh moves the arm. Is somebody at its power, to cut it? (yes) "
read -r yes
[ "$yes" = yes ] || { echo "calib.sh: nothing moved"; exit 1; }

: > "$OUT/rows.txt"
$SAY "arm power on" > /dev/null
sleep 3
stopped=no
while read -r word a1 a2 a3 a4 a5; do
  case $word in
    step)
      said=$($SAY "arm step $a1 $a2 $a3 $a4 $a5")
      if echo "$said" | grep -q "refused"; then
        log "step $a1 $a2 $a3 $a4 $a5: $(echo "$said" | grep refused | head -1)"
        stopped=yes
        break
      fi
      ;;
    look)
      sleep 1
      q=$(angles)
      s=$(look)
      set -- $s
      if [ "$(echo "$q" | wc -w | tr -d ' ')" != 5 ]; then
        log "look $a1: the arm did not answer"
      elif [ "${1:-}" != spot ]; then
        log "look $a1: $s (left out)"
      else
        role=1; [ $((a1 % 5)) = 4 ] && role=2
        echo "$role $q $3 $4" >> "$OUT/rows.txt"
        log "look $a1: $q at $3 $4 ($2 pixels)"
      fi
      ;;
  esac
done < "$OUT/walk.txt"
[ "$stopped" = yes ] && $SAY "arm rest" > /dev/null
$SAY "arm power off" > /dev/null

build/fitcam < "$OUT/rows.txt" > "$OUT/fit.txt" || true
log "fit: $(grep -E '^(offset|fit|held|refused)' "$OUT/fit.txt" | tr '\n' ';')"
