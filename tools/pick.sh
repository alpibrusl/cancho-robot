#!/bin/sh
# A marked thing taken from rest and set down a little to one side, on one word: the walk to over it, the jaws opened,
# the steering by the gripper's camera, the jaws closed, the lift, the carry, the jaws opened, and the way to rest
# (cancho-os docs/gripper.md, section 16, did each of these on a word of its own, 2026-12-18).
#
#   SAY='<types its one argument at the board's console, prints what came back>' \
#   LOOK='<as tools/steer.sh takes it>' \
#   tools/pick.sh <taught> <degrees to turn the base by with the thing held; 0: set down where it was taken>
#
#   UP     how far it is lifted, micrometres (default 30000)
#   HOVER  the kept walk from rest to over the thing (default taught/hover.walk)
#   SLOW   what types the lines that take long, the jaws' (default SAY)
#   WITHIN how far the last look may be from where the mark was expected, pixels, for the jaws to be closed (default 12)
#   HIGH   how far above the height it was taken at a thing may be let go, micrometres (default 3000)
#   FIRST  spot's box and least for the looks from over the thing, as steer.sh's (default the blue sticker in the light)
#   WIDE   how wide or tall the mark may be from over the thing, pixels (default 80; the sticker is about 30)
#   TRIES  how many looks it may take to find the mark steady (default 12)
#   YES    `yes`, and it does not ask
#
# Nobody looks from the side before the jaws close: that look is this script's, and it is narrower than a person's.
# The jaws are closed only when steer.sh went all its stages with the camera (none by the arm's geometry alone) and
# its last look found the mark within WITHIN of where it was expected; and the thing is taken as held only when the
# board says `holding`. Otherwise it stops with the jaws open, or shut on nothing, and says which.
#
# A set-down ends at a height, not on a surface. carry.sh and lift.sh stop when the gripper is more than 1.5 mm from
# the height the lift began at; with a bottle the elbow came back short and the gripper 2.2 mm high (2026-12-18), and
# the owner said to open there. So this script opens the jaws when the gripper is at that height or at most HIGH
# above it, and says how far the thing was let go from; lower than 1.5 mm under it, or higher than HIGH, it stops
# with the thing held.
#
# A carry the safety core would refuse is not begun (carry.sh): the thing is then set down where it was taken, the arm
# goes to rest, and the exit is 1. The way to rest is made here and judged whole by `build/poses way` before its first
# step: up by the lift's steps, the base turned to where the hover is, the other joints brought to the hover's a few
# degrees a step, and HOVER walked backwards. When it is not clear the arm holds where it is, the jaws open.
#
# It stops where it is, the torque on, at any refusal of the board's or of a tool's; it ends 0 only with the thing set
# down, the arm at rest and the torque off. Somebody is at the arm's power the whole time.
set -eu
cd "$(dirname "$0")/.."
[ $# = 2 ] && [ -s "$1" ] && echo "$2" | grep -q '^-\{0,1\}[0-9]\{1,2\}$' && [ -x build/eye ] && [ -x build/poses ] || { echo "usage: SAY=... LOOK=... tools/pick.sh <taught> <degrees, under 100; 0 for none>  (after build/eye and build/poses are built)" >&2; exit 2; }
[ -n "${SAY:-}" ] && [ -n "${LOOK:-}" ] || { echo "pick.sh: SAY and LOOK must be set" >&2; exit 2; }
taught=$1; turn=$2
UP=${UP:-30000}; HOVER=${HOVER:-taught/hover.walk}; SLOW=${SLOW:-$SAY}; WITHIN=${WITHIN:-12}; HIGH=${HIGH:-3000}
FIRST=${FIRST:-60 235 140 235 10 90 200}; WIDE=${WIDE:-80}; TRIES=${TRIES:-12}
[ -s "$HOVER" ] || { echo "pick.sh: no walk at $HOVER" >&2; exit 2; }
mkdir -p build
WALK=build/pick.lift
export SAY LOOK WALK
stop() { echo "pick.sh stopped: $*"; exit 1; }
# One of the jaws' lines, and the board's answer to it: the line that begins with the command's own name.
jaws() { $SLOW "gripper $1" < /dev/null | tr -d '\r' | grep "^gripper $1: " | tail -1; }
# The jaws opened, the arm walked to rest, the jaws shut and every torque off. $1: the pose the arm was last asked for.
home() {
  said=$(jaws open)
  echo "$said" | grep -q '^gripper open: there' || stop "the jaws did not open (${said:-no answer}). The arm holds where it is"
  hover=$(tail -1 "$HOVER")
  # shellcheck disable=SC2086
  { echo "$1"; sed 1d build/pick.up | awk -v b="${1%% *}" '{ $1 = b; print }'; } > build/pick.home
  awk -v hover="$hover" '
    { last = $0 } { print }
    END {
      split(last, p, " "); split(hover, h, " ")
      while (p[1] != h[1]) { d = h[1] - p[1]; if (d > 4) d = 4; if (d < -4) d = -4; p[1] += d; print p[1], p[2], p[3], p[4], p[5] }
      n = 1; for (i = 2; i <= 5; i++) { d = h[i] - p[i]; if (d < 0) d = -d; if (d > 4 * n) n = int((d + 3) / 4) }
      for (k = 1; k <= n; k++) { line = p[1]; for (i = 2; i <= 5; i++) { v = p[i] + (h[i] - p[i]) * k / n; line = line " " int(v + (v < 0 ? -0.5 : 0.5)) } if (line != before) print line; before = line }
    }' build/pick.home > build/pick.home.way
  before=""
  while read -r to <&3; do
    if [ -n "$before" ] && [ "$before" != "$to" ]; then
      # shellcheck disable=SC2086
      build/poses way $before $to > /dev/null || stop "the way to rest is not clear from $before to $to: nothing moved. The arm holds where it is, the jaws open"
    fi
    before=$to
  done 3< build/pick.home.way
  awk '$0 != before { print } { before = $0 }' build/pick.home.way > build/pick.home
  YES=yes sh tools/walk.sh build/pick.home || stop "on the way to rest"
  YES=yes sh tools/walk.sh back "$HOVER" || stop "on the way to rest"
  said=$(jaws close)
  echo "$said" | grep -q '^gripper close: empty' || echo "pick.sh: at rest the jaws said: ${said:-nothing}"
  $SAY "gripper rest" < /dev/null | tr -d '\r' | grep -q '^torque off' || stop "at rest, but the gripper's torque was not turned off"
  $SAY "arm rest" < /dev/null | tr -d '\r' | grep -q '^torque off' || stop "at rest, but the arm's torque was not turned off"
}
# A set-down judged by its height: $1 the micrometres above the height the thing was taken at.
set_down() {
  [ "$1" -ge -1500 ] && [ "$1" -le "$HIGH" ] || stop "the gripper is $1 um above the height the thing was taken at, not within -1500 to $HIGH: the jaws stay closed. The arm holds where it is"
  echo "pick.sh: let go $1 um above the height it was taken at"
}

if [ "${YES:-}" != yes ]; then
  printf "pick.sh moves the arm and closes its jaws with nobody asked between. Is somebody at its power, to cut it? (yes) "
  read -r yes
  [ "$yes" = yes ] || { echo "pick.sh: nothing moved"; exit 1; }
fi
# Before the first step, one look: a camera that does not answer the question steer.sh will ask (a kernel with no `spot`,
# 2026-12-18) is found here, at rest, and not over the thing with the torque on. What the look sees does not matter.
# shellcheck disable=SC2086
heard=$($LOOK $FIRST < /dev/null) || heard=""
[ -n "$heard" ] || { echo "pick.sh: the camera did not answer a look: nothing moved"; exit 1; }
YES=yes sh tools/walk.sh "$HOVER" || stop "on the walk to over the thing"
# Over the thing, before the jaws open: the mark must be one thing and stay where it is. A camera that has just been
# turned from the ceiling to the table takes a minute to settle its colours, and in a poor light what passes for the
# mark's colour is a scatter over half the picture (2026-12-18, three tries). So: three looks one after the other that
# each find a mark no wider or taller than WIDE and within 6 pixels of the look before, in TRIES looks at most. Without
# them nothing was begun: the arm walks back to rest and the torque goes off, and nobody has to come for it.
steady() {
  n=0; tries=0; px=""; py=""; last=""
  while [ "$tries" -lt "$TRIES" ]; do
    tries=$((tries + 1))
    # shellcheck disable=SC2086
    last=$($LOOK $FIRST < /dev/null) || last=""
    # shellcheck disable=SC2086
    set -- $last
    if [ "${1:-}" = spot ] && [ $# = 8 ] && [ $(($6 - $5)) -le "$WIDE" ] && [ $(($8 - $7)) -le "$WIDE" ]; then
      if [ -n "$px" ] && [ $(($3 - px)) -le 6000 ] && [ $((px - $3)) -le 6000 ] && [ $(($4 - py)) -le 6000 ] && [ $((py - $4)) -le 6000 ]; then n=$((n + 1)); else n=1; fi
      px=$3; py=$4
    else
      n=0; px=""
    fi
    [ "$n" -ge 3 ] && return 0
  done
  return 1
}
if ! steady; then
  echo "pick.sh: no steady mark over the thing in $TRIES looks (the last said: ${last:-nothing}): not enough light on it, or it is not there"
  YES=yes sh tools/walk.sh back "$HOVER" || stop "on the way back to rest"
  $SAY "gripper rest" < /dev/null | tr -d '\r' | grep -q '^torque off' || stop "at rest, but the gripper's torque was not turned off"
  $SAY "arm rest" < /dev/null | tr -d '\r' | grep -q '^torque off' || stop "at rest, but the arm's torque was not turned off"
  echo "pick.sh: nothing was begun: the arm at rest, the torque off"
  exit 1
fi
said=$(jaws open)
echo "$said" | grep -q '^gripper open: there' || stop "the jaws did not open (${said:-no answer}). The arm holds over the thing"
# shellcheck disable=SC2046
steered=$(YES=yes sh tools/steer.sh "$taught" $(tail -1 "$HOVER")) || { echo "$steered"; stop "the steering stopped: the jaws were not closed"; }
echo "$steered"
at=$(echo "$steered" | sed -n 's/^round it: at \(-\{0,1\}[0-9]* -\{0,1\}[0-9]* -\{0,1\}[0-9]* -\{0,1\}[0-9]* -\{0,1\}[0-9]*\)\..*/\1/p')
[ -n "$at" ] || stop "the steering went a stage without the camera, or did not say where it ended: the jaws were not closed. The arm holds where it is, the jaws open"
echo "$steered" | grep '^stage ' | tail -1 | awk -F '[ ,]+' -v near="$WITHIN" '
  $9 == "the" && $10 == "mark" && $11 == "at" { a = $12 - $15; b = $13 - $16; if (a < 0) a = -a; if (b < 0) b = -b; ok = (a <= near * 1000 && b <= near * 1000) }
  END { exit !ok }' || stop "the last look was more than $WITHIN pixels from where the mark was expected: the jaws were not closed. The arm holds where it is, the jaws open"
said=$(jaws close)
echo "$said"
echo "$said" | grep -q '^gripper close: holding' || stop "the jaws did not say they hold a thing (${said:-no answer}). The arm holds where it is"
# shellcheck disable=SC2086
YES=yes sh tools/lift.sh "$UP" $at || stop "in the lift, the thing held"
cp "$WALK" build/pick.up
carried=no
if [ "$turn" != 0 ]; then
  code=0
  said=$(YES=yes sh tools/carry.sh "$turn") || code=$?
  echo "$said"
  if echo "$said" | grep -q '^carried: '; then
    carried=yes
    at=$(echo "$said" | sed -n 's/^carried: at \(.*\) after [0-9]* steps.*/\1/p')
    set_down "$(echo "$said" | sed -n 's/^carried: .* the gripper \(-\{0,1\}[0-9]*\) um above.*/\1/p')"
  elif [ $code = 1 ] && echo "$said" | grep -q 'nothing moved$'; then
    echo "pick.sh: not carried; it is set down where it was taken"
  else
    stop "in the carry, the thing held"
  fi
fi
if [ $carried = no ]; then
  said=$(YES=yes sh tools/lift.sh down) || true
  echo "$said"
  up=$(echo "$said" | sed -n 's/^down: .* um from where it was then, \(-\{0,1\}[0-9]*\) um up$/\1/p')
  [ -n "$up" ] || stop "on the way down, the thing held"
  set_down "$up"
fi
home "$at"
[ $carried = yes ] || [ "$turn" = 0 ] || { echo "pick.sh: taken and set down where it was, not carried; the arm at rest, the torque off"; exit 1; }
echo "picked: set down $( [ "$turn" = 0 ] && echo "where it was taken" || echo "$turn degrees round the base" ), the arm at rest, the torque off"
