#!/bin/sh
# A thing held and lifted, carried round the arm's base and set down again at the height it was taken (cancho-os
# docs/gripper.md, section 15).
#
#   SAY='<types its one argument at the board's console, prints what came back>' tools/carry.sh <degrees to turn the base by>
#
#   WALK  where lift.sh kept its steps (default build/lift.walk)
#   YES   `yes`, and it does not ask
#
# After `tools/lift.sh <up> ...`, with the jaws still closed. The base alone is turned, 4 degrees a step, the other
# joints as the lift left them; then the lift's steps are walked backwards at the new angle. The thing stays on its
# circle round the base, so it comes down at the height it was taken from only if what it stands on is level there.
#
# Before the arm is asked for anything the whole way is judged by `build/poses way`, the safety core's rule with every
# pose between two steps counted: a way that would be refused part of the way, with the thing in the air, is not begun.
# It stops where it is, the torque on, at a refusal of the board's. Then it reads the gripper's height and says how far
# it is from the height the lift began at; over 1.5 mm it ends 1. It never opens or closes the jaws. Somebody is at the
# arm's power the whole time.
set -eu
cd "$(dirname "$0")/.."
WALK=${WALK:-build/lift.walk}
[ $# = 1 ] && echo "$1" | grep -q '^-\{0,1\}[0-9]\{1,2\}$' && [ "$1" -ne 0 ] && [ -x build/poses ] || { echo "usage: SAY=... tools/carry.sh <degrees, not 0, under 100>  (after lift.sh, and build/poses built)" >&2; exit 2; }
[ -s "$WALK" ] && [ -s "$WALK.from" ] || { echo "carry.sh: no lift to carry from ($WALK)" >&2; exit 2; }
turn=$1
stop() { echo "stopped: $*. The arm holds where it is."; exit 1; }
step() {
  for _ in 1 2 3 4 5 6 7; do
    said=$($SAY "arm step $*" < /dev/null | tr -d '\r')
    echo "$said" | grep -q '^refused' && stop "the board $(echo "$said" | grep '^refused' | head -1) at $*"
    echo "$said" | grep -q '^stopped part' || break
  done
  echo "$said" | grep -q '^there\|^not there' || stop "the arm did not say it got to $*"
}
height() {
  for _ in 1 2 3; do
    z=$($SAY "arm pose" < /dev/null | tr -d '\r' | awk '/^gripper at x -?[0-9]+ y -?[0-9]+ z -?[0-9]+ um/ { print $8; n++ } END { exit n != 1 }') && { echo "$z"; return 0; }
  done
  return 1
}
# The way: the lifted pose, the base turned a step at a time, then the lift's own poses backwards at the new angle.
awk -v turn="$turn" '
  { l[NR] = $0 }
  END {
    split(l[NR], top, " "); b = top[1]; to = b + turn; print l[NR]
    while (b != to) { d = to - b; if (d > 4) d = 4; if (d < -4) d = -4; b += d; print b, top[2], top[3], top[4], top[5] }
    for (i = NR - 1; i >= 1; i--) { split(l[i], q, " "); print to, q[2], q[3], q[4], q[5] }
  }' "$WALK" > "$WALK.way"
before=""
while read -r to <&3; do
  if [ -n "$before" ]; then
    # shellcheck disable=SC2086
    build/poses way $before $to > /dev/null || { echo "carry.sh: the way is not clear from $before to $to: nothing moved"; exit 1; }
  fi
  before=$to
done 3< "$WALK.way"
if [ "${YES:-}" != yes ]; then
  printf "carry.sh moves the arm with what it holds. Is somebody at its power, to cut it? (yes) "
  read -r yes
  [ "$yes" = yes ] || { echo "carry.sh: nothing moved"; exit 1; }
fi
sed 1d "$WALK.way" > "$WALK.rest"
n=0
while read -r to <&3; do step "$to"; asked=$to; n=$((n + 1)); done 3< "$WALK.rest"
: > "$WALK"
z=$(height) || stop "at $asked after $n steps, but the gripper's height was not read"
set -- $(cat "$WALK.from")
echo "carried: at $asked after $n steps, the gripper $((z - $3)) um above the height it was taken at"
[ $((z - $3)) -le 1500 ] && [ $((z - $3)) -ge -1500 ] || stop "the gripper is not at the height the lift began at"
