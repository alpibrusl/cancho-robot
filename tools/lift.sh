#!/bin/sh
# The gripper lifted straight up as it is, and set down again by the same steps (cancho-os docs/gripper.md, section 13).
#
#   SAY='<types its one argument at the board's console, prints what came back>' tools/lift.sh <up, micrometres> <the five whole degrees the arm was last asked for>
#   SAY=... tools/lift.sh down
#
#   YES   `yes`, and it does not ask
#   WALK  where the steps taken are kept for `down` (default build/lift.walk)
#
# It reads where the board says the gripper is, and that place raised by <up> is the goal. `eye shift` says the steps; they
# are walked; the place is read again, and what is still missing (a joint that lags under the load) is asked for again,
# four times at most. It ends within 1.5 mm, or says how far off it stayed. `down` walks the same steps backwards, to the
# pose the lift began at: the thing is set down where it was taken, not at a height. Then it reads the place again and
# says how far the gripper is from where the lift began; over 1.5 mm it ends 1 and says so, and asks for nothing more:
# pushing a held thing down by a number is not its to do (2026-12-14: the walk back ended 1.1 mm high).
#
# It stops where it is, the torque on, at a refusal of the board's or of eye's. It never opens or closes the jaws.
# Somebody is at the arm's power the whole time.
set -eu
cd "$(dirname "$0")/.."
WALK=${WALK:-build/lift.walk}
stop() { echo "stopped: $*. The arm holds where it is."; exit 1; }
step() {
  for _ in 1 2 3 4 5 6 7; do
    said=$($SAY "arm step $*" < /dev/null | tr -d '\r')
    echo "$said" | grep -q '^refused' && stop "the board $(echo "$said" | grep '^refused' | head -1) at $*"
    echo "$said" | grep -q '^stopped part' || break
  done
  echo "$said" | grep -q '^there\|^not there' || stop "the arm did not say it got to $*"
}
# The five angles (thousandths of a degree) and the gripper's place (micrometres), eight numbers; asked again when cut.
pose() {
  for _ in 1 2 3; do
    q=$($SAY "arm pose" < /dev/null | tr -d '\r' | awk '/^joint [1-5]: -?[0-9]+ mdeg/ { printf "%s ", $3; n++ } /^gripper at x -?[0-9]+ y -?[0-9]+ z -?[0-9]+ um/ { printf "%s %s %s", $4, $6, $8; n++ } END { exit n != 6 }') && { echo "$q"; return 0; }
  done
  return 1
}
ask() {
  [ "${YES:-}" = yes ] && return 0
  printf "lift.sh moves the arm. Is somebody at its power, to cut it? (yes) "
  read -r yes
  [ "$yes" = yes ] || { echo "lift.sh: nothing moved"; exit 1; }
}

if [ "${1:-}" = down ] && [ $# = 1 ]; then
  [ -s "$WALK" ] || { echo "lift.sh: no lift to go down from ($WALK)" >&2; exit 2; }
  ask
  awk '{ l[NR] = $0 } END { for (i = NR - 1; i >= 1; i--) print l[i] }' "$WALK" > "$WALK.down"
  while read -r to <&3; do step "$to"; asked=$to; done 3< "$WALK.down"
  : > "$WALK"
  from=$(cat "$WALK.from" 2> /dev/null) && p=$(pose) || stop "at $asked, where the lift began, but the gripper's place was not read"
  # shellcheck disable=SC2086
  set -- $from $p
  off=$(awk -v a="$(($9 - $1))" -v b="$((${10} - $2))" -v c="$((${11} - $3))" 'BEGIN { printf "%d", sqrt(a * a + b * b + c * c) }')
  echo "down: at $asked, where the lift began, the gripper $off um from where it was then, $((${11} - $3)) um up"
  [ "$off" -le 1500 ] || stop "the gripper is not back where the lift began"
  exit 0
fi
[ $# = 6 ] && [ -x build/eye ] || { echo "usage: SAY=... tools/lift.sh <up um> <five whole degrees> | tools/lift.sh down  (after build/eye is built)" >&2; exit 2; }
up=$1; shift; asked="$*"
ask
p=$(pose) || stop "the arm's place was not read"
set -- $p
x0=$6; y0=$7; z0=$(($8 + up))
echo "$asked" > "$WALK"
echo "$x0 $y0 $8" > "$WALK.from"
for round in 1 2 3 4; do
  set -- $p
  dx=$((x0 - $6)); dy=$((y0 - $7)); dz=$((z0 - $8))
  off=$(awk -v a="$dx" -v b="$dy" -v c="$dz" 'BEGIN { printf "%d", sqrt(a * a + b * b + c * c) }')
  [ "$off" -le 1500 ] && break
  # shellcheck disable=SC2086
  plan=$(build/eye shift $1 $2 $3 $4 $5 $asked $dx $dy $dz) || stop "eye ${plan:-said nothing}"
  walk=$(echo "$plan" | sed -n 's/^step //p')
  [ -n "$walk" ] || break
  echo "$walk" > "$WALK.next"
  while read -r to <&3; do step "$to"; asked=$to; echo "$to" >> "$WALK"; done 3< "$WALK.next"
  p=$(pose) || stop "the arm's place was not read"
done
set -- $p
off=$(awk -v a="$((x0 - $6))" -v b="$((y0 - $7))" -v c="$((z0 - $8))" 'BEGIN { printf "%d", sqrt(a * a + b * b + c * c) }')
echo "lifted: at $asked, the gripper $(($8 - z0 + up)) um up of $up asked, $off um from its goal"
[ "$off" -le 1500 ]
