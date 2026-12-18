#!/bin/sh
# A walk that was walked before, walked again, from the pose it begins at and no other (cancho-os docs/gripper.md, section 14).
#
#   SAY='<types its one argument at the board's console, prints what came back>' tools/walk.sh <walk>
#   SAY=... tools/walk.sh back <walk>
#
#   NEAR  how far a joint may be from the walk's first pose, in degrees (default 4, one step)
#   YES   `yes`, and it does not ask
#
# <walk> has a pose a line, five whole degrees: the first is where the arm must be, the others are asked for in turn.
# `back` walks it from its last line to its first. taught/hover.walk is this robot's left arm from rest to over the
# speaker. taught/home.walk is its way from round the bottle's cap, the jaws open, to rest: up off the cap first, then
# to the hover and back (walked 2026-12-15 and 2026-12-18).
#
# Nothing is asked of the arm when a line is not five whole numbers, when two lines are more than 4 degrees apart at a
# joint, when the arm's angles are not read, or when a joint is more than NEAR from the first pose: a walk begun from
# somewhere else is a path nobody walked, and its first step a jump (2026-12-14: 14 degrees, and the board took it).
# It stops where it is, the torque on, at a refusal of the board's, and ends 1 when the arm is not where the walk ends.
# It never opens or closes the jaws. Somebody is at the arm's power the whole time.
set -eu
cd "$(dirname "$0")/.."
back=no
[ "${1:-}" = back ] && { back=yes; shift; }
[ $# = 1 ] && [ -s "$1" ] || { echo "usage: SAY=... tools/walk.sh [back] <walk>" >&2; exit 2; }
NEAR=${NEAR:-4}
mkdir -p build
if [ $back = yes ]; then awk '{ l[NR] = $0 } END { for (i = NR; i >= 1; i--) print l[i] }' "$1"; else cat "$1"; fi > build/walk.todo
bad=$(awk '
  NF != 5 { print "line " NR " is not five numbers"; exit }
  { for (i = 1; i <= 5; i++) if ($i !~ /^-?[0-9]+$/) { print "line " NR " is not five whole numbers"; exit } }
  NR > 1 { for (i = 1; i <= 5; i++) { d = $i - p[i]; if (d < 0) d = -d; if (d > 4) { print "line " NR " is " d " degrees from the one before at joint " i; exit } } }
  { for (i = 1; i <= 5; i++) p[i] = $i }' build/walk.todo)
[ -z "$bad" ] || { echo "walk.sh: $bad: nothing moved" >&2; exit 2; }
stop() { echo "stopped: $*. The arm holds where it is."; exit 1; }
step() {
  for _ in 1 2 3 4 5 6 7; do
    said=$($SAY "arm step $*" < /dev/null | tr -d '\r')
    echo "$said" | grep -q '^refused' && stop "the board $(echo "$said" | grep '^refused' | head -1) at $*"
    echo "$said" | grep -q '^stopped part' || break
  done
  echo "$said" | grep -q '^there\|^not there' || stop "the arm did not say it got to $*"
}
# How far the arm's worst joint is from the five whole degrees given, in thousandths of a degree; asked again when cut.
off() {
  for _ in 1 2 3; do
    q=$($SAY "arm pose" < /dev/null | tr -d '\r' | awk -v g="$*" 'BEGIN { split(g, w, " ") } /^joint [1-5]: -?[0-9]+ mdeg/ { n++; d = $3 - w[n] * 1000; if (d < 0) d = -d; if (d > m) m = d } END { if (n != 5) exit 1; print m + 0 }') && { echo "$q"; return 0; }
  done
  return 1
}
first=$(head -1 build/walk.todo)
# shellcheck disable=SC2086
far=$(off $first) || { echo "walk.sh: the arm's angles were not read: nothing moved"; exit 1; }
[ "$far" -le $((NEAR * 1000)) ] || { echo "walk.sh: the arm is $far thousandths of a degree from $first, where this walk begins: nothing moved"; exit 1; }
if [ "${YES:-}" != yes ]; then
  printf "walk.sh moves the arm. Is somebody at its power, to cut it? (yes) "
  read -r yes
  [ "$yes" = yes ] || { echo "walk.sh: nothing moved"; exit 1; }
fi
n=0; asked=$first
sed 1d build/walk.todo > build/walk.rest
while read -r to <&3; do step "$to"; asked=$to; n=$((n + 1)); done 3< build/walk.rest
# shellcheck disable=SC2086
far=$(off $asked) || stop "the arm's angles were not read after the walk"
[ "$far" -le 4000 ] || stop "the arm is $far thousandths of a degree from $asked, the walk's end"
echo "walked: $n steps, at $asked"
