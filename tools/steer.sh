#!/bin/sh
# The open jaws brought round a marked thing, by what the gripper's own camera sees (cancho-os docs/gripper.md, section
# 12): look, let `eye steer` say the next stage, walk it, look again. It never closes the jaws.
#
#   SAY='<types its one argument at the board's console, prints what came back>' \
#   LOOK='<runs spot on one picture of the gripper's camera, with the arguments it is given after the size>' \
#         (tools/look.sh through Linux; tools/look-os.sh when the camera is on the board that runs cancho-os) \
#   tools/steer.sh <taught> <the five whole degrees the arm was last asked for>
#
#   FIRST   spot's box and least for the first look, over the whole picture (default the blue sticker in the light)
#   SHADE   the same for the later looks, only about where the mark should be (default the sticker in the jaws' shade)
#   ABOUT   how far from there, in pixels (default 35)
#   STAGES  each `<up>:<side>` in micrometres, from the place of the grasp that was good; the last is
#           given twice, because a look from near puts right what one from farther off left
#   BLIND   the mark may be lost at a stage this many micrometres up or less (default 7000; -1: never)
#   YES     `yes`, and it does not ask
#
# <taught> has three lines: `place` and `projection` as `eye fit` prints them, and `good`, the five angles in thousandths
# of a degree of a grasp that held with the thing at that place. The jaws must be open, and the arm out over the thing.
#
# It stops where it is, the torque on, at a refusal of the board's or of eye's, when the arm does not get there, and when
# fewer than three looks of five find the mark: so it never goes down on something it has lost. When the camera does not
# answer it asks again (WAIT seconds between, default 5) and stops saying so, which is another thing. Somebody is at the arm's
# power the whole time, and looks from the side before the jaws are closed.
#
# One loss is not a stop: at a stage BLIND or less up, when the look before it found the mark within 12 pixels of where it
# was expected, the mark is taken to be where it is expected and the stages left are walked by the arm's own geometry.
# Near the cap the jaws shade the mark, and by then the looks from farther up have placed it (2026-12-14, evening: lost 7 mm
# up, the cap between the jaws). The stage's line says `not seen`, and the last line how many stages went so.
# Under one lamp alone the gripper's shadow took the mark from 15 mm up (2026-12-15): that is a stop unless BLIND=15000
# is given, which has run on the simulated arm only.
#
# Every look is kept in build/steer.looks as spot said it (the count of pixels and their box, no picture), a line
# `stage <which>` before each stage's: what a stop is looked into with.
set -eu
cd "$(dirname "$0")/.."
[ $# = 6 ] && [ -x build/eye ] || { echo "usage: SAY=... LOOK=... tools/steer.sh <taught> <five whole degrees>  (after build/eye is built)" >&2; exit 2; }
taught=$1; shift; asked="$*"
FIRST=${FIRST:-60 235 140 235 10 90 200}
SHADE=${SHADE:-40 240 126 235 10 108 200}
ABOUT=${ABOUT:-35}
STAGES=${STAGES:-35000:4000 25000:4000 15000:4000 7000:4000 0:4000 0:0 0:0}
line() { awk -v w="$1" '$1 == w { $1 = ""; print }' "$taught"; }
place=$(line place); projection=$(line projection); good=$(line good)
[ "$(echo "$place $projection $good" | wc -w | tr -d ' ')" = 20 ] || { echo "steer.sh: $taught needs place, projection and good" >&2; exit 2; }
stop() { echo "stopped: $*. The arm holds where it is, the jaws open."; exit 1; }

# The five angles in thousandths of a degree; asked again when a line of the answer was lost.
angles() {
  for _ in 1 2 3; do
    q=$($SAY "arm pose" < /dev/null | tr -d '\r' | awk '/^joint [1-5]: -?[0-9]+ mdeg/ { printf "%s ", $3; n++ } END { exit n != 5 }') && { echo "$q"; return 0; }
  done
  return 1
}
# The median of five looks' centres, when three or more found the mark: status 1 when they did not. A look that says
# nothing at all (the camera's machine did not answer) is not a look: five are asked again, three times at most, and
# status 2 says the camera was not heard, which is not the mark being lost.
look() {
  for _ in 1 2 3; do
    seen=$(for _ in 1 2 3 4 5; do $LOOK "$@" < /dev/null 2> /dev/null || true; done)
    echo "$seen" >> build/steer.looks
    [ "$(echo "$seen" | grep -c '^spot \|^none ')" -ge 3 ] && break
    seen=""
    sleep "${WAIT:-5}"
  done
  [ -n "$seen" ] || return 2
  echo "$seen" | awk '
    $1 == "spot" { n++; x[n] = $3; y[n] = $4 }
    function median(a,   i, j, t) { for (i = 1; i <= n; i++) for (j = i + 1; j <= n; j++) if (a[j] < a[i]) { t = a[i]; a[i] = a[j]; a[j] = t } return a[int((n + 1) / 2)] }
    END { if (n < 3) exit 1; print median(x), median(y) }'
}
# What a look that gave no mark says: lost, or not heard.
lost() { if [ "$1" = 2 ]; then stop "the camera did not answer"; else stop "$2"; fi; }
# One step; the same line again while the board says it was cut at its 300 ms.
step() {
  for _ in 1 2 3 4 5 6 7; do
    said=$($SAY "arm step $*" < /dev/null | tr -d '\r')
    echo "$said" | grep -q '^refused' && stop "the board $(echo "$said" | grep '^refused' | head -1) at $*"
    echo "$said" | grep -q '^stopped part' || break
  done
  echo "$said" | grep -q '^there\|^not there' || stop "the arm did not say it got to $*"
}

if [ "${YES:-}" != yes ]; then
  printf "steer.sh moves the arm. Is somebody at its power, to cut it, and are the jaws open? (yes) "
  read -r yes
  [ "$yes" = yes ] || { echo "steer.sh: nothing moved"; exit 1; }
fi
BLIND=${BLIND:-7000}
mkdir -p build
echo "stage first" > build/steer.looks
near=no; blind=0
# shellcheck disable=SC2086
mark=$(look $FIRST) || lost $? "the mark is not seen"
for stage in $STAGES; do
  echo "stage $stage" >> build/steer.looks
  pose=$(angles) || stop "the arm's angles were not read"
  # shellcheck disable=SC2086
  plan=$(echo "1 $pose$mark" | build/eye steer $place $projection $good "${stage%:*}" "${stage#*:}" $asked) || stop "eye ${plan:-said nothing}"
  walk=$(echo "$plan" | sed -n 's/^step //p')
  if [ -n "$walk" ]; then
    echo "$walk" > build/steer.walk
    while read -r to <&3; do step "$to"; asked=$to; done 3< build/steer.walk
  fi
  set -- $(echo "$plan" | sed -n 's/^mark //p')
  x=$(($1 / 1000)); y=$(($2 / 1000))
  x0=$((x > ABOUT ? x - ABOUT : 0)); y0=$((y > ABOUT ? y - ABOUT : 0))
  why=0
  # shellcheck disable=SC2086
  mark=$(look $SHADE $x0 $((x + ABOUT)) $y0 $((y + ABOUT))) || why=$?
  if [ $why = 0 ]; then
    near=$(echo "$mark $1 $2" | awk '{ a = $1 - $3; b = $2 - $4; print (a < 12000 && a > -12000 && b < 12000 && b > -12000) ? "yes" : "no" }')
    echo "stage $stage: at $asked, the mark at $mark, expected $1 $2, $(echo "$plan" | grep '^left')"
  elif [ $why = 1 ] && [ "${stage%:*}" -le "$BLIND" ] && [ $near = yes ]; then
    mark="$1 $2"; blind=$((blind + 1))
    echo "stage $stage: at $asked, the mark not seen, taken at $1 $2 where it is expected, $(echo "$plan" | grep '^left')"
  else
    lost $why "the mark is not where it should be ($x $y) at stage $stage"
  fi
done
[ $blind = 0 ] || by=", the last $blind stages without the camera"
echo "round it: at $asked${by:-}. The jaws are open: look from the side before closing them."
