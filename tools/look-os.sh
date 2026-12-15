#!/bin/sh
# steer.sh's LOOK asked of cancho-os itself: one picture of a camera on the board's own USB, taken, decoded and counted
# by the kernel (cancho-os docs/pixels.md, section 5), where tools/look.sh asks a camera through Linux on another machine.
#
#   SAY='<types its one argument at the board's console, prints what came back>' CAM=<the camera's place, as usb prints it> \
#   tools/look-os.sh <ylo> <yhi> <ulo> <uhi> <vlo> <vhi> <least> [<xlo> <xhi> <top> <bottom>]
#
# The numbers are the ones look.sh takes and the line is the one spot prints, both for a picture 640 wide and 480 tall:
# steer.sh, a taught file and a window found there stay as they are. The board's picture is 320 by 240, so what is asked
# is made smaller and what is said larger:
#   asked   a place halved (rounded down), <least> a quarter (rounded up, 1 at least); a colour's bounds as they are
#   said    the count four times; the centre twice and half a pixel more (pixel i there is pixels 2i and 2i+1 here);
#           a least bound twice, a most bound twice and one more
# steer.sh's own FIRST and SHADE, found on YUYV, held on the board's MJPEG: on 2026-12-15, in daylight, all 40 looks of
# a way down to a bottle's cap found the mark (cancho-os docs/gripper.md, section 15). With the gripper at rest its camera
# looks at the ceiling, which in daylight is inside both boxes: that is no look at a mark.
#
# It prints `spot ...` or `none <count>` and exits 0; when the board said neither (no camera at that place, a picture
# refused) it prints nothing and exits 1, which steer.sh takes as the camera not heard, never as the mark lost.
set -eu
[ $# = 7 ] || [ $# = 11 ] || { echo "usage: SAY=... CAM=<place> tools/look-os.sh <ylo> <yhi> <ulo> <uhi> <vlo> <vhi> <least> [<xlo> <xhi> <top> <bottom>]" >&2; exit 2; }
[ -n "${SAY:-}" ] && [ -n "${CAM:-}" ] || { echo "look-os.sh: SAY and CAM must be set" >&2; exit 2; }
for n in "$@"; do
  case $n in '' | *[!0-9]*) echo "look-os.sh: $n is not a whole number" >&2; exit 2 ;; esac
done
ask="$1 $2 $3 $4 $5 $6 $((($7 + 3) / 4 > 0 ? ($7 + 3) / 4 : 1))"
[ $# = 11 ] && ask="$ask $(($8 / 2)) $(($9 / 2)) $((${10} / 2)) $((${11} / 2))"
$SAY "usb cam $CAM pixels spot $ask" < /dev/null | tr -d '\r' | awk '
  $1 == "spot" && NF == 8 { printf "spot %d %d %d %d %d %d %d\n", 4 * $2, 2 * $3 + 500, 2 * $4 + 500, 2 * $5, 2 * $6 + 1, 2 * $7, 2 * $8 + 1; said = 1; exit }
  $1 == "none" && NF == 2 { printf "none %d\n", 4 * $2; said = 1; exit }
  END { exit !said }'
