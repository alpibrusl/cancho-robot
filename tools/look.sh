#!/bin/sh
# One picture from a camera, straight into spot: nothing is written to a file.
# SPOT=<spot built for this machine> [CAMERA=/dev/videoN] look.sh <ylo> <yhi> <ulo> <uhi> <vlo> <vhi> <least> [<xlo> <xhi> <top> <bottom>]
# CAMERA is the front camera, /dev/video0, unless said (the tower's head camera, cancho-os docs/rounds.md round 6; the
# gripper's, docs/gripper.md section 12).
ffmpeg -loglevel error -f v4l2 -input_format yuyv422 -video_size 640x480 -i "${CAMERA:-/dev/video0}" -vf "select=gte(n\,15)" -frames:v 1 -f rawvideo -pix_fmt yuyv422 - | "${SPOT:-$HOME/spot/spot}" 640 480 "$@"
