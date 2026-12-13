#!/bin/sh
# One picture from a camera, straight into spot: nothing is written to a file.
# SPOT=<spot built for this machine> CAMERA=<device, the front camera's /dev/video0> look.sh <ylo> <yhi> <ulo> <uhi> <vlo> <vhi> <least>
ffmpeg -loglevel error -f v4l2 -input_format yuyv422 -video_size 640x480 -i "${CAMERA:-/dev/video0}" -vf "select=gte(n\,15)" -frames:v 1 -f rawvideo -pix_fmt yuyv422 - | "${SPOT:-$HOME/spot/spot}" 640 480 "$@"
