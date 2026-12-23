#!/usr/bin/env bash
# Web encode of the indoor course run video: stabilised, 30 fps, no audio, at SIZE
# (SIZE=W:H, default 960:540, the source's own size: never upscale a web encode).
#   indoor-course-run.webm  VP9, two-pass, constrained quality. WebM because the book
#                           publishes .webm and keeps .mp4 sources off the site
#                           (mkdocs.yml, exclude plugin).
#   indoor-course-run.jpg   poster frame
# GPU where it helps: NVDEC decodes an HEVC source and NVENC writes the
# near-lossless stabilised intermediate. vidstab and libvpx run on the CPU.
# The 422 MB phone original is not committed; pass its path as the first argument.
set -euo pipefail
IN=$(realpath "${1:?usage: transcode.sh PHONE_ORIGINAL.mp4 [OUT]}")
cd "$(dirname "$0")"
OUT=${2:-indoor-course-run}
# NVDEC for the phone's HEVC; this ffmpeg (4.4) fails to set it up for some H.264 sources
# on a current GPU, so those decode on the CPU.
DEC=()
[ "$(ffprobe -v error -select_streams v:0 -show_entries stream=codec_name -of csv=p=0 "$IN")" = hevc ] && DEC=(-hwaccel cuda)
ffmpeg -v error -y ${DEC[@]+"${DEC[@]}"} -i "$IN" -vf "vidstabdetect=shakiness=6:accuracy=15:result=stab.trf" -f null -
STAB="vidstabtransform=input=stab.trf:smoothing=20:zoom=4:optzoom=0,unsharp=5:5:0.6:3:3:0.0"
VF="scale=${SIZE:-960:540}:flags=lanczos,fps=30,format=yuv420p"
ffmpeg -v error -y ${DEC[@]+"${DEC[@]}"} -i "$IN" -vf "$STAB,$VF" -an \
    -c:v h264_nvenc -preset slow -rc constqp -qp 12 stab.mkv
for p in 1 2; do
  ffmpeg -v error -y -i stab.mkv -an -c:v libvpx-vp9 -b:v 1M -crf 38 -row-mt 1 -tile-columns 1 \
      -deadline good -cpu-used 2 -g 150 -pass $p -passlogfile vp9 \
      $([ $p = 1 ] && echo "-f null /dev/null" || echo "$OUT.webm")
done
ffmpeg -v error -y -ss 20 -i stab.mkv -frames:v 1 -q:v 3 "$OUT.jpg"
rm -f stab.trf stab.mkv vp9-0.log
ls -la "$OUT".*
