#!/usr/bin/env bash
#
# Turn a phone clip, a screencast or a blurred intermediate into the WebM the
# book embeds, plus a poster image for it.
#
#   scripts/media/video.sh IN OUT.webm [options]
#
#   --ss T        start at T (seconds or hh:mm:ss)
#   --to T        stop at T (in IN's time)
#   --speed X     play X times faster (2 = half the duration); drops audio
#   --width W     scale to W px wide, keeping the aspect (default 1280)
#   --fps F       output frame rate (default 15 for --speed > 1, else 24)
#   --crf C       VP9 quality, higher is smaller (default 36)
#   --crop W:H:X:Y  crop before scaling (ffmpeg crop syntax)
#   --audio       keep the audio track (default: none; the book's clips autoplay muted)
#
# Writes OUT.webm and OUT.poster.webp (a frame from the middle).
#
# Size policy (docs in scripts/media/README.md): a clip committed to the repo
# stays under ~5 MB; anything larger goes to the book's `media` GitHub release
# and the page links that URL.
#
# The settings that matter, and why:
#   VP9, two-pass   the only codec in WebM the whole browser list plays; two
#                   passes because one-pass CRF on phone footage overshoots.
#   fps pinned      phone and GNOME recordings carry variable frame rates, and
#                   an encoder will otherwise duplicate frames up to the timebase.
#   no audio        the pages play clips muted and looping; audio is weight and
#                   sometimes conversation.
set -euo pipefail

in=$1 out=$2; shift 2
ss="" to="" speed=1 width=1280 fps="" crf=36 crop="" audio=0
while [ $# -gt 0 ]; do
    case $1 in
        --ss) ss=$2; shift ;;
        --to) to=$2; shift ;;
        --speed) speed=$2; shift ;;
        --width) width=$2; shift ;;
        --fps) fps=$2; shift ;;
        --crf) crf=$2; shift ;;
        --crop) crop=$2; shift ;;
        --audio) audio=1 ;;
        *) echo "video.sh: unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
if [ -z "$fps" ]; then
    if awk "BEGIN{exit !($speed > 1)}"; then fps=15; else fps=24; fi
fi

ff=(ffmpeg -hide_banner -loglevel error -y)
seek=()
[ -n "$ss" ] && seek+=(-ss "$ss")
[ -n "$to" ] && seek+=(-to "$to")

vf=""
[ -n "$crop" ] && vf="crop=$crop,"
vf+="setpts=PTS/$speed,fps=$fps,scale=$width:-2:flags=lanczos,format=yuv420p"

a=(-an)
if [ "$audio" = 1 ] && awk "BEGIN{exit !($speed == 1)}"; then a=(-c:a libopus -b:a 64k); fi

log=$(mktemp -d)
trap 'rm -rf "$log"' EXIT
common=(-c:v libvpx-vp9 -b:v 0 -crf "$crf" -row-mt 1 -tile-columns 2 -deadline good -cpu-used 2)
"${ff[@]}" "${seek[@]}" -i "$in" -vf "$vf" "${common[@]}" -pass 1 -passlogfile "$log/p" -an -f null /dev/null
"${ff[@]}" "${seek[@]}" -i "$in" -vf "$vf" "${common[@]}" -pass 2 -passlogfile "$log/p" "${a[@]}" "$out"

# The poster: the frame at the middle of the output.
dur=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$out")
"${ff[@]}" -ss "$(awk "BEGIN{print $dur/2}")" -i "$out" -frames:v 1 -c:v libwebp -quality 80 "${out%.webm}.poster.webp"

size=$(du -h "$out" | cut -f1)
printf '%s: %.1f s, %s\n' "$out" "$dur" "$size"
