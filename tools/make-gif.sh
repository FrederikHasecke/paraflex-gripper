#!/usr/bin/env bash
# Convert a video clip into a README-friendly looping GIF.
#
# Usage: tools/make-gif.sh INPUT.mp4 OUTPUT.gif [WIDTH] [FPS] [START] [DURATION]
#   WIDTH     output width in px       (default 720; use 480 for use-case clips)
#   FPS       frames per second        (default 12)
#   START     start offset, e.g. 3.5   (default 0)
#   DURATION  clip length in seconds   (default: whole clip)
#
# Example: tools/make-gif.sh raw/strawberry.mp4 media/images/usecase-fragile.gif 480 12 2 7
#
# Aim for <= 8 MB. If the GIF is too big, lower WIDTH or FPS, or shorten DURATION.
set -euo pipefail

if [[ $# -lt 2 ]]; then
  sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
  exit 1
fi

in=$1 out=$2 width=${3:-720} fps=${4:-12} start=${5:-0} dur=${6:-}
command -v ffmpeg >/dev/null || { echo "ffmpeg not found" >&2; exit 1; }

trim=(-ss "$start")
[[ -n $dur ]] && trim+=(-t "$dur")

filters="fps=${fps},scale=${width}:-2:flags=lanczos"
ffmpeg -hide_banner -loglevel error -y "${trim[@]}" -i "$in" \
  -vf "${filters},split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" \
  -loop 0 "$out"

size=$(du -h "$out" | cut -f1)
bytes=$(stat -c %s "$out" 2>/dev/null || stat -f %z "$out")
echo "Wrote $out ($size)"
if (( bytes > 8 * 1024 * 1024 )); then
  echo "Warning: larger than 8 MB; GitHub may not render it inline. Lower WIDTH or FPS, or shorten DURATION." >&2
fi
