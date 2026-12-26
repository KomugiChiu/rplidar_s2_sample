#!/usr/bin/env bash
# Requires Node.js with @napi-rs/canvas, Noto Sans CJK TC and FFmpeg.
set -eo pipefail
cd "$(dirname "$0")"
node scene.cjs | ffmpeg -y -loglevel error -f rawvideo -pixel_format rgba -video_size 1920x1080 -framerate 30 -i pipe:0 -c:v libx264 -preset veryfast -crf 16 -pix_fmt yuv420p -movflags +faststart warehouse.zh-TW.mp4
