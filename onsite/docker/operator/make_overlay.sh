#!/usr/bin/env bash
# Lite mode without building an image: download rviz2 + compressed_image_transport .debs (~150 KB) and
# extract them into $OPERATOR_DATA/overlay. Everything else RViz2 needs is already in the base image.
#   docker/operator/make_overlay.sh
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/run_lib.sh"
docker_ok
mkdir -p "$OPERATOR_DATA/debs" "$OPERATOR_DATA/overlay"
docker run --rm -u 0 --tmpfs /tmp --log-driver none -v "$OPERATOR_DATA:/w" --entrypoint bash "$OPERATOR_BASE" -c '
  set -e
  sed -i -E "s#https?://(archive|security)\.ubuntu\.com/ubuntu/#http://mirror.yandex.ru/ubuntu/#" /etc/apt/sources.list
  mkdir -p /tmp/lists/partial
  apt-get -o Dir::State::Lists=/tmp/lists -o Dir::Cache=/tmp -o APT::Sandbox::User=root update -q >/dev/null
  cd /w/debs && apt-get -o Dir::State::Lists=/tmp/lists -o Dir::Cache=/tmp -o APT::Sandbox::User=root download \
      ros-humble-rviz2 ros-humble-compressed-image-transport
  for d in /w/debs/*.deb; do dpkg -x "$d" /w/overlay; done
  ls -la /w/overlay/opt/ros/humble/lib/rviz2/rviz2 /w/overlay/opt/ros/humble/lib/libcompressed_image_transport.so'
