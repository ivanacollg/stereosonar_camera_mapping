#!/usr/bin/env bash
set -e
. /opt/ros/noetic/setup.bash
. /ws/devel/setup.bash
exec "$@"
