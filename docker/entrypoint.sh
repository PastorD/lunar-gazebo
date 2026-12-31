#!/bin/bash
set -e
# A host UID mounted into the container may have no passwd entry.
if [[ ! -w "$HOME" ]]; then
    HOME="$(mktemp -d)"
    export HOME
fi
source "/opt/ros/$ROS_DISTRO/setup.bash"
source /opt/lunar/local_setup.bash
exec "$@"
