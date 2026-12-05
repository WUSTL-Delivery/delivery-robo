#!/usr/bin/env bash
# Starts the robot stack from the runtime image, configured like startup.sh: robot_config.yaml,
# shadowed by robot_config.local.yaml, from deployment/ mounted at $REPO/deployment. No git pull or
# colcon build: the image already holds the built workspace. Arguments replace the launch, e.g.
# `docker compose run --rm robot ros2 topic list`.
set -euo pipefail
set +u  # the ROS setup files read unset variables
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
set -u

config="$REPO/deployment/robot_config.yaml"
[ -f "$REPO/deployment/robot_config.local.yaml" ] && config="$REPO/deployment/robot_config.local.yaml"
config="${ROBOT_CONFIG:-$config}"
cfg() { sed -n "s/^[[:space:]]*$1:[[:space:]]*\([^#]*\).*/\1/p" "$config" 2>/dev/null | head -n1 | xargs; }

domain=$(cfg ros_domain_id)
[ -n "$domain" ] && export ROS_DOMAIN_ID="$domain"
[ $# -gt 0 ] && exec "$@"

# As in startup.sh, a missing or invalid value falls back to its default, so a typo starts the
# default stack instead of failing the launch (and restarting in a loop).
pick() {  # pick <key> <default> <allowed...>
  local key=$1 default=$2 value
  value=$(cfg "$key")
  shift 2
  for allowed in "$@"; do [ "$value" = "$allowed" ] && { echo "$value"; return; }; done
  [ -n "$value" ] && echo "robot-entrypoint: $key must be one of: $*; got '$value', using $default" >&2
  echo "$default"
}
mode=$(pick mode teleop teleop autonomous autonomy)
nav2=$(pick nav2 false true false)
nav2_sources=$(pick nav2_sources auto auto fused separate lidar none)
lidar=$(pick lidar true true false)
realsense=$(pick realsense true true false)
obstacle_guard=$(pick obstacle_guard true true false)
robot_id=$(cfg robot_id) api_url=$(cfg api_url)
echo "robot-entrypoint: $config mode=$mode nav2=$nav2 nav2_sources=$nav2_sources lidar=$lidar" \
     "realsense=$realsense obstacle_guard=$obstacle_guard image=$GIT_SHA"
# An empty api_url is left out, so master_launch's default applies (as in startup.sh).
exec ros2 launch my_bringup master_launch.py "mode:=$mode" sim:=false "nav2:=$nav2" \
  "nav2_sources:=$nav2_sources" "lidar:=$lidar" "realsense:=$realsense" \
  "obstacle_guard:=$obstacle_guard" "robot_id:=${robot_id:-robo-1}" \
  ${api_url:+"api_url:=${api_url%/}"}
