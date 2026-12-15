#!/usr/bin/env bash
# Start a launch file of this package under a virtual display, check that it
# comes up, then stop it.
#
# Usage: smoke_test.sh display   RViz view: joint_states for every joint, rviz2 running
#        smoke_test.sh gazebo    Gazebo: both controllers active, joint_states for every joint
#
# Expects the workspace to be sourced and the expanded URDF in $URDF_FILE.
set -u

mode=$1
pkg=CRHand_URDF_description
log=${LOG_DIR:-/tmp/ci_logs}/$mode.log
mkdir -p "$(dirname "$log")"
here=$(cd "$(dirname "$0")" && pwd)

case $mode in
  display) launch_file=display.launch.py; launch_args=(gui:=False) ;;
  gazebo)  launch_file=gazebo.launch.py;  launch_args=() ;;
  *) echo "unknown mode $mode"; exit 2 ;;
esac

# Own session, so the whole process group can be stopped at the end.
setsid xvfb-run -a -s '-screen 0 1280x1024x24' \
  ros2 launch "$pkg" "$launch_file" "${launch_args[@]}" > "$log" 2>&1 &
launch_pid=$!

result=0
fail() { echo "FAIL: $*"; result=1; }
# is_active <controller>: the controller's line in controllers.txt says active
# (and not inactive). Colour codes are removed first; Humble prints them.
is_active() {
  sed 's/\x1b\[[0-9;]*m//g' controllers.txt | grep -E "^ *$1 " | grep -v inactive | grep -q active
}

if [ "$mode" = display ]; then
  python3 "$here/wait_for_joint_states.py" "$URDF_FILE" 90 || fail "joint_states"
  sleep 5
  pgrep -x rviz2 > /dev/null || fail "rviz2 is not running"
else
  # The controllers start only after the hand has been spawned in Gazebo.
  active=0
  for _ in $(seq 1 12); do
    if timeout 20 ros2 control list_controllers 2> /dev/null > controllers.txt &&
       is_active joint_state_broadcaster && is_active joint_trajectory_controller; then
      active=1
      break
    fi
    sleep 5
  done  # 12 tries of up to 25 s
  cat controllers.txt 2> /dev/null || true
  [ "$active" = 1 ] || fail "controllers did not become active within about 5 minutes"
  if [ "$active" = 1 ]; then
    python3 "$here/wait_for_joint_states.py" "$URDF_FILE" 60 || fail "joint_states"
    sleep 10
    timeout 20 ros2 node list | grep -q cr_hand_coupling || fail "cr_hand_coupling is not running"
  fi
fi

if grep -q 'process has died' "$log"; then
  fail "a process died"
fi

kill -TERM -- "-$launch_pid" 2> /dev/null || true
sleep 10
kill -KILL -- "-$launch_pid" 2> /dev/null || true

echo "----- launch log ($mode) -----"
tail -n 200 "$log"
exit $result
