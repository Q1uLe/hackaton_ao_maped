#!/bin/bash
# Run a command inside the stack container with ROS + the workspace sourced.
#   bash onsite/gazebo/scripts/in_stack.sh 'ros2 topic list'
NAME=${STACK_NAME:-onsite-gazebo}
exec docker exec ${DOCKER_EXEC_OPTS:-} "$NAME" bash -c "source /opt/ros/humble/setup.bash && source /tmp/ws/install/setup.bash && $*"
