#!/bin/bash
# Stop every ROS process in the stack container (keeps the container and its build).
NAME=${STACK_NAME:-onsite-gazebo}
docker exec "$NAME" bash -c 'pkill -INT -f "ros2 launch|ros2 run|ros2 bag" ; sleep 8; pkill -KILL -f "/tmp/ws/install|/opt/ros/humble" ; true' 2>/dev/null
echo "stack processes stopped"
