source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-80}
export GAZEBO_MODEL_DATABASE_URI="" TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH="$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models"
export GAZEBO_MASTER_URI=http://127.0.0.1:$((14000+ROS_DOMAIN_ID))
