#!/usr/bin/env bash
# Source in every terminal. Detect installed ROS rather than guessing a distro.
rm_source_ros() {
    local rm_ros_setup
    local -a rm_ros_setups
    if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
        rm_ros_setup="/opt/ros/${ROS_DISTRO}/setup.bash"
    else
        shopt -s nullglob
        rm_ros_setups=(/opt/ros/*/setup.bash)
        shopt -u nullglob
        if [[ ${#rm_ros_setups[@]} -ne 1 ]]; then
            echo "Source your working ROS 2 distribution first. Found ${#rm_ros_setups[@]} installations under /opt/ros."
            return 1
        fi
        rm_ros_setup="${rm_ros_setups[0]}"
    fi
    source "$rm_ros_setup" || return 1
    if [[ -n "${RM_ROS_WORKSPACE:-}" ]]; then
        if [[ ! -f "$RM_ROS_WORKSPACE/install/setup.bash" ]]; then
            echo "No install/setup.bash in RM_ROS_WORKSPACE=$RM_ROS_WORKSPACE"
            return 1
        fi
        source "$RM_ROS_WORKSPACE/install/setup.bash" || return 1
    elif [[ -f "$HOME/ros2_ws/install/setup.bash" ]]; then
        source "$HOME/ros2_ws/install/setup.bash" || return 1
    fi
    echo "ROS distribution: $ROS_DISTRO"
    python3 -c 'import rclpy; print("ROS Python import: OK")' || return 1
}
rm_source_ros
