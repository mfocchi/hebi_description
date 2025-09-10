#!/bin/bash

cp controller/* $LOCOSIM_DIR/robot_control/base_controllers

cp -r worlds/* $LOCOSIM_DIR/ros_impedance_controller/worlds

catkin build ros_impedance_controller hebi_description

python3 $LOCOSIM_DIR/robot_control/base_controllers/hebi_controller.py