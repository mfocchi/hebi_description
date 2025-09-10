#!/bin/bash

i_option=false
while getopts "::ih" option; do
  case $option in
    i)
      i_option=true
      ;;
    *)
      echo "Usage: loco-run <package_name> <controller_name> [-i]"
      exit 1
      ;;
  esac
done

package_name=$1
controller_name=$2

cp $LOCOSIM_DIR/robot_descriptions/$package_name/controller/* $LOCOSIM_DIR/robot_control/base_controllers
catkin build $package_name

if [ i_option ]; then
    python3 -i $LOCOSIM_DIR/robot_control/base_controllers/$controller_name
else 
    python3 $LOCOSIM_DIR/robot_control/base_controllers/$controller_name
fi