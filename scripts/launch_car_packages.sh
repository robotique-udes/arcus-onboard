#!/bin/bash
# Start the Arcus 3D car (same steps as arcus-vesc's launch_car_packages.sh).
# What starts is set in arcus_onboard_bringup/config/arcus.yaml. Extra arguments override it
# for one run, e.g.: ./launch_car_packages.sh localize:=true
echo "Setting permissions on /dev/ttyACM0..."
sudo chmod 777 /dev/ttyACM0
sudo nmcli con modify "ARCUS-5Ghz" 802-11-wireless.powersave "2"

echo "Launching packages..."
ros2 launch arcus_onboard_bringup onboard.launch.py "$@"
