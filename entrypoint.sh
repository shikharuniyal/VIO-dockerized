#!/bin/bash
# Grant write access to all USB device nodes so librealsense can open the RealSense.
# This is needed in Docker Desktop on Windows even with privileged:true because
# the USB device files are created by the host kernel with root-only permissions.
chmod -R a+rw /dev/bus/usb/ 2>/dev/null || true

source /opt/ros/noetic/setup.bash

exec "$@"
