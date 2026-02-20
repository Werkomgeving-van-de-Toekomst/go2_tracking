#!/bin/bash
# Start UWB Tracker
# Options:
#   --auto    Start tracking immediately (don't wait for app)

cd /home/unitree/sdk2_tracking/build
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH

# Default to auto mode
./uwb_tracker enP8p1s0 --auto "$@"
