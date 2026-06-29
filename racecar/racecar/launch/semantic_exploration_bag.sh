#!/bin/bash -e

outpath=/home/xavier/Desktop/racecar_ws/src/erl_racecar/racecar/bagfiles/exp

if [[ -n "$outpath" ]]; then
  echo "Saving rosbag to $outpath"
  rosbag record -o "$outpath" /camera/color/image_rect_color \
  /occupancy_map_2D \
  /octomap_full \
  /segnet/overlay \
  /tf \
  /tf_static

else 
  echo "Saving rosbag to default location: /home/xavier/Desktop/racecar_ws/src/erl_racecar/racecar/bagfiles"
  rosbag record -o "/home/xavier/Desktop/racecar_ws/src/erl_racecar/racecar/bagfiles" /camera/color/image_rect_color \
  /occupancy_map_2D \
  /octomap_full \
  /segnet/overlay \
  /tf \
  /tf_static

fi

