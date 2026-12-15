#!/bin/bash

ros2 topic pub -r 2 /project_cube visualization_msgs/msg/Marker "{
  header: {frame_id: 'base_link'},
  ns: 'project_cube',
  id: 0,
  type: 1,
  action: 0,
  pose: {
    position: {x: 0.6, y: 0.1, z: 0.065},
    orientation: {w: 1.0}
  },
  scale: {x: 0.13, y: 0.13, z: 0.13},
  color: {r: 1.0, g: 0.5, b: 0.0, a: 1.0}
}"
