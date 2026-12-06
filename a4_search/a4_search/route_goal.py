#!/usr/bin/env python3
"""Print a SearchForTag goal (YAML) from a route file, for `ros2 action send_goal`.

Usage:
  ros2 action send_goal --feedback /search_for_tag a4_interfaces/action/SearchForTag \
      "$(ros2 run a4_search route_goal found_route.yaml)"

A bare file name is looked up in the installed a4_search/config directory.
"""

import math
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: route_goal <route.yaml>')
    path = sys.argv[1]
    if not os.path.exists(path):
        path = os.path.join(get_package_share_directory('a4_search'), 'config', path)
    with open(path) as f:
        route = yaml.safe_load(f)
    frame = route.get('frame_id', 'map')
    poses = []
    for wp in route['waypoints']:
        yaw = float(wp.get('yaw', 0.0))
        poses.append(
            f"{{header: {{frame_id: {frame}}}, pose: {{position: {{x: {float(wp['x'])}, "
            f"y: {float(wp['y'])}, z: 0.0}}, orientation: {{x: 0.0, y: 0.0, "
            f"z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}}}}}")
    print('{waypoints: [' + ', '.join(poses) + ']}')


if __name__ == '__main__':
    main()
