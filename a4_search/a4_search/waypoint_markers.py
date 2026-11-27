"""Starter helper; the coordinator decides when to publish each snapshot."""

from visualization_msgs.msg import Marker, MarkerArray


def make_waypoint_markers(waypoints, current_index, stamp):
    """Build a complete snapshot; None means no waypoint is active."""
    result = MarkerArray()
    clear = Marker()
    clear.header.frame_id = 'map'
    clear.header.stamp = stamp
    clear.action = Marker.DELETEALL
    result.markers.append(clear)  # This topic belongs to waypoint markers only.
    for index, waypoint in enumerate(waypoints):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = stamp
        marker.ns = 'a4_waypoints'
        marker.id = index
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = waypoint.pose
        marker.scale.x, marker.scale.y, marker.scale.z = 0.45, 0.12, 0.12
        marker.color.r = 1.0
        marker.color.g = 0.5 if index == current_index else 1.0
        marker.color.b = 0.0 if index == current_index else 1.0
        marker.color.a = 1.0
        result.markers.append(marker)
    return result
