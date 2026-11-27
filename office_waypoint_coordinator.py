#!/usr/bin/python

import rclpy
from rclpy.node import Node

import numpy as np
from geometry_msgs.msg import Twist
from rse_msgs.msg import Flbr

class WaypointCoordinator:
    def __init__(self, stations):
        self.stations = stations
        self.index = 0
        self.state = "IDLE"
        self.goal_handle = None
        self.dwell_seconds = 3.0
        self.depart_after = None
        create_periodic_timer(0.1, self.on_tick)

    def start_route(self):
        if self.state != "IDLE":
            return
        self.send_current_goal()

    def send_current_goal(self):
        if self.index == len(self.stations):
            self.state = "COMPLETE"
            report("Route complete")
            return
        station = self.stations[self.index]
        self.state = "WAITING_ACCEPTANCE"
        report(f"Sending goal to station {station}")
        send_goal_async(station, self.on_goal_response, on_feedback=self.on_goal_feedback)
        
    def on_goal_response(self, goal_handle):
        if not goal_handle.accepted:
            self.state = "FAILED"
            report("Goal rejected; route stopped")
            self.state = "IDLE"
            return
        self.goal_handle = goal_handle
        self.state = "NAVIGATING"
        report("Goal accepted, moving to station")
        get_result_async(goal_handle, on_result=self.on_navigation_result)

    def on_goal_feedback(self, feedback):
        report(f"Distance remaining: " f"{feedback.distance_remaining}")

    def on_navigation_result(self, result):
        self.goal_handle = None
        if status != "SUCCEEDED":
            self.state = "FAILED"
            report("Navigation ended: {status}")
            return

        station = self.stations[self.index]
        report(f"Arrived at station {station}")
        self.state = "DWELLING"
        self.depart_after = now_ros_seconds() + self.dwell_seconds

    def on_tick(self):
        if self.state != "DWELLING":
            return
        if now_ros_seconds() < self.depart_after:
            return
        self.departy_after = None
        self.index += 1
        self.send_current_goal()

    cooridinator = WaypointCoordinator(stations=stations)
    coordinator.start_route()
    run_event_loop()