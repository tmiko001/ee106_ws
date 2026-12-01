#!/usr/bin/env python3

from math import pi, sqrt, atan2, cos, sin
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Pose2D
from tf_transformations import euler_from_quaternion
import time
import threading

class Controller:
    def __init__(self, P=0.0, D=0.0, set_point=0):
        self.Kp = P
        self.Kd = D
        self.set_point = set_point # reference (desired value)
        self.previous_error = 0

    def update(self, current_value):
        error = atan2(sin(self.set_point - current_value), cos(self.set_point - current_value))
        error_change = atan2(sin(error - self.previous_error), cos(error - self.previous_error))
        P_term = self.Kp * error
        D_term = self.Kd * error_change
        self.previous_error = error
        return P_term + D_term

    def setPoint(self, set_point):
        self.set_point = set_point
        self.previous_error = 0

    def setPD(self, P=0.0, D=0.0):
        self.Kp = P
        self.Kd = D

class Turtlebot(Node):
    def __init__(self):
        super().__init__("turtlebot_move")
        self.get_logger().info("Press Ctrl + C to terminate")
        self.vel_pub = self.create_publisher(Twist, "cmd_vel_unstamped", 10)


        # subscribe to odometry
        self.pose = Pose2D()
        self.linear_vel = 0.0
        self.odom_time = 0.0
        self.odom_received_at = 0.0
        self.odom_ready = threading.Event()
        self.logging_counter = 0
        self.trajectory = list()
        self.odom_sub = self.create_subscription(Odometry, "odom", self.odom_callback, 10)
        self.controller = Controller()



    def run(self):
        waypoints = [[0.5, 0], [0.5, -0.5], [1, -0.5], [1, 0], [1, 0.5],\
                      [1.5, 0.5], [1.5, 0], [1.5, -0.5], [1, -0.5], [1, 0],\
                      [1, 0.5], [0.5, 0.5], [0.5, 0], [0, 0], [0, 0]]
        for i in range(len(waypoints)-1):
            self.move_to_point(waypoints[i], waypoints[i+1])


    def move_to_point(self, current_waypoint, next_waypoint):
        T = 1.5
        time_step = 0.01
        start_velocity = [
            self.linear_vel * cos(self.pose.theta),
            self.linear_vel * sin(self.pose.theta),
        ]
        x_coefficients = self.polynomial_time_scaling_3rd_order(
            self.pose.x, start_velocity[0], current_waypoint[0], 0.0, T
        )
        y_coefficients = self.polynomial_time_scaling_3rd_order(
            self.pose.y, start_velocity[1], current_waypoint[1], 0.0, T
        )

        self.controller.setPD(P=5.0, D=5.0)
        self.controller.setPoint(self.pose.theta)
        start_time = self.odom_time
        while rclpy.ok():
            if time.monotonic() - self.odom_received_at > 10:
                raise RuntimeError("Odometry stopped updating")
            elapsed = self.odom_time - start_time
            if elapsed < 0:
                raise RuntimeError("Odometry time moved backwards")
            if elapsed > 15:
                raise RuntimeError("Failed to reach waypoint: " + str(current_waypoint))
            t = min(elapsed, T)
            x = x_coefficients[0] + x_coefficients[1] * t + x_coefficients[2] * t**2 + x_coefficients[3] * t**3
            y = y_coefficients[0] + y_coefficients[1] * t + y_coefficients[2] * t**2 + y_coefficients[3] * t**3
            v_x = x_coefficients[1] + 2 * x_coefficients[2] * t + 3 * x_coefficients[3] * t**2
            v_y = y_coefficients[1] + 2 * y_coefficients[2] * t + 3 * y_coefficients[3] * t**2
            v_x += 2.0 * (x - self.pose.x)
            v_y += 2.0 * (y - self.pose.y)

            velocity = Twist()
            speed = sqrt(v_x**2 + v_y**2)
            if speed > 1e-6:
                self.controller.set_point = atan2(v_y, v_x)
                heading_error = self.controller.set_point - self.pose.theta
                velocity.linear.x = min(speed, 0.3) * max(0.0, cos(heading_error))
                velocity.angular.z = self.controller.update(self.pose.theta)
            self.vel_pub.publish(velocity)
            if t >= T and sqrt((self.pose.x - current_waypoint[0])**2 +
                               (self.pose.y - current_waypoint[1])**2) < 0.04:
                break
            time.sleep(time_step)


    def polynomial_time_scaling_3rd_order(self, p_start, v_start, p_end, v_end, T):
        # input: p,v: position and velocity of start/end point
        #        T: the desired time to complete this segment of trajectory (in second)
        # output: the coefficients of this polynomial
        matrix = np.array([
            [1, 0, 0, 0],
            [1, T, T**2, T**3],
            [0, 1, 0, 0],
            [0, 1, 2 * T, 3 * T**2],
        ])
        boundary_conditions = np.array([p_start, p_end, v_start, v_end])
        return np.linalg.solve(matrix, boundary_conditions)


    def odom_callback(self, msg):
        # get pose = (x, y, theta) from odometry topic
        quarternion = [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,\
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
        (roll, pitch, yaw) = euler_from_quaternion(quarternion)
        self.pose.theta = yaw
        self.pose.x = msg.pose.pose.position.x
        self.pose.y = msg.pose.pose.position.y
        self.linear_vel = msg.twist.twist.linear.x
        self.odom_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.odom_received_at = time.monotonic()
        self.odom_ready.set()

        # logging once every 100 times (Gazebo runs at 1000Hz; we save it at 10Hz)
        self.logging_counter += 1
        if self.logging_counter == 10:
            self.logging_counter = 0
            self.trajectory.append([self.pose.x, self.pose.y])  # save trajectory
            self.get_logger().info("odom: x=" + str(self.pose.x) +\
                ";  y=" + str(self.pose.y) + ";  theta=" + str(yaw))


def main(args = None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    
    # Create the publisher node
    turtlebot_node = Turtlebot()
    
    # Spin so that the node is busy processing
    # while no exceptions are encountered and ROS
    # is executing
    # For this lab - spin rclpy on separate thread
    executor = SingleThreadedExecutor()
    executor.add_node(turtlebot_node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    
    try:
        if not turtlebot_node.odom_ready.wait(timeout=10):
            raise RuntimeError("No odometry received")
        turtlebot_node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            turtlebot_node.vel_pub.publish(Twist())
        executor.shutdown()
        thread.join()
        np.savetxt('trajectory.csv', np.array(turtlebot_node.trajectory), fmt='%f', delimiter=',')
        turtlebot_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()