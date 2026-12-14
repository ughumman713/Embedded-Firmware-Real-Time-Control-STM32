#!/usr/bin/env python3
"""
=============================================================================
 arm_control_node.py — Closed-Loop PID Control Engine for Robotic Arm
=============================================================================
 Implements independent PID controllers for Motor A (Base) and Motor B
 (Shoulder) with real-time feedback from STM32 sensor telemetry.

 Features:
   - Dual independent PID controllers with anti-windup
   - Real-time setpoint tracking
   - Runtime PID gain tuning via ROS2 topic
   - Inverse Kinematics
=============================================================================
"""
import sys
import os
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray

# ---- Default Kinematic Parameters ------------------------------------------
L1 = 10.0
L2 = 8.0

def inverse_kinematics(x, y):
    d = math.hypot(x, y)
    r_max = L1 + L2
    r_min = abs(L1 - L2)
    if not (r_min <= d <= r_max):
        return None

    cos_t2 = (x*x + y*y - L1*L1 - L2*L2) / (2.0 * L1 * L2)
    cos_t2 = max(-1.0, min(1.0, cos_t2))
    theta2 = math.acos(cos_t2)

    k1 = L1 + L2 * math.cos(theta2)
    k2 = L2 * math.sin(theta2)
    theta1 = math.atan2(y, x) - math.atan2(k2, k1)

    return math.degrees(theta1), math.degrees(theta2)


# ===========================================================================
#  PID Controller Class
# ===========================================================================
class PIDController:
    """Independent PID controller with anti-windup and derivative filtering."""

    def __init__(self, kp=2.0, ki=0.1, kd=0.05, name="PID"):
        self.name = name
        self.kp = kp
        self.ki = ki
        self.kd = kd

        # Internal state
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.d_filtered = 0.0

        # Limits
        self.output_min = -100.0
        self.output_max = 100.0
        self.integral_min = -50.0
        self.integral_max = 50.0
        self.d_filter_coeff = 0.15

        # Diagnostics
        self.last_error = 0.0
        self.last_output = 0.0
        self.last_p_term = 0.0
        self.last_i_term = 0.0
        self.last_d_term = 0.0

    def compute(self, setpoint, measurement, dt):
        """Compute PID output for one control cycle."""
        if dt <= 0.0:
            return self.last_output

        # Proportional
        error = setpoint - measurement
        p_term = self.kp * error

        # Integral with anti-windup clamping
        self.integral += error * dt
        self.integral = max(self.integral_min, min(self.integral_max, self.integral))
        i_term = self.ki * self.integral

        # Derivative on measurement (avoids setpoint kick)
        d_measurement = (measurement - self.prev_measurement) / dt
        self.d_filtered = (self.d_filtered * (1.0 - self.d_filter_coeff)
                           + d_measurement * self.d_filter_coeff)
        d_term = -self.kd * self.d_filtered

        # Sum and clamp
        output = p_term + i_term + d_term
        output = max(self.output_min, min(self.output_max, output))

        # Store diagnostics
        self.prev_error = error
        self.prev_measurement = measurement
        self.last_error = error
        self.last_output = output
        self.last_p_term = p_term
        self.last_i_term = i_term
        self.last_d_term = d_term

        return output

    def reset(self):
        """Reset all internal state."""
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_measurement = 0.0
        self.d_filtered = 0.0
        self.last_error = 0.0
        self.last_output = 0.0
        self.last_p_term = 0.0
        self.last_i_term = 0.0
        self.last_d_term = 0.0

    def set_gains(self, kp, ki, kd):
        """Update gains and reset integral to prevent windup from stale gains."""
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0


# ===========================================================================
#  Arm Control Node
# ===========================================================================
class ArmControlNode(Node):
    def __init__(self):
        super().__init__("arm_control_node")
        self.get_logger().info("ArmControlNode initialized (Closed-Loop PID Control Engine)")

        # ---- Subscribers ----
        self.sub_joint_targets = self.create_subscription(
            Float32MultiArray, "/arm/joint_targets", self._on_joint_targets, 10
        )
        self.sub_ik_targets = self.create_subscription(
            Float32MultiArray, "/arm/ik_targets", self._on_ik_targets, 10
        )
        self.sub_pwm = self.create_subscription(
            Float32MultiArray, "/arm/pwm", self._on_pwm_feedback, 10
        )
        self.sub_pid_tune = self.create_subscription(
            Float32MultiArray, "/arm/pid_tune", self._on_pid_tune, 10
        )

        # ---- Publishers ----
        self.pub_cmd = self.create_publisher(String, "/arm/command", 10)
        self.pub_joints = self.create_publisher(Float32MultiArray, "/arm/joints", 10)
        self.pub_pid_status = self.create_publisher(Float32MultiArray, "/arm/pid_status", 10)

        # ---- Current State ----
        self.cur_a = 90.0
        self.cur_b = 90.0
        self.target_a = 90.0
        self.target_b = 90.0

        # ---- PID Controllers (one per joint) ----
        self.pid_a = PIDController(kp=2.0, ki=0.1, kd=0.05, name="Motor A (Base)")
        self.pid_b = PIDController(kp=2.0, ki=0.1, kd=0.05, name="Motor B (Shoulder)")
        self.pid_enabled = True

        # ---- Speed Tracking (EMA filtered) ----
        self._prev_pos_a = 90.0
        self._prev_pos_b = 90.0
        self._speed_a_filtered = 0.0
        self._speed_b_filtered = 0.0

        # ---- Control Loop Timing ----
        self.dt = 0.05  # 20 Hz
        self.loop_count = 0
        self.loop_start_time = time.time()
        self.actual_loop_hz = 20.0
        self.pid_timer = self.create_timer(self.dt, self._pid_control_loop)

        # ---- PID Status Publisher Timer (5 Hz) ----
        self.status_timer = self.create_timer(0.2, self._publish_pid_status)

    # ------------------------------------------------------------------
    #  Feedback Reception
    # ------------------------------------------------------------------
    def _on_pwm_feedback(self, msg):
        """Receives actual position from STM32 telemetry: data = [pos_a, pwm_a, pos_b, pwm_b]"""
        if len(msg.data) >= 4:
            self.cur_a = msg.data[0]
            self.cur_b = msg.data[2]

    # ------------------------------------------------------------------
    #  Target Setting
    # ------------------------------------------------------------------
    def _on_joint_targets(self, msg):
        """Receives target angles from GUI: data = [angle_a, angle_b, estop_flag]"""
        if len(msg.data) >= 2:
            self.pid_enabled = True
            tgt_a = max(0.0, min(180.0, msg.data[0]))
            tgt_b = max(0.0, min(180.0, msg.data[1]))
            self.get_logger().info(f"PID Target updated: A={tgt_a:.1f}°, B={tgt_b:.1f}°")

            self.target_a = tgt_a
            self.target_b = tgt_b

    def _on_ik_targets(self, msg):
        """Receives X, Y target coordinates: data = [x, y]"""
        if len(msg.data) >= 2:
            x, y = msg.data[0], msg.data[1]
            angles = inverse_kinematics(x, y)
            if angles is None:
                self.get_logger().warn(f"IK Target ({x:.2f}, {y:.2f}) is UNREACHABLE!")
                self.pub_joints.publish(Float32MultiArray(data=[self.cur_a, self.cur_b]))
                return

            tgt_a, tgt_b = angles
            tgt_a = max(0.0, min(180.0, tgt_a))
            tgt_b = max(0.0, min(180.0, tgt_b))
            self.get_logger().info(f"IK -> PID Target: A={tgt_a:.1f}°, B={tgt_b:.1f}°")

            self.pid_enabled = True
            self.target_a = tgt_a
            self.target_b = tgt_b

    def _on_pid_tune(self, msg):
        """Receives PID gain update: data = [motor_id, kp, ki, kd]"""
        if len(msg.data) >= 4:
            motor_id = int(msg.data[0])
            kp, ki, kd = msg.data[1], msg.data[2], msg.data[3]
            if motor_id == 0:
                self.pid_a.set_gains(kp, ki, kd)
                self.get_logger().info(f"PID A gains updated: Kp={kp}, Ki={ki}, Kd={kd}")
            elif motor_id == 1:
                self.pid_b.set_gains(kp, ki, kd)
                self.get_logger().info(f"PID B gains updated: Kp={kp}, Ki={ki}, Kd={kd}")

    # ------------------------------------------------------------------
    #  PID Control Loop (20 Hz)
    # ------------------------------------------------------------------
    def _pid_control_loop(self):
        if not self.pid_enabled:
            return

        # Measure actual loop frequency
        self.loop_count += 1
        if self.loop_count % 20 == 0:
            elapsed = time.time() - self.loop_start_time
            if elapsed > 0:
                self.actual_loop_hz = 20.0 / elapsed
            self.loop_start_time = time.time()

        # Compute real motor speed (°/s) with EMA filter (α = 0.2)
        raw_speed_a = (self.cur_a - self._prev_pos_a) / self.dt
        raw_speed_b = (self.cur_b - self._prev_pos_b) / self.dt
        self._speed_a_filtered = 0.8 * self._speed_a_filtered + 0.2 * raw_speed_a
        self._speed_b_filtered = 0.8 * self._speed_b_filtered + 0.2 * raw_speed_b
        self._prev_pos_a = self.cur_a
        self._prev_pos_b = self.cur_b

        # Compute PID for Joint A
        effort_a = self.pid_a.compute(self.target_a, self.cur_a, self.dt)

        # Compute PID for Joint B
        effort_b = self.pid_b.compute(self.target_b, self.cur_b, self.dt)

        # Dead-band: avoid UART flooding when settled
        err_a = abs(self.pid_a.last_error)
        err_b = abs(self.pid_b.last_error)
        if err_a < 0.5 and err_b < 0.5 and abs(effort_a) < 0.5 and abs(effort_b) < 0.5:
            return

        # Apply effort as position delta
        cmd_a = max(0.0, min(180.0, self.cur_a + effort_a))
        cmd_b = max(0.0, min(180.0, self.cur_b + effort_b))

        cmd_str = f"$CMD,A{int(cmd_a):03d},B{int(cmd_b):03d},T100"
        self._send_command_string(cmd_str)

    # ------------------------------------------------------------------
    #  PID Status Publisher (5 Hz) — feeds the dashboard
    # ------------------------------------------------------------------
    def _publish_pid_status(self):
        """Publishes PID diagnostics for the GUI to display."""
        data = [
            # Motor A diagnostics (indices 0-9)
            self.pid_a.kp, self.pid_a.ki, self.pid_a.kd,               # 0-2:  gains
            self.pid_a.last_error,                                       # 3:    error
            self.pid_a.last_output,                                      # 4:    PID output
            self.pid_a.last_p_term,                                      # 5:    P term
            self.pid_a.last_i_term,                                      # 6:    I term
            self.pid_a.last_d_term,                                      # 7:    D term
            self.cur_a,                                                  # 8:    current pos
            self.target_a,                                               # 9:    target pos

            # Motor B diagnostics (indices 10-19)
            self.pid_b.kp, self.pid_b.ki, self.pid_b.kd,               # 10-12: gains
            self.pid_b.last_error,                                       # 13:   error
            self.pid_b.last_output,                                      # 14:   PID output
            self.pid_b.last_p_term,                                      # 15:   P term
            self.pid_b.last_i_term,                                      # 16:   I term
            self.pid_b.last_d_term,                                      # 17:   D term
            self.cur_b,                                                  # 18:   current pos
            self.target_b,                                               # 19:   target pos

            # System metrics (indices 20-21)
            self.actual_loop_hz,                                         # 20:   loop frequency
            self.dt * 1000.0,                                            # 21:   sampling time ms

            # Motor speed (indices 22-23)
            self._speed_a_filtered,                                      # 22:   speed A (°/s)
            self._speed_b_filtered,                                      # 23:   speed B (°/s)
        ]
        self.pub_pid_status.publish(Float32MultiArray(data=data))

    # ------------------------------------------------------------------
    #  UART Command Sender
    # ------------------------------------------------------------------
    def _send_command_string(self, cmd_str):
        msg = String(data=cmd_str)
        self.pub_cmd.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArmControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
