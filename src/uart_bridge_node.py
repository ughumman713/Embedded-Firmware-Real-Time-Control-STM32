#!/usr/bin/env python3
import sys
import os
import socket
import threading
import time

# pyrefly: ignore [missing-import]
import rclpy
# pyrefly: ignore [missing-import]
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray

RENODE_HOST = "127.0.0.1"
RENODE_PORT = 1235

class UARTBridgeNode(Node):
    def __init__(self):
        super().__init__("uart_bridge_node")
        self.get_logger().info("UARTBridgeNode starting - attempting connection to Renode TCP :1235")

        # Publishers
        self.pub_status = self.create_publisher(String, "/arm/status", 10)
        self.pub_pwm = self.create_publisher(Float32MultiArray, "/arm/pwm", 10)
        self.pub_logs = self.create_publisher(String, "/arm/logs", 10)

        # Subscriber
        self.sub_cmd = self.create_subscription(
            String, "/arm/command", self._on_command_received, 10
        )

        # TCP Client Socket for Renode UART
        self.sock = None
        self.running = False
        self._connect_to_renode()

    def _connect_to_renode(self):
        retries = 5
        while retries > 0:
            try:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.sock.connect((RENODE_HOST, RENODE_PORT))
                self.sock.settimeout(1.0)
                self.running = True
                self.get_logger().info("Successfully connected to Renode UART at TCP :1235")
                # Spawn background RX reader thread
                threading.Thread(target=self._rx_loop, daemon=True).start()
                break
            except Exception as e:
                self.get_logger().warn(f"Connection to Renode TCP failed: {e}. Retrying in 2 seconds...")
                retries -= 1
                time.sleep(2.0)
        
        if not self.running:
            self.get_logger().error("Failed to connect to Renode UART after multiple retries.")

    def _rx_loop(self):
        buf = ""
        while self.running:
            try:
                # pyrefly: ignore [missing-attribute]
                data = self.sock.recv(1024)
                if not data:
                    self.get_logger().error("Renode connection closed by remote host.")
                    break
                
                buf += data.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    
                    self._process_uart_rx(line)
            except socket.timeout:
                continue
            except Exception as e:
                self.get_logger().error(f"Error in UART RX loop: {e}")
                break

        self.running = False
        self.pub_logs.publish(String(data="[ROS2 Bridge] Connection to Renode lost."))

    def _process_uart_rx(self, line):
        # Publish every raw line to /arm/logs if it looks like a log,
        # or /arm/status if it is a packet
        
        if line.startswith("$SNS,"):
            # Parse telemetry packet
            self.pub_status.publish(String(data=line))
            
            # Format: $SNS,A090,B090,SA000,SB000,LA005,LB006,TA25,TB25,ST0
            try:
                parts = line[5:].split(",")
                pos_a = 90
                pos_b = 90
                for p in parts:
                    if p.startswith("A"):
                        pos_a = int(p[1:])
                    elif p.startswith("B"):
                        pos_b = int(p[1:])
                
                # Reconstruct PWM in microseconds (0 deg -> 1000 us, 180 deg -> 2000 us)
                pwm_a = 1000.0 + (pos_a * 1000.0) / 180.0
                pwm_b = 1000.0 + (pos_b * 1000.0) / 180.0
                
                self.pub_pwm.publish(Float32MultiArray(data=[float(pos_a), pwm_a, float(pos_b), pwm_b]))
            except Exception as e:
                self.get_logger().error(f"Failed to parse telemetry: {e}")
                
        elif line.startswith("$ACK,") or line.startswith("ACK:"):
            # Publish ACK packet
            self.pub_status.publish(String(data=line))
            
        elif line.startswith("$OLED,"):
            pass
            
        elif line.startswith("$RDY,"):
            # Publish Ready banner
            self.pub_status.publish(String(data=line))
            
        elif line.startswith("[INFO]") or line.startswith("[WARN]") or line.startswith("[ERROR]"):
            # Forward firmware log messages
            self.pub_logs.publish(String(data=line))
        else:
            # Fallback log forwarder
            self.pub_logs.publish(String(data=f"[STM32] {line}"))

    def _on_command_received(self, msg):
        cmd = msg.data.strip()
        if self.running and self.sock:
            try:
                tx_data = (cmd + "\n").encode("utf-8")
                self.sock.sendall(tx_data)
                # Forward to logs for visualization
                self.pub_logs.publish(String(data=f"[ROS2 TX] {cmd}"))
            except Exception as e:
                self.get_logger().error(f"Failed to transmit UART packet: {e}")
        else:
            self.get_logger().warn(f"Command blocked, UART bridge not connected: {cmd}")

    def destroy_node(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = UARTBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
