#!/usr/bin/env python3
"""
=============================================================================
 start_project.py — One-Click Automated Launcher for ROS2 Robotic Arm System
=============================================================================
 Sequence:
   1. Compiles the STM32CubeIDE firmware (via Makefile_standalone).
   2. Flashes / copies the ELF file to where Renode expects it.
   3. Spawns the Renode emulator in the background.
   4. Spawns the ROS2 UART Bridge Node (starts the mock DDS broker).
   5. Spawns the ROS2 Arm Control Node (Kinematics Engine).
   6. Spawns the ROS2 PWM Waveform Node (Oscilloscope Generator).
   7. Spawns the PyQt5 GUI Node (Visualization Panel).
   8. Monitors GUI lifecycle and cleans up all processes upon exit.


=============================================================================
"""
import subprocess
import time
import sys
sys.dont_write_bytecode = True
import os
import shutil


def main():
    workspace_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "STM32_Firmware")
    elf_path = os.path.join(workspace_dir, "Release", "RoboticArmController2.elf")
    if not os.path.exists(elf_path):
        elf_path = os.path.join(workspace_dir, "Debug", "RoboticArmController2.elf")
    resc_file = "simulate_arm.resc"
    
    renode_cmd = [
        "C:\\Program Files\\Renode\\renode.exe", 
        "--disable-xwt",
        resc_file
    ]
    
    # Run Renode in the background without popping up a new command window
    renode_proc = subprocess.Popen(
        renode_cmd, 
        cwd="f:\\test\\RoboticArmProject", 
        stdout=subprocess.DEVNULL, 
        stderr=subprocess.DEVNULL
    )
    
    try:
        time.sleep(4.0)

        custom_env = os.environ.copy()
        custom_env["PYTHONDONTWRITEBYTECODE"] = "1"
        mock_path = os.path.join(os.getcwd(), "mock_ros2")
        custom_env["PYTHONPATH"] = mock_path + os.pathsep + custom_env.get("PYTHONPATH", "")
        
        bridge_proc = subprocess.Popen([sys.executable, "src/uart_bridge_node.py"], cwd="f:\\test\\RoboticArmProject", env=custom_env)
        time.sleep(1.5)
        
        control_proc = subprocess.Popen([sys.executable, "src/arm_control_node.py"], cwd="f:\\test\\RoboticArmProject", env=custom_env)
        dashboard_proc = subprocess.Popen([sys.executable, "src/dashboard_node.py"], cwd="f:\\test\\RoboticArmProject", env=custom_env)

        while dashboard_proc.poll() is None:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        for proc in [locals().get('dashboard_proc'), locals().get('control_proc'), locals().get('bridge_proc'), renode_proc]:
            if proc:
                try:
                    proc.terminate()
                    proc.wait(timeout=2)
                except Exception:
                    try: proc.kill()
                    except Exception: pass

if __name__ == "__main__":
    main()
