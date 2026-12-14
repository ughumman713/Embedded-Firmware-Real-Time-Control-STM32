# Embedded Firmware Design for Real-Time Control System Using STM32

A simulation-based embedded control system for a **2-DOF robotic arm**, developed using the STM32F401RE microcontroller, closed-loop PID control, UART communication, Renode simulation, and a Python-based industrial control dashboard.

<p align="center">

  **STM32 | Embedded C | Python | PID Control | Renode | UART**

</p>

---

## 1. Project Overview

This project presents the design and implementation of an embedded firmware-based real-time control system for a two-degree-of-freedom (2-DOF) robotic arm.

The system uses an STM32F401RE microcontroller as its primary embedded controller. It implements motor control, PID-based position control, UART communication, and a Python graphical user interface for monitoring and controlling the robotic arm.

The project integrates embedded firmware with a software simulation environment, allowing the control system to be developed, tested, and demonstrated without requiring a physical robotic arm or STM32 development board.

The Renode simulation environment is used to execute and evaluate the embedded firmware, while the Python dashboard provides real-time visualization and control functionality.

## 2. Project Objectives

- Design embedded firmware for an STM32-based real-time control system.
- Implement PID-based closed-loop position control.
- Develop motor control and sensor interface modules.
- Establish UART communication between the embedded firmware and the Python application.
- Simulate the embedded system using Renode.
- Develop a graphical dashboard for robotic arm control and monitoring.
- Integrate embedded firmware with a software-based robotic arm Digital Twin.

## 3. System Architecture

The system consists of four main layers:

1. **Embedded Firmware:** Handles motor control, PID calculations, sensor interfaces, UART communication, and system monitoring.
2. **Simulation Environment:** Uses Renode to execute the STM32 firmware in a simulated environment.
3. **Communication Layer:** Provides communication between the embedded controller and Python application through UART and a TCP bridge.
4. **Graphical Interface:** Displays robotic arm movement, control parameters, and system monitoring information.

The proposed system follows a layered architecture consisting of the User Interface Layer, Control Layer, Emulation Layer, Firmware Layer, and Feedback Layer. These layers work together to provide robotic arm control, embedded firmware execution, communication, and system monitoring.

### System Architecture Diagram

![System Architecture](Documentation/images/system_architecture.png)

## 4. Hardware and Software Technologies
   
| Component | Specification |
|---|---|
| Microcontroller | STM32F401RE |
| Processor | ARM Cortex-M4 |
| Clock Frequency | 84 MHz |
| Development Environment | STM32CubeIDE |
| Configuration Tool | STM32CubeMX |
| Firmware Language | Embedded C |
| Peripheral Library | STM32 HAL |

### Software Technologies

| Technology | Purpose |
|---|---|
| Renode | Embedded firmware simulation |
| Python | Application development |
| PyQt5 | Graphical user interface |
| Matplotlib | Data visualization |
| UART | Serial communication |
| TCP | Communication bridge |
| ROS2-style Nodes | Modular communication architecture |
| PID | Closed-loop control |

## 5. Key Features

### 5.1 STM32 Embedded Firmware

The embedded firmware is developed for the STM32F401RE platform and includes separate modules for:

- PID control.
- Motor control.
- Sensor interface.
- UART communication protocol.
- System monitoring.

### 5.2 Closed-Loop PID Control

The system implements a PID control algorithm to regulate the desired joint position.

The controller calculates the error between the target position and the feedback position and generates a control output to reduce the error.

The PID controller consists of:

- Proportional (P) control.
- Integral (I) control.
- Derivative (D) control.


![System Architecture](Documentation/images/PID.png)

### 5.3 UART Communication

UART communication provides data exchange between the embedded firmware and the Python-based application.

The communication interface uses a baud rate of 115200 bps and supports command transmission and acknowledgment handling.

### 5.4 Renode Simulation

Renode provides the simulation environment for executing and testing the embedded firmware.

It allows firmware-level development and debugging without requiring the physical STM32 development board.

### 5.5 Python Control Dashboard

The Python dashboard provides a graphical interface for interacting with the robotic arm control system.

Its functionality includes:

- Joint position control.
- PID parameter monitoring.
- Robotic arm visualization.
- PWM waveform monitoring.
- System status monitoring.
- Communication status and logs.

### 5.6 Robotic Arm Digital Twin

A software-based Digital Twin represents the two-joint robotic arm.

Forward and inverse kinematics are used to calculate joint configurations and end-effector positions for visualization and control.

## 6. Project Directory Structure

```text
RoboticArmProject/
│
├── start_project.py
├── simulate_arm.resc
├── README.md
│
├── STM32_Firmware/
│   ├── Release/
│   │   └── RoboticArmController2.elf
│   │
│   ├── Drivers/
│   │
│   ├── RoboticArmController2.ioc
│   ├── STM32F401RETX_FLASH.ld
│   │
│   └── Core/
│       ├── Inc/
│       │   ├── pid.h
│       │   ├── motor_control.h
│       │   ├── sensor_interface.h
│       │   ├── uart_protocol.h
│       │   └── system_monitor.h
│       │
│       └── Src/
│           ├── pid.c
│           ├── motor_control.c
│           ├── sensor_interface.c
│           ├── uart_protocol.c
│           └── system_monitor.c
│
├── mock_ros2/
│   ├── rclpy/
│   ├── std_msgs/
│   └── sensor_msgs/
│
└── src/
    ├── arm_control_node.py
    ├── uart_bridge_node.py
    ├── pwm_waveform_node.py
    └── dashboard_node.py
```

## 7. Installation and Requirements

### Prerequisites

Install the following software before running the project:

- Python 3.x
- STM32CubeIDE
- Renode
- Git

### Python Dependencies

Install the required Python packages:

```bash
pip install pyqt5 matplotlib numpy pyserial
```

Additional dependencies may be required depending on the modules enabled in your environment.

## 8. Running the Project

### Step 1: Clone the Repository

```bash
git clone https://github.com/ughum man713/Embedded-Firmware-Real-Time-Control-STM32.git
```

**Note:** Replace the repository URL with the actual clone URL from your GitHub repository.

### Step 2: Navigate to the Project Directory

```bash
cd Embedded-Firmware-Real-Time-Control-STM32
```

### Step 3: Install Dependencies

```bash
pip install pyqt5 matplotlib numpy pyserial
```

### Step 4: Configure Renode

Open Renode and load the simulation configuration:

```text
include @simulate_arm.resc
```

Ensure that the firmware ELF file is available at the path expected by the simulation script.

### Step 5: Launch the Application

Run the project launcher:

```bash
python start_project.py
```

The launcher is intended to start the project components and provide access to the robotic arm simulation and dashboard.

**Note:** Verify the configured Renode executable path, firmware path, and communication ports before running the application.

## 9. Expected Results

The completed system is designed to demonstrate:

- Execution of STM32 embedded firmware in Renode.
- PID-based joint position control.
- UART command and acknowledgment communication.
- Robotic arm visualization through a Python dashboard.
- Monitoring of control signals and system parameters.
- Integration of embedded firmware and software simulation.

## 10. Project Scope and Limitations

This project focuses on embedded firmware development and software-based simulation of a robotic arm control system.

The implementation is evaluated in a simulated environment rather than through a complete physical robotic arm setup.

The simulation-based approach provides an environment for firmware development, control algorithm testing, communication evaluation, and graphical visualization without requiring physical hardware.

## 11. Future Applications

The developed architecture can serve as a foundation for:

- Physical robotic arm implementation.
- Industrial automation systems.
- Embedded motor control applications.
- Real-time monitoring systems.
- Advanced robotic control applications.

## 12. Author

**Umer Farooq**

BS Computer Engineering  
COMSATS University Islamabad, Abbottabad Campus

**Final Year Project**

*Embedded Firmware Design for Real-Time Control System Using STM32*

---

## 13. License

This project is developed for academic and educational purposes.


