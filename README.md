# BNO055 ROS 2 IMU Publisher
This package provides a custom ROS 2 (Humble) node to interface directly with the Bosch BNO055 9-DOF IMU via I2C. It pulls native hardware-fused Quaternions, Euler Angles, and Linear Acceleration data and publishes them for real-time 3D visualization in RViz2.
Overview
Unlike standard IMUs that require heavy host-side filtering (like a Madgwick filter), the BNO055 features an onboard ARM Cortex-M0+ processor. This node boots the sensor into **NDOF (Nine Degrees of Freedom) Fusion Mode**, allowing the sensor to calculate absolute spatial orientation natively. 
By pulling Quaternions directly from the sensor's hardware and assigning them to a custom `imu_link` TF frame, this package avoids Gimbal Lock and provides buttery-smooth, drift-free 3D visualization in RViz2.

Hardware Requirements
* Bosch BNO055 IMU Breakout Board
* Host Computer with I2C pins (e.g., Raspberry Pi, Jetson Nano, or Desktop with I2C adapter)
* 4 Wires (VIN, GND, SDA, SCL)

Software Requirements
* ROS 2 (Tested on Humble)
* Python 3
* `smbus2` library (`sudo apt install python3-smbus2`)

Installation & Build

1. **Clone the repository into your ROS 2 workspace:**
   ```bash
   cd ~/ros2_ws/src
   git clone [YOUR_GITHUB_REPO_LINK_HERE]
   Grant I2C Permissions (Important!):
   sudo usermod -aG i2c $USER
# Note: You may need to log out and log back in for this to take effect.
sudo chmod a+rw /dev/i2c-1
Build the package:
cd ~/ros2_ws
colcon build --packages-select bno_navigation
source install/setup.bash
Running the Node
rviz2
