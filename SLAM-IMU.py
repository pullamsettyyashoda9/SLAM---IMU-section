import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
from smbus2 import SMBus
import time

class BnoPublisher(Node):
    def __init__(self):
        super().__init__('bno_publisher')
        
        # We publish True Acceleration and Orientation to standard /imu/data, and Angles to /imu/rpy
        self.publisher_ = self.create_publisher(Imu, '/imu/data', 10)
        self.rpy_publisher_ = self.create_publisher(Vector3, '/imu/rpy', 10)
        
        self.bus = SMBus(1)
        self.BNO_ADDR = 0x28
        
        self.boot_sensor()
        
        # Run the loop 10 times a second (10Hz)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def boot_sensor(self):
        try:
            self.bus.write_byte_data(self.BNO_ADDR, 0x3D, 0x00) # Config Mode
            time.sleep(0.05)
            self.bus.write_byte_data(self.BNO_ADDR, 0x3F, 0x20) # Reset
            time.sleep(0.7)  
            self.bus.write_byte_data(self.BNO_ADDR, 0x3E, 0x00) # Normal Power
            time.sleep(0.05)
            self.bus.write_byte_data(self.BNO_ADDR, 0x3D, 0x0C) # NDOF Fusion Mode
            time.sleep(0.05) 
            self.get_logger().info("BNO055 ARM Processor Booted into NDOF Mode!")
        except Exception as e:
            self.get_logger().error(f"Failed to boot BNO055. Check wiring: {e}")

    def read_word_2c(self, addr):
        try:
            low = self.bus.read_byte_data(self.BNO_ADDR, addr)
            high = self.bus.read_byte_data(self.BNO_ADDR, addr + 1)
            val = (high << 8) | low
            return val - 65536 if val > 32768 else val
        except OSError:
            return None # I2C packet dropped, return safely

    def timer_callback(self):
        # --- 1. THE WATCHDOG ---
        try:
            current_mode = self.bus.read_byte_data(self.BNO_ADDR, 0x3D)
            if current_mode != 0x0C:
                self.get_logger().warn("BROWNOUT DETECTED! Sensor lost power. Auto-Rebooting...")
                self.boot_sensor()
                return 
        except OSError:
            return 

        # --- 2. READ EULER ANGLES (Register 0x1A) ---
        raw_yaw = self.read_word_2c(0x1A)
        raw_roll = self.read_word_2c(0x1C)
        raw_pitch = self.read_word_2c(0x1E)

        # --- 3. READ TRUE LINEAR ACCELERATION (Register 0x28) ---
        # This is actual physical movement (Gravity is automatically removed by the chip)
        raw_lin_x = self.read_word_2c(0x28)
        raw_lin_y = self.read_word_2c(0x2A)
        raw_lin_z = self.read_word_2c(0x2C)
        
        # --- 3.5 READ QUATERNIONS (Register 0x20) ---
        # The BNO055 fusion engine calculates these natively!
        raw_quat_w = self.read_word_2c(0x20)
        raw_quat_x = self.read_word_2c(0x22)
        raw_quat_y = self.read_word_2c(0x24)
        raw_quat_z = self.read_word_2c(0x26)

        # If any wire wiggled mid-read, safely skip this frame
        if None in (raw_yaw, raw_roll, raw_pitch, raw_lin_x, raw_lin_y, raw_lin_z, raw_quat_w, raw_quat_x, raw_quat_y, raw_quat_z):
            return 

        # --- 4. SCALE THE DATA ---
        # BNO055 scale: 16 LSB = 1 Degree | 100 LSB = 1 m/s^2
        yaw = raw_yaw / 16.0
        roll = raw_roll / 16.0
        pitch = raw_pitch / 16.0
        
        lin_accel_x = raw_lin_x / 100.0
        lin_accel_y = raw_lin_y / 100.0
        lin_accel_z = raw_lin_z / 100.0
        
        # BNO055 Quaternion scale: 1 Quaternion unit = 2^14 (16384) LSB
        quat_w = raw_quat_w / 16384.0
        quat_x = raw_quat_x / 16384.0
        quat_y = raw_quat_y / 16384.0
        quat_z = raw_quat_z / 16384.0

        # Read Calibration Status
        try:
            calib = self.bus.read_byte_data(self.BNO_ADDR, 0x35)
            sys_cal = (calib >> 6) & 0x03
            gyro_cal = (calib >> 4) & 0x03
            accel_cal = (calib >> 2) & 0x03
            mag_cal = calib & 0x03
        except OSError:
            sys_cal = gyro_cal = accel_cal = mag_cal = 0

        # --- 5. PUBLISH TO ROS 2 NETWORK ---
        # Publish Angles
        rpy_msg = Vector3()
        rpy_msg.x = roll
        rpy_msg.y = pitch
        rpy_msg.z = yaw
        self.rpy_publisher_.publish(rpy_msg)

        # Publish True Linear Acceleration AND Orientation
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'
        
        # Attach the Quaternions
        imu_msg.orientation.w = quat_w
        imu_msg.orientation.x = quat_x
        imu_msg.orientation.y = quat_y
        imu_msg.orientation.z = quat_z
        
        # Attach the Acceleration
        imu_msg.linear_acceleration.x = lin_accel_x
        imu_msg.linear_acceleration.y = lin_accel_y
        imu_msg.linear_acceleration.z = lin_accel_z
        self.publisher_.publish(imu_msg)

        # --- 6. TERMINAL OUTPUT ---
        self.get_logger().info(
            f'\n--- BNO055 SMART NAVIGATION DATA ---'
            f'\nOrientation (deg)  : Roll: {roll:+.1f}° | Pitch: {pitch:+.1f}° | Yaw: {yaw:+.1f}°'
            f'\nTrue Mvmt (m/s^2)  : X: {lin_accel_x:+.2f} | Y: {lin_accel_y:+.2f} | Z: {lin_accel_z:+.2f}'
            f'\nCalibration Status : Sys: {sys_cal}/3 | Gyro: {gyro_cal}/3 | Accel: {accel_cal}/3 | Mag: {mag_cal}/3\n'
        )

def main(args=None):
    rclpy.init(args=args)
    node = BnoPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()