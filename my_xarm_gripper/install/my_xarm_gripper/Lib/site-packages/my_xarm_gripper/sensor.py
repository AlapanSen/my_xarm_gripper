#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import xarm
import time

class XArmBatteryReader(Node):
    def __init__(self):
        super().__init__('xarm_battery_reader')
        
        # Initialize xArm USB connection
        try:
            self.arm = xarm.Controller('USB', debug=True)
            self.get_logger().info('xArm connected via USB for battery monitoring')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to xArm: {e}')
            return
        
        # Create publisher for battery voltage
        self.battery_pub = self.create_publisher(Float32, 'xarm/battery_voltage', 10)
        
        # Timer to read battery voltage every 2 seconds
        self.timer = self.create_timer(2.0, self.read_battery)
        
        self.get_logger().info('xArm Battery Reader started - publishing to /xarm/battery_voltage')
    
    def read_battery(self):
        """Read and publish battery voltage"""
        try:
            # Try different methods to get battery voltage
            voltage = None
            
            # Method 1: Direct battery voltage reading
            try:
                voltage = self.arm.getBatteryVoltage()
                self.get_logger().info(f'Battery voltage (getBatteryVoltage): {voltage:.2f}V')
            except AttributeError:
                self.get_logger().debug('getBatteryVoltage method not available')
            except Exception as e:
                self.get_logger().debug(f'getBatteryVoltage failed: {e}')
            
            # Method 2: Try battery info
            if voltage is None:
                try:
                    battery_info = self.arm.getBatteryInfo()
                    if battery_info:
                        voltage = battery_info.get('voltage', None)
                        self.get_logger().info(f'Battery voltage (getBatteryInfo): {voltage:.2f}V')
                except AttributeError:
                    self.get_logger().debug('getBatteryInfo method not available')
                except Exception as e:
                    self.get_logger().debug(f'getBatteryInfo failed: {e}')
            
            # Method 3: Try reading from servo status
            if voltage is None:
                try:
                    # Some xArm controllers report voltage through servo status
                    status = self.arm.getServoStatus(1)  # Check servo 1 status
                    if hasattr(status, 'voltage'):
                        voltage = status.voltage
                        self.get_logger().info(f'Battery voltage (servo status): {voltage:.2f}V')
                except Exception as e:
                    self.get_logger().debug(f'Servo status method failed: {e}')
            
            # Method 4: Try direct command
            if voltage is None:
                try:
                    # Send direct battery command
                    result = self.arm.sendCommand('BATT')
                    if result:
                        voltage = float(result)
                        self.get_logger().info(f'Battery voltage (direct command): {voltage:.2f}V')
                except Exception as e:
                    self.get_logger().debug(f'Direct command failed: {e}')
            
            # Publish voltage if found
            if voltage is not None:
                msg = Float32()
                msg.data = float(voltage)
                self.battery_pub.publish(msg)
                
                # Log battery status
                if voltage < 6.0:
                    self.get_logger().warn(f'LOW BATTERY: {voltage:.2f}V')
                elif voltage < 7.0:
                    self.get_logger().warn(f'Battery getting low: {voltage:.2f}V')
                else:
                    self.get_logger().info(f'Battery OK: {voltage:.2f}V')
            else:
                self.get_logger().warn('Could not read battery voltage - method not supported')
                # Publish 0 to indicate no reading
                msg = Float32()
                msg.data = 0.0
                self.battery_pub.publish(msg)
                
        except Exception as e:
            self.get_logger().error(f'Error reading battery: {e}')
    
    def destroy_node(self):
        if hasattr(self, 'arm'):
            try:
                self.arm.disconnect()
                self.get_logger().info('xArm disconnected')
            except:
                pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = XArmBatteryReader()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\nShutting down battery reader...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()