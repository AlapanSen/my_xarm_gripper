#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import xarm
import serial
import time

class XArmArduinoController(Node):
    def __init__(self):
        super().__init__('xarm_arduino_controller')
        
        # Initialize Arduino serial connection (COM14)
        try:
            self.arduino = serial.Serial('COM14', 9600, timeout=1)
            time.sleep(2)  # Wait for Arduino to reset
            self.get_logger().info('Arduino connected on COM14')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to Arduino: {e}')
            return
        
        # Initialize xArm USB connection
        try:
            self.arm = xarm.Controller('USB', debug=True)
            self.get_logger().info('xArm connected via USB')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to xArm: {e}')
            return
        
        # Create publisher for battery voltage
        self.battery_pub = self.create_publisher(Float32, 'xarm/battery_voltage', 10)
        
        # Timer to read battery and control LED
        self.timer = self.create_timer(1.0, self.check_battery_and_control_led)
        
        # LED state tracking
        self.led_state = False
        self.voltage_threshold = 12.49
        
        self.get_logger().info(f'System ready - LED turns ON when voltage > {self.voltage_threshold}V')
    
    def send_to_arduino(self, command):
        """Send command to Arduino"""
        try:
            self.arduino.write(f"{command}\n".encode())
            self.arduino.flush()
            self.get_logger().debug(f'Sent to Arduino: {command}')
        except Exception as e:
            self.get_logger().error(f'Error sending to Arduino: {e}')
    
    def control_led(self, turn_on):
        """Control Arduino LED"""
        if turn_on and not self.led_state:
            self.send_to_arduino("LED_ON")
            self.led_state = True
            self.get_logger().info('🟢 LED turned ON')
        elif not turn_on and self.led_state:
            self.send_to_arduino("LED_OFF")
            self.led_state = False
            self.get_logger().info('🔴 LED turned OFF')
    
    def read_battery_voltage(self):
        """Read battery voltage from xArm"""
        try:
            voltage = None
            
            # Try different methods to get battery voltage
            methods = [
                ('getBatteryVoltage', lambda: self.arm.getBatteryVoltage()),
                ('getBatteryInfo', lambda: self.arm.getBatteryInfo().get('voltage', None) if self.arm.getBatteryInfo() else None),
                ('getServoStatus', lambda: getattr(self.arm.getServoStatus(1), 'voltage', None) if hasattr(self.arm, 'getServoStatus') else None),
                ('sendCommand', lambda: float(self.arm.sendCommand('BATT')) if hasattr(self.arm, 'sendCommand') else None)
            ]
            
            for method_name, method_func in methods:
                try:
                    voltage = method_func()
                    if voltage is not None:
                        self.get_logger().debug(f'Battery voltage read using {method_name}: {voltage:.2f}V')
                        break
                except AttributeError:
                    continue
                except Exception as e:
                    self.get_logger().debug(f'{method_name} failed: {e}')
                    continue
            
            return voltage
            
        except Exception as e:
            self.get_logger().error(f'Error reading battery: {e}')
            return None
    
    def check_battery_and_control_led(self):
        """Main function to check battery and control LED"""
        voltage = self.read_battery_voltage()
        
        if voltage is not None:
            # Publish battery voltage
            msg = Float32()
            msg.data = float(voltage)
            self.battery_pub.publish(msg)
            
            # Control LED based on voltage threshold
            if voltage > self.voltage_threshold:
                self.control_led(True)  # Turn ON LED
                self.get_logger().info(f'⚡ Battery: {voltage:.2f}V (> {self.voltage_threshold}V) - LED ON')
            else:
                self.control_led(False)  # Turn OFF LED
                self.get_logger().info(f'🔋 Battery: {voltage:.2f}V (<= {self.voltage_threshold}V) - LED OFF')
            
            # Additional battery warnings
            if voltage < 10.0:
                self.get_logger().warn(f'🚨 CRITICAL BATTERY: {voltage:.2f}V')
            elif voltage < 11.0:
                self.get_logger().warn(f'⚠️  LOW BATTERY: {voltage:.2f}V')
                
        else:
            self.get_logger().warn('❌ Could not read battery voltage')
            # Turn off LED if no reading
            self.control_led(False)
            
            # Publish 0 voltage
            msg = Float32()
            msg.data = 0.0
            self.battery_pub.publish(msg)
    
    def destroy_node(self):
        # Turn off LED before closing
        if hasattr(self, 'arduino'):
            try:
                self.send_to_arduino("LED_OFF")
                self.arduino.close()
                self.get_logger().info('Arduino disconnected')
            except:
                pass
        
        # Disconnect xArm
        if hasattr(self, 'arm'):
            try:
                self.arm.disconnect()
                self.get_logger().info('xArm disconnected')
            except:
                pass
        
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = XArmArduinoController()
    
    print("🚀 xArm Arduino LED Controller Started")
    print("📊 Battery voltage threshold: 12.49V")
    print("💡 LED ON when voltage > 12.49V")
    print("🔌 Arduino on COM14, xArm on USB")
    print("📡 Publishing to /xarm/battery_voltage")
    print("Press Ctrl+C to stop")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n🛑 Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()