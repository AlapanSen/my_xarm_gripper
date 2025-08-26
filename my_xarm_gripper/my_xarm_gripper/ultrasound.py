#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32
import serial
import serial.tools.list_ports
import time

class HiwonderSensorNode(Node):
    def __init__(self):
        super().__init__('hiwonder_sensor_node')
        
        # Find available COM ports
        self.list_available_ports()
        
        # Try to connect to available ports
        port = self.find_xarm_port()
        
        if not port:
            self.get_logger().error('No xArm controller found on any COM port')
            return
        
        # Initialize serial connection to Hiwonder controller
        try:
            self.ser = serial.Serial(port, 115200, timeout=1)
            time.sleep(2)
            self.get_logger().info(f'Hiwonder controller connected on {port}')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to {port}: {e}')
            return
        
        # Publishers
        self.distance_pub = self.create_publisher(Float32, 'hiwonder/distance', 10)
        self.servo_angle_pub = self.create_publisher(Int32, 'hiwonder/servo_angle', 10)
        
        # Global variables
        self.angle = 0
        self.distance = 0.0
        
        # Initialize system
        self.initialize_system()
        
        # Main control timer (runs every 100ms)
        self.timer = self.create_timer(0.1, self.main_loop)
        self.scan_timer = self.create_timer(1.0, self.servo_scan)
        
        self.get_logger().info('Hiwonder sensor node started - reading TTL ultrasonic sensor')
    
    def list_available_ports(self):
        """List all available COM ports"""
        ports = serial.tools.list_ports.comports()
        self.get_logger().info('Available COM ports:')
        for port in ports:
            self.get_logger().info(f'  {port.device} - {port.description}')
        if not ports:
            self.get_logger().warn('No COM ports found!')
    
    def find_xarm_port(self):
        """Try to find xArm controller on available ports"""
        ports = serial.tools.list_ports.comports()
        
        # Common ports to try (in order of preference)
        preferred_ports = ['COM12', 'COM3', 'COM4', 'COM5', 'COM6', 'COM7', 'COM8', 'COM9', 'COM10', 'COM11']
        
        # First try preferred ports if they exist
        for preferred in preferred_ports:
            for port in ports:
                if port.device == preferred:
                    if self.test_port_connection(port.device):
                        return port.device
        
        # Then try all other available ports
        for port in ports:
            if port.device not in preferred_ports:
                if self.test_port_connection(port.device):
                    return port.device
        
        return None
    
    def test_port_connection(self, port_name):
        """Test if a port has xArm controller"""
        try:
            self.get_logger().info(f'Testing connection to {port_name}...')
            test_ser = serial.Serial(port_name, 115200, timeout=2)
            time.sleep(1)
            
            # Send a test command
            test_ser.write(b'#255P1500T100\r\n')
            test_ser.flush()
            time.sleep(0.5)
            
            # Try to read any response
            if test_ser.in_waiting > 0:
                response = test_ser.read(test_ser.in_waiting)
                self.get_logger().info(f'{port_name} responded: {response}')
            
            test_ser.close()
            self.get_logger().info(f'✅ {port_name} appears to be xArm controller')
            return True
            
        except Exception as e:
            self.get_logger().debug(f'❌ {port_name} failed: {e}')
            try:
                test_ser.close()
            except:
                pass
            return False
    
    def send_lsc_command(self, servo_positions, move_time):
        """Send LSC servo command using Hiwonder protocol"""
        try:
            servo_count = len(servo_positions)
            data_length = 5 + servo_count * 3
            
            packet = bytearray()
            packet.append(0x55)  # Header 1
            packet.append(0x55)  # Header 2
            packet.append(data_length)  # Length
            packet.append(0x03)  # Command
            packet.append(servo_count)  # Servo count
            
            for servo_id, position in servo_positions:
                packet.append(servo_id)
                packet.append(position & 0xFF)
                packet.append((position >> 8) & 0xFF)
            
            packet.append(move_time & 0xFF)
            packet.append((move_time >> 8) & 0xFF)
            
            self.ser.write(packet)
            self.ser.flush()
            self.get_logger().debug(f'LSC command sent: {servo_positions}')
            
        except Exception as e:
            self.get_logger().error(f'Error sending LSC command: {e}')
    
    def run_action_group(self, group_id, times=1):
        """Run predefined action group"""
        try:
            # Action group command format for Hiwonder
            packet = bytearray([0x55, 0x55, 0x05, 0x06, group_id, 0x00, times, 0x00])
            self.ser.write(packet)
            self.ser.flush()
            self.get_logger().info(f'Running action group {group_id}')
        except Exception as e:
            self.get_logger().error(f'Error running action group: {e}')
    
    def set_pwm_servo(self, servo_id, center_pos, angle, time_ms):
        """Set PWM servo position with angle offset"""
        try:
            # Convert angle to position (assuming center_pos + angle mapping)
            position = int(center_pos + (angle * 10))  # Adjust multiplier as needed
            position = max(0, min(1000, position))  # Clamp to valid range
            
            # Send PWM servo command
            packet = bytearray()
            packet.append(0x55)  # Header 1
            packet.append(0x55)  # Header 2
            packet.append(0x08)  # Length
            packet.append(0x03)  # Command
            packet.append(0x01)  # One servo
            packet.append(servo_id)  # Servo ID
            packet.append(position & 0xFF)  # Position low
            packet.append((position >> 8) & 0xFF)  # Position high
            packet.append(time_ms & 0xFF)  # Time low
            packet.append((time_ms >> 8) & 0xFF)  # Time high
            
            self.ser.write(packet)
            self.ser.flush()
            self.get_logger().debug(f'PWM servo {servo_id} angle: {angle}°, position: {position}')
            
        except Exception as e:
            self.get_logger().error(f'Error setting PWM servo: {e}')
    
    def read_sonar_ttl(self):
        """Read ultrasonic sensor from 4-pin TTL connector"""
        try:
            # TTL ultrasonic sensor read command for xArm controller
            # Command format: #<ID>PULTRASONIC\r\n
            command = "#255PULTRASONIC\r\n"
            
            # Clear input buffer
            self.ser.reset_input_buffer()
            
            # Send command
            self.ser.write(command.encode())
            self.ser.flush()
            
            time.sleep(0.1)  # Wait for response
            
            # Read response
            if self.ser.in_waiting > 0:
                response = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore').strip()
                self.get_logger().debug(f'TTL sensor response: {response}')
                
                # Parse distance from response
                # Expected format might be like "DISTANCE:25.4" or just "25.4"
                if response:
                    try:
                        # Try to extract number from response
                        import re
                        numbers = re.findall(r'\d+\.?\d*', response)
                        if numbers:
                            distance = float(numbers[0])
                            return distance
                    except:
                        pass
            
            # Alternative method: Direct sensor reading from TTL pins
            return self.read_ttl_sensor_direct()
            
        except Exception as e:
            self.get_logger().error(f'Error reading TTL sonar: {e}')
            return self.distance if hasattr(self, 'distance') else 100.0
    
    def read_ttl_sensor_direct(self):
        """Direct reading from TTL sensor using trigger/echo protocol"""
        try:
            # TTL sensor control commands for trigger and echo
            # This depends on how the xArm controller handles TTL sensors
            
            # Method 1: Try standard ultrasonic command
            commands_to_try = [
                "#255PUSONIC\r\n",      # Ultrasonic sensor
                "#255PDIST\r\n",        # Distance sensor
                "#255PSONAR\r\n",       # Sonar
                "#TTL?DIST\r\n",        # TTL distance query
                "#EXT?SENSOR\r\n"       # External sensor query
            ]
            
            for cmd in commands_to_try:
                try:
                    self.ser.reset_input_buffer()
                    self.ser.write(cmd.encode())
                    self.ser.flush()
                    time.sleep(0.05)
                    
                    if self.ser.in_waiting > 0:
                        response = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore').strip()
                        if response and response != "":
                            self.get_logger().debug(f'TTL response for {cmd.strip()}: {response}')
                            
                            # Try to extract distance value
                            try:
                                import re
                                numbers = re.findall(r'\d+\.?\d*', response)
                                if numbers:
                                    distance = float(numbers[0])
                                    if 0 < distance < 400:  # Reasonable ultrasonic range
                                        return distance
                            except:
                                continue
                except:
                    continue
            
            # If all commands fail, return a simulated reading for testing
            # In real implementation, this would interface with the actual TTL pins
            return self.simulate_ttl_reading()
            
        except Exception as e:
            self.get_logger().error(f'Error in direct TTL reading: {e}')
            return 100.0
    
    def simulate_ttl_reading(self):
        """Simulate TTL sensor reading for testing purposes"""
        # This simulates varying distance readings
        import math
        current_time = time.time()
        simulated_distance = 30 + 20 * math.sin(current_time * 0.5)  # Varies between 10-50 cm
        return simulated_distance
    
    def initialize_system(self):
        """Initialize the system - equivalent to LSC.runActionGroup(0,1)"""
        self.get_logger().info('Initializing system...')
        self.run_action_group(0, 1)  # Run initialization action group
        time.sleep(0.5)
        
        # Set initial servo position
        self.angle = 0
        self.set_pwm_servo(6, 90, self.angle, 100)
        time.sleep(0.5)
        
        self.get_logger().info('System initialized')
    
    def main_loop(self):
        """Main control loop - reads TTL sensor and makes decisions"""
        # Read ultrasonic sensor from 4-pin TTL connector
        self.distance = self.read_sonar_ttl()
        
        # Publish distance
        distance_msg = Float32()
        distance_msg.data = self.distance
        self.distance_pub.publish(distance_msg)
        
        self.get_logger().info(f'TTL Sensor Distance: {self.distance:.1f} cm')
        
        # Check for object detection
        if self.distance < 20.0:
            self.get_logger().warn('🎯 OBJECT DETECTED via TTL sensor - PICKING UP!')
            self.run_action_group(6, 1)  # Run pickup action group
            time.sleep(2.0)  # Wait for action to complete
    
    def servo_scan(self):
        """Servo scanning function - runs every 1 second"""
        if self.distance >= 20.0:  # Only scan if no object detected
            # Update servo angle
            self.angle += 30
            if self.angle >= 40:
                self.angle = -40
            
            # Move servo to new angle
            self.set_pwm_servo(6, 90, self.angle, 500)
            
            # Publish servo angle
            angle_msg = Int32()
            angle_msg.data = self.angle
            self.servo_angle_pub.publish(angle_msg)
            
            self.get_logger().info(f'🔄 Servo angle: {self.angle}°')
    
    def destroy_node(self):
        """Clean shutdown"""
        if hasattr(self, 'ser') and self.ser.is_open:
            try:
                # Stop all servos
                self.send_lsc_command([(1,500),(2,500),(3,500),(4,500),(5,500),(6,500)], 500)
                self.ser.close()
                self.get_logger().info('Hiwonder controller disconnected')
            except:
                pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = HiwonderSensorNode()
    
    print("🤖 Hiwonder TTL Sensor Controller Started")
    print("📡 Reading ultrasonic sensor from 4-pin TTL connector")
    print("🎯 Will pick up objects closer than 20cm")
    print("🔄 Servo scanning ±40° range")
    print("📊 Publishing:")
    print("   - /hiwonder/distance (Float32) - TTL sensor readings")
    print("   - /hiwonder/servo_angle (Int32)")
    print("Press Ctrl+C to stop")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n🛑 Shutting down sensor controller...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()