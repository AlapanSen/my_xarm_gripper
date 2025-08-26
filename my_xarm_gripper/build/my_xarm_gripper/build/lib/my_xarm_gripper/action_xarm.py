#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
import xarm
import serial
import time

class XArmUSBActionLEDController(Node):
    def __init__(self):
        super().__init__('xarm_usb_action_led_controller')
        
        # Initialize Arduino connection (COM14)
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
        
        # Publishers for status monitoring
        self.action_status_pub = self.create_publisher(String, 'xarm/action_status', 10)
        self.led_status_pub = self.create_publisher(Bool, 'arduino/led_status', 10)
        
        # Action sequence configuration (using servo positions as action groups)
        self.action_sequence = [
            {
                'name': 'Initialize - Home Position',
                'positions': ((1,500),(2,500),(3,500),(4,500),(5,500),(6,500)),
                'duration': 2.0
            },
            {
                'name': 'Move to Pick Position',
                'positions': ((1,500),(2,500),(3,120),(4,550),(5,405),(6,395)),
                'duration': 3.0
            },
            {
                'name': 'Lower to Object',
                'positions': ((1,500),(2,500),(3,120),(4,550),(5,405),(6,265)),
                'duration': 2.5
            },
            {
                'name': 'Grab Object',
                'positions': ((1,0),(2,500),(3,120),(4,550),(5,405),(6,265)),
                'duration': 2.0
            },
            {
                'name': 'Lift Object',
                'positions': ((1,0),(2,500),(3,285),(4,745),(5,345),(6,235)),
                'duration': 3.0
            },
            {
                'name': 'Move to Drop Position',
                'positions': ((1,490),(2,500),(3,285),(4,745),(5,345),(6,235)),
                'duration': 2.5
            },
            {
                'name': 'Lower to Drop',
                'positions': ((1,490),(2,500),(3,155),(4,650),(5,345),(6,50)),
                'duration': 3.0
            },
            {
                'name': 'Release Object',
                'positions': ((1,0),(2,500),(3,155),(4,650),(5,345),(6,50)),
                'duration': 2.0
            }
        ]
        
        # State tracking
        self.current_action_index = 0
        self.action_in_progress = False
        self.action_start_time = 0
        self.led_state = False
        self.sequence_completed = False
        
        # Timer for monitoring action completion
        self.timer = self.create_timer(0.1, self.monitor_actions)
        
        # Start the sequence
        self.start_action_sequence()
        
        self.get_logger().info('xArm USB Action-LED Controller started')
    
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
        if turn_on != self.led_state:
            if turn_on:
                self.send_to_arduino("LED_ON")
                self.led_state = True
                self.get_logger().info('🟢 LED turned ON - Action in progress')
            else:
                self.send_to_arduino("LED_OFF")
                self.led_state = False
                self.get_logger().info('🔴 LED turned OFF - Action completed')
            
            # Publish LED status
            led_msg = Bool()
            led_msg.data = self.led_state
            self.led_status_pub.publish(led_msg)
    
    def moveServos(self, positions, move_time=1000):
        """Move servos to positions using xArm USB library"""
        try:
            # Convert to xarm format and move
            for i, (servo_id, position) in enumerate(positions):
                self.arm.setPosition(servo_id, position, move_time)
            
            self.get_logger().info(f'Moved servos: {positions}')
            return True
            
        except Exception as e:
            self.get_logger().error(f'Error moving servos: {e}')
            return False
    
    def execute_action(self, action):
        """Execute a single action"""
        try:
            self.get_logger().info(f'🤖 Executing Action: {action["name"]}')
            
            # Move servos to the specified positions
            success = self.moveServos(action['positions'], 1000)
            
            if success:
                # Publish action status
                status_msg = String()
                status_msg.data = f"Executing: {action['name']}"
                self.action_status_pub.publish(status_msg)
                return True
            else:
                return False
            
        except Exception as e:
            self.get_logger().error(f'Error executing action: {e}')
            return False
    
    def start_action_sequence(self):
        """Start the next action in sequence"""
        if self.current_action_index < len(self.action_sequence):
            action = self.action_sequence[self.current_action_index]
            
            # Turn on LED when starting action
            self.control_led(True)
            
            # Execute the action
            if self.execute_action(action):
                self.action_in_progress = True
                self.action_start_time = time.time()
                self.get_logger().info(f'⏱️  Action will complete in {action["duration"]} seconds')
            else:
                self.get_logger().error('Failed to start action')
                self.control_led(False)
        else:
            self.sequence_completed = True
            self.get_logger().info('🎉 All actions completed!')
    
    def monitor_actions(self):
        """Monitor action completion and control LED"""
        if self.action_in_progress:
            current_action = self.action_sequence[self.current_action_index]
            elapsed_time = time.time() - self.action_start_time
            
            # Show progress
            progress = min(100, (elapsed_time / current_action['duration']) * 100)
            if int(elapsed_time * 10) % 10 == 0:  # Log every second
                self.get_logger().info(f'📊 Progress: {progress:.0f}% - {current_action["name"]}')
            
            # Check if action duration has elapsed
            if elapsed_time >= current_action['duration']:
                # Action completed
                self.action_in_progress = False
                self.get_logger().info(f'✅ Action completed: {current_action["name"]}')
                
                # Turn off LED
                self.control_led(False)
                
                # Publish completion status
                status_msg = String()
                status_msg.data = f"Completed: {current_action['name']}"
                self.action_status_pub.publish(status_msg)
                
                # Wait a moment before next action
                time.sleep(1.0)
                
                # Move to next action
                self.current_action_index += 1
                
                if self.current_action_index < len(self.action_sequence):
                    # Start next action after a brief pause
                    self.get_logger().info(f'⏸️  Pausing 2 seconds before next action...')
                    self.pause_timer = self.create_timer(2.0, self.start_next_action_callback)
                else:
                    # All actions completed
                    self.sequence_completed = True
                    self.get_logger().info('🏁 Complete sequence finished!')
                    
                    # Publish final status
                    status_msg = String()
                    status_msg.data = "All actions completed successfully"
                    self.action_status_pub.publish(status_msg)
                    
                    # Option to restart sequence
                    self.get_logger().info('🔄 Restarting sequence in 5 seconds...')
                    self.restart_timer = self.create_timer(5.0, self.restart_sequence_callback)
    
    def start_next_action_callback(self):
        """Callback to start next action"""
        self.pause_timer.destroy()  # Remove the timer
        self.start_action_sequence()
    
    def restart_sequence_callback(self):
        """Callback to restart the entire sequence"""
        self.restart_timer.destroy()  # Remove the timer
        self.current_action_index = 0
        self.sequence_completed = False
        self.get_logger().info('🔄 Restarting action sequence...')
        self.start_action_sequence()
    
    def destroy_node(self):
        """Clean shutdown"""
        # Turn off LED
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
    node = XArmUSBActionLEDController()
    
    print("🤖 xArm USB Action-LED Controller Started")
    print("💡 LED turns ON during action execution")
    print("🔴 LED turns OFF when action completes")
    print("📊 Publishing to:")
    print("   - /xarm/action_status (String)")
    print("   - /arduino/led_status (Bool)")
    print("🔄 Action Sequence:")
    
    # Print action sequence
    action_sequence = [
        'Initialize - Home Position (2.0s)',
        'Move to Pick Position (3.0s)',
        'Lower to Object (2.5s)',
        'Grab Object (2.0s)',
        'Lift Object (3.0s)',
        'Move to Drop Position (2.5s)',
        'Lower to Drop (3.0s)',
        'Release Object (2.0s)'
    ]
    
    for i, action in enumerate(action_sequence, 1):
        print(f"   {i}. {action}")
    
    print("🔄 Sequence will restart automatically after completion")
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