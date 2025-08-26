#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import xarm
import time

class XArmUSBNode(Node):
    def __init__(self):
        super().__init__('xarm_usb_node')
        
        # Initialize xArm USB connection
        try:
            self.arm = xarm.Controller('USB', debug=True)
            self.get_logger().info('xArm connected via USB')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to xArm: {e}')
            return
        
        # Timer to run servo sequence
        self.timer = self.create_timer(2.0, self.run_sequence)
        self.step = 0
        
        self.get_logger().info('xArm USB ROS2 node started')
    
    def moveServos(self, positions, move_time=1000):
        """Move servos to positions"""
        try:
            # Convert to xarm format and move
            for i, (servo_id, position) in enumerate(positions):
                self.arm.setPosition(servo_id, position, move_time)
            
            self.get_logger().info(f'Moved servos: {positions}')
        except Exception as e:
            self.get_logger().error(f'Error moving servos: {e}')
    
    def run_sequence(self):
        """Execute the servo sequence"""
        sequence = [
            ((1,500),(2,500),(3,500),(4,500),(5,500),(6,500)),
            ((1,500),(2,500),(3,120),(4,550),(5,405),(6,395)),
            ((1,500),(2,500),(3,120),(4,550),(5,405),(6,265)),
            ((1,0),(2,500),(3,120),(4,550),(5,405),(6,265)),
            ((1,0),(2,500),(3,285),(4,745),(5,345),(6,235)),
            ((1,490),(2,500),(3,285),(4,745),(5,345),(6,235)),
            ((1,490),(2,500),(3,155),(4,650),(5,345),(6,50)),
            ((1,0),(2,500),(3,155),(4,650),(5,345),(6,50))
        ]
        
        if self.step < len(sequence):
            self.moveServos(sequence[self.step], 1000)
            self.step += 1
        else:
            self.step = 0  # Restart sequence
    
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
    node = XArmUSBNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()