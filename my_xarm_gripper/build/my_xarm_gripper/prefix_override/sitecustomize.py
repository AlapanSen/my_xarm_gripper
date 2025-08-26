import sys
if sys.prefix == 'C:\\pixi_ws\\.pixi\\envs\\default':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = 'C:\\pixi_ws\\my_xarm_gripper\\install\\my_xarm_gripper'
