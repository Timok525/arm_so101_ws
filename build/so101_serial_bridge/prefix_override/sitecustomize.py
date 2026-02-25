import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/xy_w/arm_so101_ws/install/so101_serial_bridge'
