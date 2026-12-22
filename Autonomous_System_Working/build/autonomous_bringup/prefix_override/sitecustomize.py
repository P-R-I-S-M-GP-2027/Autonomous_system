import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/nouran/Autonomous_system/Autonomous_System_Working/install/autonomous_bringup'
