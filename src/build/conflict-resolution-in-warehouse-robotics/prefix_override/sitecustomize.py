import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/vinay/ws_common_2/src/install/conflict-resolution-in-warehouse-robotics'
