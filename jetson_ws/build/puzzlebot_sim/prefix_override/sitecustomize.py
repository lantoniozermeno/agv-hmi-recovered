import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/docker-share/puzzlebot_ws/puzzlebot/ros2_ws/install/puzzlebot_sim'
