from launch import LaunchDescription

def generate_launch_description():
    raise RuntimeError(
        'navigation: hardware integration is not implemented. '
        'Complete the pinned SDK/ROS integration, native ABI checks, collision geometry for custom gait, independent watchdog, '
        'TF/sensors and the selected profile. See docs/backlog.md. '
        'dev.launch.py is available without hardware.')
