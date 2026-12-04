from launch import LaunchDescription

def generate_launch_description():
    raise RuntimeError(
        'navigation: hardware integration is not implemented. '
        'Implement and bench-test FreeDog SDK safety, independent watchdog, '
        'TF/sensors and the selected profile. See docs/backlog.md. '
        'dev.launch.py is available without hardware.')
