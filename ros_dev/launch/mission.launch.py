"""启动 cardemo_mission 任务节点（默认 dry-run）。

实机请直接运行（便于传 --arm）：
    PATH="/cardemo/gimbal_vendor/bin:$PATH" \
    PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" \
    python3 -m cardemo_mission.main --arm
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    mode = LaunchConfiguration("mode", default="dry-run")

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="dry-run",
                              choices=["dry-run", "arm"],
                              description="dry-run=不碰硬件；arm=实机"),
        ExecuteProcess(
            cmd=[
                "bash", "-c",
                'if [ "$1" = "arm" ]; then '
                '  PATH="/cardemo/gimbal_vendor/bin:$PATH" '
                '  PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" '
                '  python3 -m cardemo_mission.main --arm; '
                'else '
                '  PYTHONPATH="/cardemo/ros_dev" '
                '  python3 -m cardemo_mission.main --dry-run; '
                'fi',
                "_", mode,
            ],
            output="screen",
        ),
    ])
