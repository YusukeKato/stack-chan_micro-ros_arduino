"""Start the StackChan conversation node, and optionally the micro-ROS Agent and VOICEVOX.

  ros2 launch stackchan_ros2 talk.launch.py
  ros2 launch stackchan_ros2 talk.launch.py agent:=true voicevox:=true

agent:=true / voicevox:=true run them with Docker (same commands as in the README).
Leave them false when you already run them yourself (the ports would conflict).
For options not listed here, use `ros2 run stackchan_ros2 stackchan_talk --help`.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# launch argument -> stackchan_talk option (empty value: use the node's default)
TALK_OPTIONS = {
    "engine": "--engine",
    "speaker": "--speaker",
    "chat_model": "--chat-model",
    "stt_model": "--stt-model",
}


def talk_node(context):
    args = []
    for name, option in TALK_OPTIONS.items():
        value = LaunchConfiguration(name).perform(context)
        if value:
            args += [option, value]
    if LaunchConfiguration("no_body").perform(context).lower() in ("true", "1"):
        args.append("--no-body")
    return [Node(package="stackchan_ros2", executable="stackchan_talk", arguments=args, output="screen")]


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value="") for name in TALK_OPTIONS]
    return LaunchDescription(
        declared
        + [
            DeclareLaunchArgument("no_body", default_value="false", description="do not move the head or the face"),
            DeclareLaunchArgument("agent", default_value="false", description="run the micro-ROS Agent (Docker)"),
            DeclareLaunchArgument("agent_port", default_value="8888"),
            DeclareLaunchArgument("voicevox", default_value="false", description="run the VOICEVOX engine (Docker)"),
            ExecuteProcess(
                cmd=[
                    "docker", "run", "--rm", "--net=host", "microros/micro-ros-agent:jazzy",
                    "udp4", "--port", LaunchConfiguration("agent_port"), "-v6",
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration("agent")),
            ),
            ExecuteProcess(
                cmd=["docker", "run", "--rm", "-p", "50021:50021", "voicevox/voicevox_engine:cpu-latest"],
                output="log",
                condition=IfCondition(LaunchConfiguration("voicevox")),
            ),
            OpaqueFunction(function=talk_node),
        ]
    )
