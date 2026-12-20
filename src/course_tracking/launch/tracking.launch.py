"""Adapted from course_ugv/launch/classic_world.launch.py (docs/COURSE_LICENSE)."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    Shutdown,
    UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Arg
from launch.substitutions import OrSubstitution
from launch.substitutions import PathJoinSubstitution as Join
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def launch_from(package, filename, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            Join([FindPackageShare(package), "launch", filename])
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    here = FindPackageShare("course_tracking")
    tb3 = FindPackageShare("turtlebot3_gazebo")
    defaults = {
        "gui": "false",
        "live": "false",
        "rviz": "false",
        "controller": "pid",
        "route": "line",
        "entry": "1.0",
        "exit_length": "1.0",
        "speed": "0.15",
        "frequency": "20.0",
        "span": "4.0",
        "radius": "1.0",
        "amplitude": "0.30",
        "wavelength": "4.0",
        "offset": "0.0",
        "yaw_deg": "0.0",
        "case_id": "single",
        "output": "run.csv",
        "weights": Join([here, "model", "bc.bin"]),
        "world": Join([tb3, "worlds", "empty_world.world"]),
    }
    args = [
        DeclareLaunchArgument(
            k,
            default_value=v,
            choices={
                "controller": ["pid", "mpc", "bc"],
                "route": ["line", "turn", "sine", "uturn"],
            }.get(k),
        )
        for k, v in defaults.items()
    ]
    numeric = (
        "offset", "yaw_deg", "span", "radius", "amplitude", "wavelength",
        "entry", "exit_length", "speed", "frequency",
    )
    params = {
        k: ParameterValue(Arg(k), value_type=float if k in numeric else str)
        for k in (
            "controller",
            "route",
            *numeric,
            "weights",
            "case_id",
            "output",
        )
    }
    params["live"] = ParameterValue(Arg("live"), value_type=bool)
    return LaunchDescription(
        args
        + [
            SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
            UnsetEnvironmentVariable(
                "DISPLAY",
                condition=UnlessCondition(OrSubstitution(Arg("gui"), Arg("rviz"))),
            ),
            launch_from(
                "gazebo_ros",
                "gzserver.launch.py",
                {
                    "world": Arg("world"),
                    "params_file": Join([here, "config", "clock.yaml"]),
                },
            ),
            ExecuteProcess(
                cmd=[
                    "gzclient",
                    [
                        "--gui-client-plugin=",
                        Join(
                            [
                                FindPackagePrefix("course_tracking"),
                                "lib",
                                "libpath_overlay.so",
                            ]
                        ),
                    ],
                ],
                condition=IfCondition(Arg("gui")),
                output="screen",
            ),
            launch_from(
                "turtlebot3_gazebo",
                "robot_state_publisher.launch.py",
                {"use_sim_time": "true"},
            ),
            launch_from(
                "turtlebot3_gazebo",
                "spawn_turtlebot3.launch.py",
                {"x_pose": "0.0", "y_pose": "0.0"},
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                condition=IfCondition(Arg("rviz")),
                arguments=["-d", Join([here, "config", "tracking.rviz"])],
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="course_tracking",
                executable="tracker",
                output="screen",
                parameters=[dict(params, use_sim_time=True)],
                on_exit=Shutdown(),
            ),
        ]
    )
