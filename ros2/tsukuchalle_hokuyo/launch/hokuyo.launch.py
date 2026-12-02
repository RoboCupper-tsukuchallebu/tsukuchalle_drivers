"""Start urg_node2 for the Hokuyo UTM-30LX and bring it to the active state.

urg_node2 is a lifecycle node: started on its own it stays "unconfigured" and publishes nothing.
Its own launch file (urg_node2.launch.py) cannot be used because it always reads params_ether.yaml
(Ethernet), so this file does the same configure -> activate steps with a parameter file given from outside.

If the sensor cannot be opened, configure fails and the node stays unconfigured. This launch file then
stops with exit status 1, so that the container exits and `restart: on-failure` tries again. (A plain Shutdown event
would end with status 0, which `on-failure` does not restart; an exception in an action makes `ros2 launch` exit with 1.)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def fail_because_sensor_not_opened(context):
    raise RuntimeError('urg_node2 could not open the sensor (see the urg_node2 error in this log); exiting with status 1 '
                       'so that the container restarts')


def generate_launch_description():
    urg_node = LifecycleNode(
        package='urg_node2',
        executable='urg_node2_node',
        # The topic is /scan (urg_node2 publishes the relative name "scan").
        name='urg_node2',
        namespace='',
        parameters=[LaunchConfiguration('params_file')],
        output='screen',
    )

    configure_on_start = RegisterEventHandler(
        OnProcessStart(
            target_action=urg_node,
            on_start=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(urg_node),
                transition_id=Transition.TRANSITION_CONFIGURE))],
        ))
    activate_when_configured = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=urg_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(urg_node),
                transition_id=Transition.TRANSITION_ACTIVATE))],
        ))
    exit_when_configure_failed = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=urg_node,
            start_state='configuring',
            goal_state='unconfigured',
            entities=[OpaqueFunction(function=fail_because_sensor_not_opened)],
        ))

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='/config/hokuyo.yaml',
                              description='urg_node2 parameter file (compose mounts ros2/config/hokuyo.yaml)'),
        urg_node,
        configure_on_start,
        activate_when_configured,
        exit_when_configure_failed,
    ])
