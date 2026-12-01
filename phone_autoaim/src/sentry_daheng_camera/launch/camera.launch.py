from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=Path(get_package_share_directory('sentry_daheng_camera'))
    params={'use_sim_time':False}
    defaults=dict(serial_number='',expected_model='MER2-630-60U3C',pixel_mode='color',trigger_mode='continuous',trigger_source='Line0',
                  camera_info_path='',calibration_save_path='',lens_id='')
    actions=[DeclareLaunchArgument('namespace',default_value='red_standard_robot1')]
    for name,value in defaults.items():
        actions.append(DeclareLaunchArgument(name,default_value=value))
        params[name]=ParameterValue(LaunchConfiguration(name),value_type=str)
    for name,value,typ in [('exposure_us','5000.0',float),('gain_db','0.0',float),('frame_rate','10.0',float),
                           ('width','0',int),('height','0',int),
                           ('usb_transfer_size','1048576',int),('usb_transfer_count','8',int)]:
        actions.append(DeclareLaunchArgument(name,default_value=value))
        params[name]=ParameterValue(LaunchConfiguration(name),value_type=typ)
    camera=Node(package='sentry_daheng_camera',executable='daheng_camera',name='daheng_camera',
                namespace=LaunchConfiguration('namespace'),parameters=[str(share/'config/mer2_630.yaml'),params],output='screen')
    actions.extend([camera,RegisterEventHandler(OnProcessExit(target_action=camera,
        on_exit=[EmitEvent(event=Shutdown(reason='Daheng camera process exited'))]))])
    return LaunchDescription(actions)
