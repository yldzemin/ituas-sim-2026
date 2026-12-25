"""
ITUAS tekne simulasyonu: Gazebo + water_physics (VRX kaynakli dalga, kaldirma, ruzgar) + Gazebo akinti.

Ornekler:
  ros2 launch sim_files start_sim.launch.py
  ros2 launch sim_files start_sim.launch.py wave_gain:=0.2 wave_period:=3
  ros2 launch sim_files start_sim.launch.py wind_speed:=4 wind_dir:=90 wind_gust:=1
  ros2 launch sim_files start_sim.launch.py current_x:=0.3
  ros2 launch sim_files start_sim.launch.py nvidia:=false     (hibrit laptopta dahili GPU'yu kullan)
Calisirken dalga/akinti: ros2 param set /disturbance wave_gain 0.3   (bkz. disturbance_node.py)
"""
import os
import re
import subprocess
import tempfile

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory,
                                         PackageNotFoundError)
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_world(context):
    """World dosyasindaki USVWind degerlerini launch argumanlariyla degistirip gecici kopya yazar."""
    world = LaunchConfiguration('world').perform(context)
    txt = open(world).read()
    subs = {
        'wind_mean_velocity': LaunchConfiguration('wind_speed').perform(context),
        'wind_direction': LaunchConfiguration('wind_dir').perform(context),
        'var_wind_gain_constants': LaunchConfiguration('wind_gust').perform(context),
    }
    for tag, val in subs.items():
        txt = re.sub(rf'<{tag}>[^<]*</{tag}>', f'<{tag}>{float(val)}</{tag}>', txt)
    # Kopyayi orijinalin yanina yaz ki world'deki goreli yollar (orn. maps/*.dae) bozulmasin
    out = os.path.join(os.path.dirname(world), '.run_' + os.path.basename(world))
    try:
        with open(out, 'w') as f:
            f.write(txt)
    except OSError:
        out = os.path.join(tempfile.gettempdir(), 'ituas_' + os.path.basename(world))
        with open(out, 'w') as f:
            f.write(txt)
    return out, os.path.dirname(world)


def nvidia_offload_env(choice):
    """Hibrit grafikli (PRIME on-demand) laptopta Gazebo'yu NVIDIA kartinda calistiran ortam degiskenleri.

    On-demand modda OpenGL programlari dahili GPU'da (orn. Intel Iris Xe) calisir; bu sahnede GUI
    orada donabiliyor. auto: NVIDIA surucusu yukluyse ve X sunucusu NVIDIA'yi offload icin sunuyorsa
    (xrandr'da NVIDIA-G0) acar. NVIDIA'siz bilgisayarlarda ve "prime-select nvidia" modunda hicbir sey yapmaz.
    """
    choice = choice.strip().lower()
    env = {'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'}
    if choice in ('true', '1', 'yes', 'on'):
        return env
    if choice in ('false', '0', 'no', 'off'):
        return {}
    if choice != 'auto':
        raise RuntimeError(f"nvidia argumani auto, true ya da false olmali (verilen: '{choice}')")
    if os.environ.get('__GLX_VENDOR_LIBRARY_NAME') or os.environ.get('__NV_PRIME_RENDER_OFFLOAD'):
        return {}  # kullanici kendisi ayarlamis
    if not os.path.exists('/proc/driver/nvidia/version'):
        return {}  # NVIDIA surucusu yuklu degil
    try:
        providers = subprocess.run(['xrandr', '--listproviders'], capture_output=True,
                                   text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    return env if 'NVIDIA-G0' in providers else {}


def launch_gazebo(context, *args, **kwargs):
    world_file, world_dir = make_world(context)
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    gpu_env = nvidia_offload_env(LaunchConfiguration('nvidia').perform(context))
    gpu_actions = [SetEnvironmentVariable(k, v) for k, v in gpu_env.items()]
    if gpu_env:
        gpu_actions.append(LogInfo(msg='Gazebo NVIDIA GPU ile calisiyor (PRIME offload). '
                                       'Dahili GPU icin: nvidia:=false'))
    return gpu_actions + [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', world_dir),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': f'-r -v 3 {world_file}',
                'on_exit_shutdown': 'true',
            }.items()),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('sim_files')

    try:
        wp_prefix = get_package_prefix('water_physics')
        wp_share = get_package_share_directory('water_physics')
    except PackageNotFoundError:
        raise RuntimeError(
            "water_physics paketi bulunamadi. Workspace'i derleyip source et: "
            "colcon build && source install/setup.bash")

    with open(os.path.join(pkg_share, 'urdf', 'ship.urdf'), 'r') as f:
        robot_description = f.read()

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(pkg_share, 'worlds', 'itu_golet.sdf')),
        DeclareLaunchArgument('controller', default_value='false'),
        DeclareLaunchArgument('nvidia', default_value='auto',
                              description='auto/true/false: hibrit laptopta Gazebo NVIDIA kartinda calissin mi'),
        DeclareLaunchArgument('wind_speed', default_value='0.0', description='ortalama ruzgar, m/s'),
        DeclareLaunchArgument('wind_dir', default_value='0.0', description='ruzgarin dogru estigi yon, derece (x ekseninden)'),
        DeclareLaunchArgument('wind_gust', default_value='0.0', description='ruzgar dalgalanma kazanci'),
        DeclareLaunchArgument('wave_gain', default_value='0.0'),
        DeclareLaunchArgument('wave_period', default_value='3.0'),
        DeclareLaunchArgument('wave_dir', default_value='0.0', description='derece'),
        DeclareLaunchArgument('current_x', default_value='0.0', description='m/s'),
        DeclareLaunchArgument('current_y', default_value='0.0', description='m/s'),
    ]

    env = [
        # package://sim_files/... yollari icin
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_share, '..')),
        # Su fizigi eklentileri (libPolyhedraBuoyancyDrag.so, libUSVWind.so, libWaveVisual.so)
        # ve su yuzeyi modeli (coast_waves). Paketin hook'lari da bunlari ayarlar; burada garanti olsun.
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(wp_prefix, 'lib')),
        AppendEnvironmentVariable('LD_LIBRARY_PATH', os.path.join(wp_prefix, 'lib')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(wp_share, 'models')),
    ]

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn_boat = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'boat', '-x', '0', '-y', '0', '-z', '0.5'])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/model/boat/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/boat/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/model/boat/joint/left_prop_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
            '/model/boat/joint/right_prop_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
            '/vrx/debug/wind/speed@std_msgs/msg/Float32[gz.msgs.Float',
            '/vrx/debug/wind/direction@std_msgs/msg/Float32[gz.msgs.Float',
        ],
        remappings=[('/model/boat/odometry', '/odom'), ('/model/boat/pose', '/tf')])

    disturbance = Node(
        package='water_physics', executable='disturbance_node.py', name='disturbance', output='screen',
        parameters=[{
            'wave_gain': LaunchConfiguration('wave_gain'),
            'wave_period': LaunchConfiguration('wave_period'),
            'wave_direction_deg': LaunchConfiguration('wave_dir'),
            'current_x': LaunchConfiguration('current_x'),
            'current_y': LaunchConfiguration('current_y'),
            'use_sim_time': True,
        }])

    ship_controller = Node(
        package='sim_files', executable='ship_controller', output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'ship.yaml'), {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('controller')))

    return LaunchDescription(args + env + [
        OpaqueFunction(function=launch_gazebo),
        robot_state_publisher,
        spawn_boat,
        bridge,
        disturbance,
        ship_controller,
    ])
