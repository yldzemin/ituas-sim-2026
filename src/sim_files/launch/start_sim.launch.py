"""
ITUAS tekne simulasyonu: Gazebo + water_physics (su, dalga, akinti, ruzgar) + sim_control (ayarlar, sensorler).

Ornekler:
  ros2 launch sim_files start_sim.launch.py                                   durgun golet
  ros2 launch sim_files start_sim.launch.py panel:=true                       kontrol paneliyle
  ros2 launch sim_files start_sim.launch.py config:=yaris_gunu                hazir ayar (sim_control/presets)
  ros2 launch sim_files start_sim.launch.py config:=/yol/ayarim.yaml          panelden kaydedilen dosya
  ros2 launch sim_files start_sim.launch.py course:=true wave_height:=0.15 wind_speed:=5
  ros2 launch sim_files start_sim.launch.py set:="force.lift=false lidar.noise.enabled=true"
  ros2 launch sim_files start_sim.launch.py gui:=false                        penceresiz
  ros2 launch sim_files start_sim.launch.py nvidia:=false     (hibrit laptopta dahili GPU'yu kullan)
Calisirken: panel ya da  ros2 param set /disturbance waves.height 0.3,  ros2 param set /sensors lidar.noise.enabled true
"""
import math
import os
import subprocess
import tempfile

from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory,
                                         PackageNotFoundError)
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Kisa argumanlar -> ayar anahtarlari (tamami: sim_control/catalog.py)
SHORTCUTS = {
    'gui': 'world.window',
    'environment': 'world.environment',
    'course': 'world.course',
    'boat': 'world.boat',
    'wind_speed': 'wind.speed',
    'wind_dir': 'wind.direction',
    'wave_height': 'waves.height',
    'wave_period': 'waves.period',
    'wave_dir': 'waves.direction',
}
# (ayar, ROS konusu, ROS turu, Gazebo turu)
SENSORS = [
    ('world.lidar', '/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan'),
    ('world.camera', '/camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
    ('world.depth', '/camera/depth/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
    ('world.imu', '/imu/data', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
    ('world.gps', '/gps/fix', 'sensor_msgs/msg/NavSatFix', 'gz.msgs.NavSat'),
]


def load_config(context):
    """config dosyasi, ustune kisa argumanlar, en ustte set:=..."""
    from sim_control.config import SimulationConfig

    def given(name):
        return LaunchConfiguration(name).perform(context).strip()

    def number(name, default=0.0):
        try:
            return float(given(name) or default)
        except ValueError:
            raise RuntimeError(f"{name} sayi olmali (verilen: '{given(name)}')") from None

    config = SimulationConfig.load(given('config')) if given('config') else SimulationConfig()
    for name, key in SHORTCUTS.items():
        if given(name):
            config[key] = given(name)
    if given('wind_gust') and config['wind.speed'] > 0.0:
        config['wind.gust'] = min(0.6, number('wind_gust') / config['wind.speed'])
    if given('wave_gain'):                    # eski dalga siddeti: Pierson-Moskowitz carpani
        if not given('wave_period') and not given('config'):
            config['waves.period'] = 3.0      # wave_gain'in eski varsayilan periyodu
        config['waves.height'] = min(1.5, 0.04 * number('wave_gain') * config['waves.period'] ** 2)
    if given('current_x') or given('current_y'):
        x, y = number('current_x'), number('current_y')
        config['current.speed'], config['current.direction'] = math.hypot(x, y), math.degrees(math.atan2(y, x))
    config.update_from_text(given('set'))
    return config


def write_beside(base, name, text):
    """Gecici dosyayi temel world'un yanina yazar ki icindeki goreli yollar (orn. maps/*.dae) bozulmasin.
    Adinda surec numarasi vardir: ayni anda acilan iki simulasyon birbirinin dosyasini ezmez"""
    folder = os.path.dirname(os.path.abspath(base))
    if not os.access(folder, os.W_OK):
        folder = tempfile.gettempdir()
    out = os.path.join(folder, f'.run_{os.getpid()}_{name}')
    with open(out, 'w') as f:
        f.write(text)
    return out


def remove(paths):
    for path in paths:
        if os.path.exists(path):
            os.remove(path)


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


def launch_gazebo(context, world_file, gui):
    gpu_env = nvidia_offload_env(LaunchConfiguration('nvidia').perform(context))
    actions = [SetEnvironmentVariable(k, v) for k, v in gpu_env.items()]
    if gpu_env:
        actions.append(LogInfo(msg='Gazebo NVIDIA GPU ile calisiyor (PRIME offload). '
                                   'Dahili GPU icin: nvidia:=false'))
    mode = '' if gui else '-s --headless-rendering '
    return actions + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': f'-r -v 3 {mode}{world_file}',
                'on_exit_shutdown': 'true',
            }.items()),
    ]


def make_bridge(config):
    """Sensorler /raw/... altina gelir, sensor node'u isleyip asil adiyla yayinlar.
    world.sensor_effects kapaliysa node aradan cikar ve kopru dogrudan asil adla yayinlar."""
    topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/model/boat/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/model/boat/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/boat/joint/left_prop_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/boat/joint/right_prop_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
        '/vrx/debug/wind/speed@std_msgs/msg/Float32[gz.msgs.Float',
        '/vrx/debug/wind/direction@std_msgs/msg/Float32[gz.msgs.Float',
    ]
    if config['world.camera']:
        topics.append('/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')
    raw = '/raw' if config['world.sensor_effects'] else ''
    remap = [('/model/boat/odometry', raw + '/odom'), ('/model/boat/pose', '/tf')]
    for key, topic, ros_type, gz_type in SENSORS:
        if config[key]:
            topics.append(f'{topic}@{ros_type}[{gz_type}')
            if raw:
                remap.append((topic, raw + topic))
    return Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                arguments=topics, remappings=remap)


def start(context, *args, **kwargs):
    from sim_control.world import RobotBuilder, WorldBuilder
    share = get_package_share_directory('sim_files')
    try:
        config = load_config(context)
        base = LaunchConfiguration('world').perform(context)
        world = WorldBuilder(config, base)
        robot = RobotBuilder(config, os.path.join(share, 'urdf', 'ship.urdf'))
    except (ValueError, OSError) as e:
        raise RuntimeError(str(e)) from None
    gui = config['world.window']
    at = world.start
    sim_time = {'use_sim_time': True}

    actions = [LogInfo(msg='UYARI: ' + w) for w in world.warnings]
    actions += [AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', p)
                for p in (world.folder, os.path.join(world.folder, 'models'))]
    # Tekne dunya dosyasinin icindedir: sonradan eklenseydi Gazebo'da sifirlama (reset) onu silerdi
    boat_file = write_beside(base, 'tekne.urdf', robot.text())
    world.place('boat', boat_file, at, config['water.level'] + robot.boat.height)
    world_file = write_beside(base, os.path.basename(base), world.text())
    actions += launch_gazebo(context, world_file, gui)
    actions += [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: remove([world_file, boat_file]))),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot.text(), **sim_time}]),
        make_bridge(config),
        Node(package='water_physics', executable='disturbance_node.py', name='disturbance', output='screen',
             parameters=[sim_time]),
    ]
    if config['world.sensor_effects']:
        actions.append(Node(package='sim_control', executable='sensor_node', output='screen',
                            parameters=[{**config.of('sensors'), 'sun': list(world.sun()), **sim_time}]))
    if gui:
        actions.append(Node(package='sim_control', executable='gui_camera', output='screen',
                            arguments=[str(at.x), str(at.y), str(at.yaw)]))
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('sim_files')
    try:
        wp_prefix = get_package_prefix('water_physics')
        wp_share = get_package_share_directory('water_physics')
        get_package_prefix('sim_control')
    except PackageNotFoundError as e:
        raise RuntimeError(
            f"{e.args[0]} paketi bulunamadi. Workspace'i derleyip source et: "
            "colcon build && source install/setup.bash")

    def option(name, description, default=''):
        return DeclareLaunchArgument(name, default_value=default, description=description)

    args = [
        option('config', 'hazir ayar adi ya da YAML dosyasi; bos: durgun su, kusursuz sensorler'),
        option('set', 'herhangi ayarlar: "waves.height=0.3 force.lift=false"'),
        option('panel', 'kontrol panelini de ac', 'false'),
        option('world', 'temel world dosyasi', os.path.join(pkg_share, 'worlds', 'itu_golet.sdf')),
        option('controller', 'ship_controller node\'unu baslat', 'false'),
        option('nvidia', 'auto/true/false: hibrit laptopta Gazebo NVIDIA kartinda calissin mi', 'auto'),
        # Bos birakilan asagidaki argumanlar config'teki degeri degistirmez
        option('gui', 'false: Gazebo penceresi acilmaz'),
        option('environment', 'golet ya da acik_su'),
        option('course', 'true: TEKNOFEST parkuru'),
        option('boat', 'ship ya da boat_2025'),
        option('wind_speed', 'ortalama ruzgar, m/s'),
        option('wind_dir', 'ruzgarin dogru estigi yon, derece (x ekseninden)'),
        option('wind_gust', 'ruzgarin dalgalanmasi, m/s'),
        option('wave_height', 'belirgin dalga yuksekligi, m'),
        option('wave_gain', 'eski dalga siddeti; yukseklik = 0.04 * wave_gain * wave_period^2'),
        option('wave_period', 'dalga periyodu, s'),
        option('wave_dir', 'dalganin gittigi yon, derece'),
        option('current_x', 'akinti, m/s'),
        option('current_y', 'akinti, m/s'),
    ]

    env = [
        # package://sim_files/... yollari icin
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_share, '..')),
        # Su fizigi eklentileri ve su yuzeyi modeli. Paketin hook'lari da bunlari ayarlar; burada garanti olsun.
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(wp_prefix, 'lib')),
        AppendEnvironmentVariable('LD_LIBRARY_PATH', os.path.join(wp_prefix, 'lib')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(wp_share, 'models')),
    ]

    panel = Node(package='sim_control', executable='panel', output='screen',
                 condition=IfCondition(LaunchConfiguration('panel')))

    ship_controller = Node(
        package='sim_files', executable='ship_controller', output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'ship.yaml'), {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('controller')))

    return LaunchDescription(args + env + [OpaqueFunction(function=start), panel, ship_controller])
