"""
ITUAS tekne simulasyonu: Gazebo + water_physics (su, dalga, akinti, ruzgar) + sim_control (ayarlar, sensorler).

Ornekler:
  ros2 launch sim_files start_sim.launch.py                                   durgun golet
  ros2 launch sim_files start_sim.launch.py panel:=true                       kontrol paneliyle
  ros2 launch sim_files start_sim.launch.py config:=yaris_gunu                hazir ayar (sim_control/presets)
  ros2 launch sim_files start_sim.launch.py config:=/yol/ayarim.yaml          panelden kaydedilen dosya
  ros2 launch sim_files start_sim.launch.py course:=teknofest wave_height:=0.15 wind_speed:=5
  ros2 launch sim_files start_sim.launch.py course:=norvec task:=3.1            Njord gorevleri: 1, 2, 3.1, 3.2, 4.1, 4.2
  ros2 launch sim_files start_sim.launch.py course:=misir task:=9.3 environment:=acik_su       ICMTC gorevleri: 9.2-9.5
  ros2 launch sim_files start_sim.launch.py set:="force.lift=false lidar.noise.enabled=true"
  ros2 launch sim_files start_sim.launch.py gui:=false                        penceresiz
  ros2 launch sim_files start_sim.launch.py record:=true                      butun topicleri kaydet (panel: Kayitlar)
  ros2 launch sim_files start_sim.launch.py network:=true                     topicler agdaki baska bilgisayarlardan da gorunsun
  ros2 launch sim_files start_sim.launch.py nvidia:=false     (hibrit laptopta dahili GPU'yu kullan)
Calisirken: panel ya da  ros2 param set /disturbance waves.height 0.3,  ros2 param set /sensors lidar.noise.enabled true
"""
import math
import os
import subprocess
import tempfile

import yaml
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

POINTS = os.path.join(os.environ.get('ITUAS_FOLDER') or os.path.expanduser('~/.ros/ituas'), 'parkur_noktalari.yaml')
# Kisa argumanlar -> ayar anahtarlari (tamami: sim_control/catalog.py)
SHORTCUTS = {
    'gui': 'world.window',
    'environment': 'world.environment',
    'boat': 'world.boat',
    'wind_speed': 'wind.speed',
    'wind_dir': 'wind.direction',
    'wave_height': 'waves.height',
    'wave_period': 'waves.period',
    'wave_dir': 'waves.direction',
}
COURSES = {'misir': 'world.course_egypt', 'norvec': 'world.course_norway', 'teknofest': 'world.course'}
# (ayar, Gazebo konusu, ROS turu, Gazebo turu, ROS konusu)
SENSORS = [
    ('world.lidar', '/scan/points', 'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked', '/velodyne_points'),
    ('world.camera', '/camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image', '/camera/image_raw'),
    ('world.depth', '/camera/depth/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image', '/camera/depth/image_raw'),
    ('world.imu', '/imu/data', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU', '/imu/data'),
    ('world.gps', '/gps/fix', 'sensor_msgs/msg/NavSatFix', 'gz.msgs.NavSat', '/gps/fix'),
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
    if given('course'):
        config.update(dict.fromkeys(COURSES.values(), False))
        config[COURSES.get(given('course'), 'world.course')] = given('course') in COURSES or given('course')
    if given('task'):
        config['world.egypt_task' if config['world.course_egypt'] else 'world.norway_task'] = given('task')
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
    """Gecici dosyayi temel world'un yanina yazar ki icindeki goreli yollar bozulmasin.
    Adinda surec numarasi vardir: ayni anda acilan iki simulasyon birbirinin dosyasini ezmez"""
    folder = os.path.dirname(os.path.abspath(base))
    if not os.access(folder, os.W_OK):
        folder = tempfile.gettempdir()
    out = os.path.join(folder, f'.run_{os.getpid()}_{name}')
    with open(out, 'w') as f:
        f.write(text)
    return out


def save_points(points):
    os.makedirs(os.path.dirname(POINTS), exist_ok=True)
    with open(POINTS, 'w', encoding='utf-8') as f:
        yaml.safe_dump(points, f, allow_unicode=True, sort_keys=False, default_flow_style=None)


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


def transport_env(share):
    """Buyuk goruntuler kaybolmasin (config/fastdds.xml). Kullanici kendi ayarini vermisse ona dokunulmaz"""
    names = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_BUILTIN_TRANSPORTS')
    return {} if any(os.environ.get(n) for n in names) else {names[0]: os.path.join(share, 'config', 'fastdds.xml')}


def network_env(context):
    """ROS yalnizca bu bilgisayarda gorunur: ayni agda iki kisi simulasyon acinca motor komutlari karismasin.
    (Gazebo'nun kendi agi zaten bilgisayar ve kullanici adina gore ayridir)"""
    name = 'ROS_AUTOMATIC_DISCOVERY_RANGE'
    if LaunchConfiguration('network').perform(context).strip().lower() in ('true', '1', 'yes', 'on') or os.environ.get(name):
        return {}
    return {name: 'LOCALHOST'}


def ship_controller(context, share):
    """Kontrolcu istenmisse dugumu; derlenmemisse hicbir sey acilmadan soyler"""
    if LaunchConfiguration('controller').perform(context).strip().lower() not in ('true', '1', 'yes', 'on'):
        return []
    program = os.path.join(get_package_prefix('sim_files'), 'lib', 'sim_files', 'ship_controller')
    if not os.path.exists(program):
        raise RuntimeError('ship_controller derlenmemis: src/sim_files/src/main.cpp bos. Kodu yazip colcon build yapin '
                           'ya da controller:=true yazmadan baslatin.')
    settings = os.path.join(share, 'config', 'ship.yaml')
    files = [settings] if os.path.getsize(settings) else []    # bos parametre dosyasi dugumu acilirken kapatir
    return [Node(package='sim_files', executable='ship_controller', output='screen',
                 parameters=[*files, {'use_sim_time': True}])]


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


def make_bridge(config, course):
    """Sensorler /raw/... altina gelir, sensor node'u isleyip asil adiyla yayinlar.
    world.sensor_effects kapaliysa node aradan cikar ve kopru dogrudan asil adla yayinlar."""
    topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/model/boat/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/model/boat/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/boat/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        '/model/boat/joint/left_prop_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/boat/joint/right_prop_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double',
        '/vrx/debug/wind/speed@std_msgs/msg/Float32[gz.msgs.Float',
        '/vrx/debug/wind/direction@std_msgs/msg/Float32[gz.msgs.Float',
    ]
    for key, topic in (('world.camera', '/camera/camera_info'), ('world.depth', '/camera/depth/camera_info')):
        if config[key]:
            topics.append(topic + '@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')
    if config['world.lidar'] and not config['world.sensor_effects']:         # yoksa sensor node'u buluttan cikarir
        topics.append('/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
    raw = '/raw' if config['world.sensor_effects'] else ''
    # Teknenin nelere degdigini gercekte hicbir sensor soylemez: her zaman /raw altinda
    remap = [('/model/boat/odometry', raw + '/odom'), ('/model/boat/pose', '/tf'),
             ('/model/boat/contacts', '/raw/contacts')]
    if course is not None and 'otter' in course.data:
        topics.append('/model/otter/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')
        remap.append(('/model/otter/odometry', '/raw/otter/odom'))
    for key, topic, ros_type, gz_type, name in SENSORS:
        if config[key]:
            topics.append(f'{topic}@{ros_type}[{gz_type}')
            if raw + name != topic:
                remap.append((topic, raw + name))
    return Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                arguments=topics, remappings=remap)


def start(context, *args, **kwargs):
    from sim_control.launcher import neighbour, running_settings
    from sim_control.world import RobotBuilder, WorldBuilder
    share = get_package_share_directory('sim_files')
    controller = ship_controller(context, share)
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

    actions = [SetEnvironmentVariable(k, v) for k, v in {**transport_env(share), **network_env(context)}.items()]
    if neighbour():
        actions.append(LogInfo(msg='UYARI: bu bilgisayarda baska bir simulasyon da acik; ikisinin mesajlari karisir. '
                                   'Birini kapatin ya da ayri ROS_DOMAIN_ID ve GZ_PARTITION verin.'))
    actions += [LogInfo(msg='UYARI: ' + w) for w in world.warnings]
    points = world.points()
    remove([POINTS])                          # onceki parkurunkiler kalmasin
    if points:
        save_points(points)
        actions.append(LogInfo(msg=f'Parkurun GPS noktalari: {POINTS}'))
    actions += [AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', p)
                for p in (world.folder, os.path.join(world.folder, 'models'))]
    # Tekne dunya dosyasinin icindedir: sonradan eklenseydi Gazebo'da sifirlama (reset) onu silerdi
    boat_file = write_beside(base, 'tekne.urdf', robot.text())
    world.place('boat', boat_file, at, config['water.level'] + robot.boat.height)
    world_file = write_beside(base, os.path.basename(base), world.text())
    settings_file = running_settings(os.getpid())              # kayit, hangi kosullarda alindigini buradan ogrenir
    config.save(settings_file)
    actions += launch_gazebo(context, world_file, gui)
    actions += [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: remove([world_file, boat_file, settings_file]))),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot.text(), **sim_time}]),
        make_bridge(config, world.course),
        Node(package='water_physics', executable='disturbance_node.py', name='disturbance', output='screen',
             parameters=[sim_time]),
    ]
    if config['world.sensor_effects']:
        actions.append(Node(package='sim_control', executable='sensor_node', output='screen',
                            parameters=[{**config.of('sensors'), **robot.sensors(), 'sun': list(world.sun()),
                                         'seed': config['world.sensor_seed'], **sim_time}]))
    if gui:
        actions.append(Node(package='sim_control', executable='gui_camera', output='screen',
                            arguments=[str(at.x), str(at.y), str(at.yaw)]))
    return actions + controller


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
        option('record', 'butun topicleri ~/.ros/ituas/kayitlar altina kaydet', 'false'),
        option('network', 'true: ayni agdaki baska bilgisayarlar da topicleri gorur', 'false'),
        option('nvidia', 'auto/true/false: hibrit laptopta Gazebo NVIDIA kartinda calissin mi', 'auto'),
        # Bos birakilan asagidaki argumanlar config'teki degeri degistirmez
        option('gui', 'false: Gazebo penceresi acilmaz'),
        option('environment', 'golet ya da acik_su'),
        option('course', 'misir, norvec ya da teknofest; false: parkursuz'),
        option('task', 'parkurun gorevi. norvec: 1, 2, 3.1, 3.2, 4.1, 4.2; misir: 9.2, 9.3, 9.4, 9.5'),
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

    recorder = Node(package='sim_control', executable='record', output='screen',
                    condition=IfCondition(LaunchConfiguration('record')))

    return LaunchDescription(args + env + [OpaqueFunction(function=start), panel, recorder])
