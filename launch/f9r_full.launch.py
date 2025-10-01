# gnss_aggregator/launch/f9r_full.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    # базовые аргументы
    device_arg = DeclareLaunchArgument(
        'device',
        default_value='/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00',
        description='u-blox serial device'
    )
    rtcm_topic_arg = DeclareLaunchArgument(
        'rtcm_topic',
        default_value='/ntrip_client/rtcm',
        description='Topic with raw bytes (RTCM/UBX) for receiver input'
    )
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/odom',
        description='Odometry topic used by ESF publisher'
    )
    esf_hz_arg = DeclareLaunchArgument(
        'esf_hz',
        default_value='10.0',
        description='ESF-MEAS publish rate, Hz'
    )
    min_speed_arg = DeclareLaunchArgument(
        'min_speed_mps',
        default_value='0.03',
        description='Zero-speed deadband (m/s)'
    )

    # NTRIP аргументы
    caster_arg = DeclareLaunchArgument('caster', default_value='10.0.0.4', description='NTRIP caster host/IP')
    ntrip_port_arg = DeclareLaunchArgument('ntrip_port', default_value='2101', description='NTRIP caster port')
    mount_arg = DeclareLaunchArgument('mount', default_value='BASE', description='NTRIP mountpoint')
    user_arg = DeclareLaunchArgument('user', default_value='rover', description='NTRIP username')
    password_arg = DeclareLaunchArgument(
        'password',
        default_value=EnvironmentVariable('NTRIP_PASSWORD', default_value=''),
        description='NTRIP password (or set env NTRIP_PASSWORD)'
    )

    # launch configurations
    device      = LaunchConfiguration('device')
    rtcm_topic  = LaunchConfiguration('rtcm_topic')
    odom_topic  = LaunchConfiguration('odom_topic')
    esf_hz      = LaunchConfiguration('esf_hz')
    min_speed   = LaunchConfiguration('min_speed_mps')

    caster      = LaunchConfiguration('caster')
    ntrip_port  = LaunchConfiguration('ntrip_port')
    mount       = LaunchConfiguration('mount')
    user        = LaunchConfiguration('user')
    password    = LaunchConfiguration('password')

    # 1) U-blox узел
    ublox = Node(
        package='ublox_gps',
        executable='ublox_gps_node',
        name='ublox_gps_node',
        output='screen',
        parameters=[{
            'device': device,
            'config_on_startup': False,
            'publish': {'nav': {'pvt': True, 'att': True, 'status': True}}
        }],
        remappings=[('/rtcm', rtcm_topic)],
        respawn=True, respawn_delay=1.0
    )

    # 2) ESF-публикатор (из /odom → сырой UBX в rtcm_topic)
    esf = Node(
        package='gnss_aggregator',
        executable='esf_from_odom_pub',
        name='esf_from_odom_pub',
        output='screen',
        parameters=[{
            'odom_topic': odom_topic,
            'rtcm_topic': rtcm_topic,
            'publish_hz': esf_hz,
            'min_speed_mps': min_speed
        }],
        respawn=True, respawn_delay=1.0
    )

    # 3) Агрегатор состояния F9R
    f9r_state = Node(
        package='gnss_aggregator',
        executable='f9r_state_node',
        name='f9r_state_node',
        output='screen',
        respawn=True, respawn_delay=1.0
    )

    # 4) NTRIP-клиент
    ntrip = Node(
        package='gnss_aggregator',
        executable='ntrip_to_topic',
        name='ntrip_to_topic',
        output='screen',
        arguments=[
            '--caster', caster,
            '--port',   ntrip_port,
            '--mount',  mount,
            '--user',   user,
            '--topic',  rtcm_topic,
            # при желании можно добавить: '--http10'
        ],
        respawn=True, respawn_delay=2.0
    )

    return LaunchDescription([
        device_arg, rtcm_topic_arg, odom_topic_arg, esf_hz_arg, min_speed_arg,
        caster_arg, ntrip_port_arg, mount_arg, user_arg, password_arg,
        ublox, esf, f9r_state, ntrip
    ])