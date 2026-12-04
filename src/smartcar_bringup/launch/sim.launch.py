"""虚拟仿真一键启动：没有场地/没上电也能跑通整条链路。

和实车的唯一区别：
    - 用 virtual_sim 代替“厂家底盘 + 相机 + 雷达”，话题名完全相同；
    - 没有 nav2：合成小世界直接跳过导航；地图模式（sim_map 非空）
      启动 sim_nav（A* + 纯跟踪）把车开到路线终点，再做最后一段泊车；
    - 泊车在仿真里用深度测距（正交视角下二维码高度占比不随距离变化）。

地图模式下的完整演示流程（URL 码 → 车间）：
    dock_1 墙上的 URL 码下单 → 按类别映射到 dock_2/3/4 →
    sim_nav 开过去 → 车间墙前的 PARK 码引导泊车 → DONE → auto_loop 复位

用法：
    ros2 launch smartcar_bringup sim.launch.py
    ros2 launch smartcar_bringup sim.launch.py start_web_video:=true
    ros2 launch smartcar_bringup sim.launch.py enable_mission:=false
    # URL 二维码联调：仿真板换成 URL 码 + 车上跑物品查询服务
    ros2 launch smartcar_bringup sim.launch.py qr_asset:=url_food \
        start_qr_server:=true
    # 用小车自己的地图当场地（自动启用 sim_nav / 关掉障碍急停）
    ros2 launch smartcar_bringup sim.launch.py qr_asset:=url_food \
        start_qr_server:=true sim_map:=/path/to/WHEELTEC.yaml \
        start_web_video:=true enable_line:=false

查看：
    浏览器 http://<车IP>:8080/stream?topic=/hud/image   （start_web_video:=true）
    ros2 topic echo /mission/state
    ros2 topic echo /mission/nav_status
    ros2 topic echo /control/parking_state
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction)
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context):
    """按 sim_map 是否为空组装节点：地图模式启用 sim_nav、关掉障碍急停。"""
    sim_map = context.launch_configurations.get('sim_map', '').strip()
    map_mode = bool(sim_map)

    params_file = LaunchConfiguration('params_file')
    params_sim_file = LaunchConfiguration('params_sim_file')
    params_skipnav_file = LaunchConfiguration('params_skipnav_file')
    destinations_file = LaunchConfiguration('destinations_file')
    qr_order_file = LaunchConfiguration('qr_order_file')
    waypoints_file = LaunchConfiguration('waypoints_file')
    park_markers = LaunchConfiguration('park_markers')

    enable_line = LaunchConfiguration('enable_line')
    enable_parking = LaunchConfiguration('enable_parking')
    enable_mission = LaunchConfiguration('enable_mission')
    enable_hud = LaunchConfiguration('enable_hud')
    enable_qr_order = LaunchConfiguration('enable_qr_order')
    start_qr_server = LaunchConfiguration('start_qr_server')
    qr_server_port = LaunchConfiguration('qr_server_port')
    qr_asset = LaunchConfiguration('qr_asset')
    start_web_video = LaunchConfiguration('start_web_video')

    actions = []

    # ---------------- 仿真世界 ----------------
    actions.append(Node(
        package='virtual_sim', executable='sim_node',
        name='virtual_sim', output='screen',
        # auto_loop 等演示参数在 params_sim.yaml 的 virtual_sim 段；
        # qr_asset / map_yaml / 泊车码板不在任何具名段，用通配 dict 传即可生效
        parameters=[params_file, params_sim_file, {
            'qr_asset': qr_asset,
            'map_yaml': sim_map,
            'waypoints_file': waypoints_file,
            'park_markers': park_markers,
        }]))

    if map_mode:
        # 地图模式没有 nav2：sim_nav 订阅 /mission/nav_start，
        # A* 规划 + 纯跟踪发 /cmd_vel，到点发 /mission/nav_done
        actions.append(Node(
            package='virtual_sim', executable='sim_nav_node',
            name='sim_nav', output='screen',
            parameters=[params_file, {
                'waypoints_file': waypoints_file,
                'map_yaml': sim_map,
            }]))

    actions.append(LogInfo(msg=(
        '[sim] 地图模式：sim_nav A* 导航 + PARK 码泊车' if map_mode else
        '[sim] 合成小世界：无 nav2，二维码下单后直接泊车')))

    # ---------------- 感知 ----------------
    actions.append(Node(
        package='vision_detect', executable='vision_node',
        name='vision_detect', output='screen',
        parameters=[params_file]))

    # ---------------- 控制 ----------------
    if not map_mode:
        # 地图模式不跑避障：门洞/车间只有 0.3 m 宽，
        # 深度 ROI 侧向射线会误触发急停（导航路径本身已带离墙余量）
        actions.append(Node(
            package='obstacle_avoider', executable='obstacle_node',
            name='obstacle_avoider', output='screen',
            parameters=[params_file]))
    actions.append(Node(
        package='cmd_vel_arbiter', executable='arbiter_node',
        name='cmd_vel_arbiter', output='screen',
        parameters=[params_file]))
    actions.append(Node(
        package='line_follower', executable='line_follower_node',
        name='line_follower', output='screen',
        parameters=[params_file],
        condition=IfCondition(enable_line)))
    actions.append(Node(
        package='parking', executable='parking_node',
        name='parking', output='screen',
        # 仿真专用标定（深度测距）写在 params_sim.yaml 的 parking 段：
        # launch dict 会变成 /** 通配段，压不过 params.yaml 的具名段
        parameters=[params_file, params_sim_file],
        condition=IfCondition(enable_parking)))

    # ---------------- 任务 ----------------
    mission_params = [params_file, params_sim_file]
    if not map_mode:
        # 合成小世界没有导航节点：skip_navigation=true 直接进泊车。
        # 具名段压过通配传参，所以用单独的参数文件覆盖（见该文件头注释）
        mission_params.append(params_skipnav_file)
    mission_params.append({'destinations_file': destinations_file})
    actions.append(Node(
        package='mission_manager', executable='mission_node',
        name='mission_manager', output='screen',
        parameters=mission_params,
        condition=IfCondition(enable_mission)))
    # URL 二维码：查网站 → 类别映射加工点 → /mission/order
    actions.append(Node(
        package='qr_order_resolver', executable='order_node',
        name='qr_order_resolver', output='screen',
        parameters=[params_file, params_sim_file,
                    {'config_file': qr_order_file}],
        condition=IfCondition(enable_qr_order)))
    actions.append(ExecuteProcess(
        cmd=['python3', '-m', 'qr_order_resolver.item_server',
             '--host', '0.0.0.0',
             '--port', qr_server_port,
             '--data-file', PathJoinSubstitution(
                 [FindPackageShare('qr_order_resolver'),
                  'data', 'items.json'])],
        output='screen',
        condition=IfCondition(start_qr_server)))

    # ---------------- 交互 ----------------
    actions.append(Node(
        package='hud', executable='hud_node',
        name='hud', output='screen',
        parameters=[params_file],
        condition=IfCondition(enable_hud)))
    actions.append(Node(
        package='web_video_server', executable='web_video_server',
        name='web_video_server', output='screen',
        condition=IfCondition(start_web_video)))

    return actions


def generate_launch_description():
    config_dir = PathJoinSubstitution(
        [FindPackageShare('smartcar_bringup'), 'config'])

    declared = [
        DeclareLaunchArgument(
            'params_file', default_value=PathJoinSubstitution(
                [config_dir, 'params.yaml']),
            description='全局参数文件'),
        DeclareLaunchArgument(
            'params_sim_file', default_value=PathJoinSubstitution(
                [config_dir, 'params_sim.yaml']),
            description='仿真专用覆盖（具名段，优先级高于通配覆盖）'),
        DeclareLaunchArgument(
            'params_skipnav_file', default_value=PathJoinSubstitution(
                [config_dir, 'params_sim_skipnav.yaml']),
            description='仅合成小世界用的 skip_navigation=true 覆盖'),
        DeclareLaunchArgument(
            'destinations_file', default_value=PathJoinSubstitution(
                [config_dir, 'destinations.yaml']),
            description='二维码 destination → 路线名 的别名表'),
        DeclareLaunchArgument(
            'qr_order_file', default_value=PathJoinSubstitution(
                [config_dir, 'qr_order.yaml']),
            description='URL 二维码：类别/物品 → 加工点路线映射'),
        DeclareLaunchArgument(
            'waypoints_file', default_value=PathJoinSubstitution(
                [config_dir, 'waypoints.yaml']),
            description='航点/路线文件（sim_nav 与泊车码板共用）'),
        DeclareLaunchArgument(
            'park_markers', default_value='dock_2,dock_3,dock_4',
            description='地图模式下画 PARK 码板的航点名（逗号分隔）'),
        DeclareLaunchArgument('enable_line', default_value='true'),
        DeclareLaunchArgument('enable_parking', default_value='true'),
        DeclareLaunchArgument('enable_mission', default_value='true'),
        DeclareLaunchArgument('enable_hud', default_value='true'),
        DeclareLaunchArgument('enable_qr_order', default_value='true'),
        DeclareLaunchArgument('start_qr_server', default_value='false'),
        DeclareLaunchArgument('qr_server_port', default_value='3000'),
        # 仿真里的固定二维码板：legacy（旧 JSON 码）/
        # url_food / url_daily / url_electronics（URL 码）/
        # park（车间泊车码）
        DeclareLaunchArgument('qr_asset', default_value='legacy'),
        # 空=合成 6m 世界；指向 map_server 的 YAML（如车上 WHEELTEC.yaml）
        # 则用小车自己的地图当仿真场地，并自动启用 sim_nav
        DeclareLaunchArgument(
            'sim_map', default_value='',
            description='真实栅格地图 YAML；空=合成小世界'),
        DeclareLaunchArgument('start_web_video', default_value='false'),
    ]

    return LaunchDescription(
        declared + [OpaqueFunction(function=_launch_setup)])
