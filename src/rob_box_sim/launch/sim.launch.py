"""РОББОКС в Gazebo Jetty: мир, spawn робота, мост ros_gz, контроллеры ros2_control.

План: docs/research/2026-11-04-gazebo-sim-navigation.md §6 (шаги 1–2).

Что поднимается:
  * ``gz sim`` без окна (``-s``), с ``--headless-rendering`` для gpu_lidar;
  * spawn робота (``ros_gz_sim create``) из топика /robot_description;
  * ros_gz_bridge: /clock, /scan, /camera/camera/imu (сырой, как OAK-D), /sim/ground_truth/odom;
  * спаунеры joint_state_broadcaster и diff_drive_controller — controller_manager
    живёт внутри плагина gz_ros2_control и читает ТОТ ЖЕ controller_manager.yaml,
    что контейнер ros2-control на роботе.

Чего здесь нет (шаг 2): robot_state_publisher и twist_mux запускаются отдельными
сервисами docker/sim/compose.yaml БОЕВЫМИ скриптами docker/main/scripts/**
(``URDF_SIM=true``, ``USE_SIM_TIME=true``). Поэтому /robot_description публикует
сервис robot-state-publisher, а /cmd_vel → /diff_drive_controller/cmd_vel_unstamped
ведёт боевой twist_mux. Временный relay шага 1 удалён.

Камера в HIL (``hil:=true camera:=true``, шаг 2b плана HIL): сырой кадр Gazebo мост пишет в частную тему
песочницы, а наружу rob_box_sim.camera_stream отдаёт только JPEG в тему настоящей OAK-D — её ждёт консоль шлема.

HIL (``hil:=true``, docker/sim/compose.hil.yaml, эпик #4371): Gazebo кормит стек
настоящего робота. Тогда launch сам поднимает RSP с сим-URDF под именем
``/sim/robot_state_publisher`` (``/tf`` и ``/tf_static`` → ``/sim/...``), а плагин
gz_ros2_control и spawn берут URDF у него, а не у ``/robot_state_publisher`` Main Pi
(боевой URDF с VESC). Имена — rob_box_sim.hil. /clock Gazebo (1 кГц) прореживает rob_box_sim.clock_relay
до ``clock_hz`` (100 Гц sim): мост пишет в /sim/clock_raw, робот видит только /clock реле.

Потолочная камера (``ceiling_camera:=true``, #5877): мост кадра и camera_info под именами usb_cam робота
(``/ceiling_camera/image_raw``, ``/ceiling_camera/camera_info``) — метки AprilTag на потолке мира стенда.

Дальномеры у пола (``SIM_TOF=2|4|8`` в окружении, #6972): мост облаков датчиков и rob_box_sim.tof_cloud — цели и
свободные лучи для карт Nav2 и сторожа близости. В HIL их нет: там стек робота, а кадров ``tof_*`` в его URDF нет.

Человек (``SIM_PERSON=x,y`` в окружении, #6080): столб config/person.sdf перед роботом и мост его скорости и
истинного места - стенд слежения rob_box_sim.follow_bench. В HIL его нет.

Съёмка (#5773): при ``SIM_CHASE_CAMERA=true`` в окружении (оверлей docker/sim/compose.stage.yaml) в сим-URDF есть
камера за роботом, и launch держит подписчика на её тему - без него сенсор не рендерит и кадров не пишет.

Пример (внутри compose-профиля):
  ros2 launch rob_box_sim sim.launch.py
  ros2 launch rob_box_sim sim.launch.py headless_rendering:=false   # программный рендер
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rob_box_sim.clock_relay import RAW_TOPIC as CLOCK_RAW_TOPIC
from rob_box_sim.stage_camera import CHASE_CAMERA_TOPIC, chase_camera_enabled
from rob_box_sim.walking_person import spawn_point
from rob_box_sim.hil import (
    SIM_NAMESPACE,
    SIM_ROBOT_DESCRIPTION_TOPIC,
    SIM_RSP_NODE,
    SIM_TF_REMAPS,
)


#: Параметры контроллеров — те же файлы, что <parameters> плагина gz_ros2_control (умолчания аргументов
#: controllers_yaml и sim_drive_yaml в rob_box_ros2_control.xacro; сверяет tests/unit/sim/test_sim_controller_params.py).
#: controller_manager 6.x не передаёт контроллерам свои --params-file (узел контроллера создаётся без глобальных
#: аргументов): файлы называет spawner ключом --param-file, иначе diff_drive_controller остаётся без колеи и радиуса.
CONTROLLERS_YAML = "/config/controllers/controller_manager.yaml"
SIM_DRIVE_YAML_NAME = "sim_drive.yaml"


def generate_launch_description():
    description_share = get_package_share_directory("rob_box_description")
    sim_share = get_package_share_directory("rob_box_sim")
    sim_drive_yaml = os.path.join(sim_share, "config", SIM_DRIVE_YAML_NAME)

    world = LaunchConfiguration("world")
    headless_rendering = LaunchConfiguration("headless_rendering")
    hil = LaunchConfiguration("hil")

    # package://rob_box_description/meshes/... в URDF: Gazebo ищет модель
    # rob_box_description в каталогах ресурсов, поэтому кладём туда родителя share.
    resource_path = os.pathsep.join(
        p
        for p in (
            os.path.dirname(description_share),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        )
        if p
    )

    # gz_ros2_control-system лежит в /opt/ros/lyrical/lib: Gazebo ищет системные
    # плагины в GZ_SIM_SYSTEM_PLUGIN_PATH (иначе «couldn't find shared
    # library»), поэтому отдаём ему LD_LIBRARY_PATH из окружения ROS.
    plugin_path = os.pathsep.join(
        p
        for p in (
            os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
            os.environ.get("LD_LIBRARY_PATH", ""),
        )
        if p
    )

    gz_headless_rendering = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", "--headless-rendering", "-v", "3", world],
        output="screen",
        condition=IfCondition(headless_rendering),
    )
    gz_plain = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", "-v", "3", world],
        output="screen",
        condition=UnlessCondition(headless_rendering),
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            # HIL: URDF сим-RSP (/sim/robot_description), не боевой URDF Main Pi.
            "-topic", PythonExpression([
                "'", SIM_ROBOT_DESCRIPTION_TOPIC, "' if '", hil, "' == 'true' else 'robot_description'",
            ]),
            "-name", "rob_box",
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", "0.05",
            "-Y", LaunchConfiguration("yaw"),
        ],
    )

    bridge_config = os.path.join(sim_share, "config", "bridge.yaml")
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[{"config_file": bridge_config, "use_sim_time": True}],
        condition=UnlessCondition(hil),
    )

    # Камера OAK-D (#4346): мост сырой картинки и camera_info под боевыми именами — только при camera:=true
    # и не в HIL. В HIL сырой кадр под боевым именем пошёл бы на робота по сети; там камера идёт своим путём
    # (bridge_camera_hil и camera_stream ниже).
    bridge_camera = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_bridge",
        output="screen",
        parameters=[{"config_file": os.path.join(sim_share, "config", "bridge_camera.yaml"), "use_sim_time": True}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("camera"), "' == 'true' and '", hil, "' != 'true'",
        ])),
    )

    # Камера в HIL (шаг 2b плана HIL): сырой кадр — в частную тему песочницы, наружу — только JPEG в тему
    # настоящей OAK-D, не чаще camera_stream_hz кадров в секунду sim-времени и только при зрителе.
    hil_camera = IfCondition(PythonExpression([
        "'", LaunchConfiguration("camera"), "' == 'true' and '", hil, "' == 'true'",
    ]))
    bridge_camera_hil = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_bridge",
        namespace=SIM_NAMESPACE,
        output="screen",
        parameters=[{
            "config_file": os.path.join(sim_share, "config", "bridge_camera_hil.yaml"),
            "use_sim_time": False,
        }],
        condition=hil_camera,
    )
    camera_stream = ExecuteProcess(
        cmd=[
            "python3", "-m", "rob_box_sim.camera_stream",
            "--hz", LaunchConfiguration("camera_stream_hz"),
            "--quality", LaunchConfiguration("camera_stream_quality"),
        ],
        output="screen",
        condition=hil_camera,
    )

    # Потолочная камера (#5877): кадр и camera_info под именами usb_cam робота — и в HIL, и без него. В HIL кадр
    # mono8 640×480 идёт на Vision Pi как есть (0.3 МБ на кадр): там его берёт кормушка меток потолка
    # (ceiling-camera в режиме CEILING_CAMERA_SOURCE=sim, scripts/hil/hil.sh). Часы моста — не sim time: он только
    # перекладывает сообщения, штампы кадров ставит Gazebo.
    bridge_ceiling_camera = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ceiling_camera_bridge",
        output="screen",
        parameters=[{
            "config_file": os.path.join(sim_share, "config", "bridge_ceiling_camera.yaml"),
            "use_sim_time": False,
        }],
        condition=IfCondition(LaunchConfiguration("ceiling_camera")),
    )
    # Раскладка меток потолка мира темой /ceiling_tags/layout для консоли и шлема (#5888). Файла рядом с миром нет —
    # процесс пишет строку и выходит.
    ceiling_tags_layout = ExecuteProcess(
        cmd=["python3", "-m", "rob_box_sim.ceiling_tags_layout", "--world", world],
        output="screen",
        condition=IfCondition(LaunchConfiguration("ceiling_camera")),
    )

    # Дальномеры у пола (#6972): сами датчики ставит rob_box.xacro по тому же SIM_TOF. Не аргумент launch: съёмка
    # (compose.video.yaml) зовёт launch своей командой, и датчики остались бы без облаков. Наклон, предел дальности
    # и общая высота, если она задана, — из тех же переменных, что у датчиков: по ним вычитается пол, и до предела
    # чистит луч без цели. Без SIM_TOF_HEIGHT у каждого датчика своя высота, из tof_zones.PLACES.
    tof = IfCondition(PythonExpression([
        "'", os.environ.get("SIM_TOF", ""), "' in ('2', '4', '8') and '", hil, "' != 'true'",
    ]))
    bridge_tof = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="tof_bridge",
        output="screen",
        parameters=[{"config_file": os.path.join(sim_share, "config", "bridge_tof.yaml"), "use_sim_time": False}],
        condition=tof,
    )
    tof_cloud = ExecuteProcess(
        cmd=[
            "python3", "-m", "rob_box_sim.tof_cloud",
            "--range", os.environ.get("SIM_TOF_RANGE", "1.3"),
            "--pitch-deg", os.environ.get("SIM_TOF_PITCH_DEG", "8"),
            *(["--height", os.environ["SIM_TOF_HEIGHT"]] if os.environ.get("SIM_TOF_HEIGHT") else []),
        ],
        output="screen",
        condition=tof,
    )

    # HIL: сырой /clock Gazebo (1 кГц) уходит в /sim/clock_raw, а в /clock — только
    # прореженный clock_relay (по умолчанию 100 Гц sim). Мосту sim time не нужен: иначе его
    # собственные часы подписались бы на тот же сырой поток.
    bridge_hil = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[{"config_file": bridge_config, "use_sim_time": False}],
        remappings=[("/clock", CLOCK_RAW_TOPIC)],
        condition=IfCondition(hil),
    )
    # Он же - «замок HIL» для мостика: /hil/state раз в 2 с с именем мира (ADR-0178 §4, Э2).
    clock_relay = ExecuteProcess(
        cmd=["python3", "-m", "rob_box_sim.clock_relay", "--hz", LaunchConfiguration("clock_hz"), "--world", world],
        output="screen",
        condition=IfCondition(hil),
    )

    # HIL: свой RSP с сим-URDF. robot_param_node в URDF указывает плагину
    # gz_ros2_control на этот узел; TF сим-URDF уходит в /sim/tf*, у робота
    # TF публикует его собственный RSP (на sim time).
    sim_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=SIM_NAMESPACE,
        output="screen",
        parameters=[{
            "robot_description": ParameterValue(
                Command([
                    "xacro ",
                    os.path.join(description_share, "urdf", "rob_box.xacro"),
                    " sim:=true sim_robot_param_node:=", SIM_RSP_NODE,
                ]),
                value_type=str,
            ),
            "use_sim_time": True,
        }],
        remappings=list(SIM_TF_REMAPS),
        condition=IfCondition(hil),
    )

    # Съёмка (#5773): камера за роботом рендерит и пишет кадр, только пока на её тему кто-то подписан. Подписчик
    # нужен с первой секунды мира: сенсор Fortress считает кадры от нуля sim-времени, и поздняя подписка заставляет
    # его догонять счёт - sim-время стоит, пока не отрендерены все «пропущенные» кадры (замер 14.12.2026: подписка
    # на 11-й секунде, шесть камер по 2 кадра в секунду - sim-время стояло 4-5 с). Данные подписчик выбрасывает.
    # Убитый подписчик поднимается сам через секунду: на стенде его убил шаг, гасивший подписчиков старых камер, и
    # за 134 с молчания набежало 1340 кадров - sim-время стенда стояло 48 с (14.12.2026).
    chase_subscriber = ExecuteProcess(
        cmd=["bash", "-c", f"exec gz topic -e -t {CHASE_CAMERA_TOPIC} > /dev/null"],
        output="log",
        respawn=True,
        respawn_delay=1.0,
    )
    chase_actions = [chase_subscriber] if chase_camera_enabled(os.environ) else []

    # Человек стенда слежения (#6080): где он стоит на старте - SIM_PERSON, ведёт его follow_bench.
    person_at = spawn_point(os.environ)
    person_actions = [] if person_at is None else [
        Node(
            package="ros_gz_sim",
            executable="create",
            name="person_spawn",
            output="screen",
            arguments=[
                "-file", os.path.join(sim_share, "config", "person.sdf"),
                "-name", "person",
                "-x", str(person_at[0]),
                "-y", str(person_at[1]),
            ],
            condition=UnlessCondition(hil),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="person_bridge",
            output="screen",
            parameters=[{
                "config_file": os.path.join(sim_share, "config", "bridge_person.yaml"),
                "use_sim_time": False,
            }],
            condition=UnlessCondition(hil),
        ),
    ]

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[name, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "60",
                       # sim_drive.yaml вторым: его колея перекрывает боевую (#4495).
                       "--param-file", CONTROLLERS_YAML, "--param-file", sim_drive_yaml],
            # Не parameters=[…]: launch_ros отдаёт их файлом --params-file, а spawner controller_manager 6.x передаёт
            # этот файл контроллеру как params_file вместо controller_manager.yaml — diff_drive_controller остаётся
            # без своих параметров и не инициализируется («wheel_separation … doesn't comply with floating point
            # range», #6302).
            ros_arguments=["-p", "use_sim_time:=true"],
        )

    jsb = ExecuteProcess(
        cmd=[
            "python3", "-m", "rob_box_sim.controller_spawner", "joint_state_broadcaster",
            "--startup-timeout", "60",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
            "--param-file", CONTROLLERS_YAML,
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        output="screen",
    )
    ddc = spawner("diff_drive_controller")

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=PathJoinSubstitution([sim_share, "worlds", "polygon.sdf"]),
            description="SDF-мир",
        ),
        DeclareLaunchArgument(
            "headless_rendering",
            default_value="true",
            description="--headless-rendering (EGL, нужен /dev/dri); false — без него",
        ),
        DeclareLaunchArgument(
            "hil",
            default_value="false",
            description="true — HIL: свой RSP /sim/robot_state_publisher для gz_ros2_control",
        ),
        DeclareLaunchArgument(
            "clock_hz",
            default_value="100",
            description="HIL: частота /clock для робота по sim-времени, Гц (Gazebo даёт 1 кГц)",
        ),
        DeclareLaunchArgument(
            "camera",
            default_value="false",
            description="true — мост камеры OAK-D (сенсор в URDF включает SIM_CAMERA=true у RSP)",
        ),
        DeclareLaunchArgument(
            "camera_stream_hz",
            default_value="5",
            description="HIL: наибольшая частота JPEG-кадров камеры наружу по sim-времени, Гц",
        ),
        DeclareLaunchArgument(
            "camera_stream_quality",
            default_value="70",
            description="HIL: качество JPEG кадров камеры, 1–100",
        ),
        DeclareLaunchArgument(
            "ceiling_camera",
            default_value="false",
            description="true — мост потолочной камеры (сенсор в URDF включает SIM_CEILING_CAMERA=true у RSP), #5877",
        ),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path),
        gz_headless_rendering,
        gz_plain,
        bridge,
        bridge_camera,
        bridge_camera_hil,
        camera_stream,
        bridge_ceiling_camera,
        ceiling_tags_layout,
        bridge_tof,
        tof_cloud,
        bridge_hil,
        clock_relay,
        sim_rsp,
        *chase_actions,
        *person_actions,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
    ])
