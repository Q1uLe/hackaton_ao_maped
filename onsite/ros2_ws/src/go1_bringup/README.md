# go1_bringup

Пакет только с launch-файлами и конфигурацией (кода нет). Общие точки входа очного этапа: датчики
головного Jetson, драйвер движения выбранного режима, обёртки для картирования, навигации и заданий,
запись rosbag.

## Что внутри

| Файл | Назначение |
| --- | --- |
| `launch/sensors.launch.py` | лидар LDROBOT (`/scan_raw`, frame `laser`), RealSense D435 (`/camera/color/image_raw[/compressed]`), статические TF из `config/extrinsics.yaml` |
| `launch/robot.launch.py` | датчики + драйвер движения: `mode:=stock` (`go1_highlevel`) или `mode:=rl` (`go1_gait_bridge`) |
| `launch/mapping.launch.py` | robot + `go1_nav/mapping.launch.py` (slam_toolbox), ручное управление по `/cmd_vel` |
| `launch/navigation.launch.py` | robot + `go1_nav/navigation.launch.py` + `go1_aruco` + `go1_mission` + bag (зачётный прогон Задания №2) |
| `launch/task2.launch.py` | то же, что `navigation.launch.py` (синоним) |
| `launch/task1.launch.py` | Задание №1 (походка): `mode:=rl`, без датчиков и без bag по умолчанию |
| `launch/bag.launch.py` | `ros2 bag record` по списку из `config/bag_topics.yaml` |

Каждая часть отключается своим аргументом `enable_*`. Если часть включена, а пакета нет в образе,
launch падает с понятной ошибкой (робот не должен молча стартовать без драйвера).
`enable_motion` по умолчанию `false`: драйвер ничего не отправляет на робота, пока его явно не включили.

## Аргументы

Полный список: `ros2 launch go1_bringup <файл> --show-args`. Главные:

| Аргумент | По умолчанию | Смысл |
| --- | --- | --- |
| `use_sim_time` | `false` | только для локальных тестов |
| `mode` | `stock` | `stock` или `rl` (в `task1` всегда `rl`) |
| `enable_motion` | `false` | разрешение движения для драйвера (передаётся в `go1_highlevel` / `go1_gait_bridge`) |
| `enable_sensors`, `enable_driver`, `enable_robot`, `enable_nav`, `enable_aruco`, `enable_mission`, `enable_bag` | см. файлы | включение частей |
| `lidar_model` | `LD19` | `LD06`, `LD19` или `STL27L`; меняется только `product_name` и скорость порта |
| `lidar_port`, `lidar_baud` | `/dev/ttyUSB0`, по модели (230400) | порт и скорость |
| `lidar_frame`, `lidar_topic` | `laser`, `scan_raw` | по контракту |
| `lidar_scan_dir` | `true` | `true` против часовой (ROS); если карта зеркальная, поменять |
| `rs_color_profile` | `640x480x15` | `ШxВxFPS` цветного потока |
| `rs_enable_depth`, `rs_depth_profile` | `false`, `640x480x15` | глубина выключена по умолчанию |
| `depth_obstacles`, `rs_depth_small_profile` | `false`, `424x240x6` | препятствия ниже лидара из глубины RealSense: включает узел `go1_nav depth_obstacles` и малый поток глубины (если `rs_enable_depth` не включён полностью) |
| `odometry` | `driver` | `lidar`: `/odom` и TF `odom → base_link` даёт `go1_nav lidar_odom`; штатному драйверу передаются `publish_tf: false` и `odom_topic: /odom_driver` (временная копия параметров); в `mode:=rl` одометрия драйвера отсутствует |
| `controller` | `dwb` | контроллер Nav2: `dwb` (`nav2_dwb.yaml`) или `rpp` (`nav2.yaml`) |
| `nav_params` | пусто | полный путь к своему файлу параметров Nav2 (перекрывает `controller`) |
| `rs_republish` | `false` | запасной вариант: `image_transport republish`, если драйвер сам не публикует `/compressed` |
| `extrinsics_file` | пусто | пусто = `config/extrinsics.yaml` пакета |
| `initial_x`, `initial_y`, `initial_yaw` | `0.0` | начальная поза AMCL (передаётся в `go1_nav`) |
| `map`, `route`, `results_dir` | `/data/maps/latest.yaml`, `/data/routes/route.yaml`, `/data/results` | пути (каталог данных `GO1_DATA_DIR`, по умолчанию `/data`) |
| `bag_dir`, `bag_name`, `bag_storage`, `bag_extra_topics` | `/data/bags`, `run_<время>`, `sqlite3`, пусто | запись bag |

## Что проверить на роботе

1. `config/extrinsics.yaml`: ВСЕ значения - заглушки, их нужно измерить (лидар, `camera_link`, боковые камеры).
2. Лидар: `/dev/ttyUSB*`, модель (LD06 или LD19), направление сканирования (стена перед роботом должна быть прямой линией перед ним).
3. RealSense: `ros2 topic hz /camera/color/image_raw/compressed`; если топика нет, попробовать `rs_republish:=true`.
4. Имена аргументов, которые передаются в `go1_highlevel`, `go1_gait_bridge`, `go1_nav`, `go1_aruco`, `go1_mission` (`enable_motion`, `map`, `route`, `results_dir`, `use_sim_time`): они должны совпадать с объявленными в этих launch-файлах. Лишние аргументы launch молча игнорирует, поэтому сверьте `--show-args` каждого.
5. Если `go1_nav` сам пишет bag, выключить один из двух (`enable_bag:=false`), иначе запись будет дублироваться.

## Проверка без робота

`onsite/scripts/dev/test_bringup_stubs.sh` собирает пакет и запускает все launch-файлы с заглушками соседних
пакетов и драйверов (в контейнере ROS 2 Humble).
