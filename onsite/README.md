# Очный этап Hackathon Go1: решение команды «АО МАПЕД»

Решение для настоящего Unitree Go1 (головной Jetson Nano + два штатных Jetson Nano в корпусе). Документ нужен по п. 6 ТЗ:
образы, их назначение, параметры запуска каждого модуля, имена топиков, порядок запуска Заданий №1 и №2, загрузка bag.

Контракт интерфейсов (пакеты, топики, TF): [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). Спецификация: [docs/TZ_onsite.txt](docs/TZ_onsite.txt).

> Статус проверки: образы под arm64 до дедлайна не собирались (нет эмуляции arm64 и места на диске), робот был недоступен.
> Всё, что не проверено, перечислено в разделе «Что проверить на роботе, по порядку». Места, где сведения ещё не получены, помечены `TODO(...)`.

## 1. Из чего состоит решение

```
Ноутбук оператора (VLAN команды 10.10.N.x)         Робот Unitree Go1 (сеть робота 192.168.123.0/24)
  RViz2, /goal_pose, телеуправление                  ┌─ головной Jetson Nano (dog_hat): VLAN 10.10.N.200 + сеть робота
  rosbag play, загрузка в Nextcloud    ── DDS ──▶    │    образ go1-head: драйвер движения (stock | rl), лидар, RealSense,
                                                     │    slam_toolbox, Nav2, ArUco, миссия, запись bag
                                                     ├─ штатный Nano №1 192.168.123.14: образ go1-side-camera (одна боковая камера)
                                                     ├─ штатный Nano №2 192.168.123.15: образ go1-side-camera (другая боковая камера)
                                                     ├─ MCU 192.168.123.10:8007 UDP  ← RL-походка, только Go1Client.send_safe()
                                                     └─ RasPi 192.168.123.161:8082 UDP ← штатная походка (HighCmd)
```

Режимы управления взаимоисключающие: `stock` (`go1_highlevel`, штатная походка, только Задание №2) и `rl` (`go1_gait_bridge`,
своя RL-походка, Задание №1 и по желанию Задание №2). Любой драйвер не двигает робота, пока не передано `enable_motion:=true`.

Структура репозитория (`onsite/`):

| Путь | Что там |
| --- | --- |
| `ros2_ws/src/go1_bringup/` | общие launch-файлы: датчики, `robot`, `mapping`, `navigation`, `task1`, `task2`, `bag`; статические TF |
| `ros2_ws/src/go1_highlevel/`, `go1_gait_bridge/` | драйверы движения (штатная и RL-походка) |
| `ros2_ws/src/go1_nav/`, `go1_aruco/`, `go1_mission/` | SLAM и Nav2, распознавание ArUco, логика прохода |
| `ros2_ws/src/go1_side_camera/` | драйвер боковых камер (C++, только в образе камер) |
| `ros2_ws/src/go1_fake_sim/` | 2D-симулятор для локальных тестов (на робот не ставится) |
| `gait/` | RL-походка без ROS (пакет `go1_gait`), `gait_training/` материалы обучения |
| `docker/head/` | Dockerfile головного Jetson, entrypoint, самопроверка, `build.sh` |
| `docker/camera/` | Dockerfile образа боковых камер |
| `config/` | `cyclonedds.xml` (робот), `cyclonedds_laptop.xml` (оператор), `robot.env` (адреса, имена образов) |
| `scripts/` | `run_head.sh`, `run_camera.sh`, `deploy.sh`, `time_sync.sh`, `upload_bag.sh`, `preflight.sh`; `scripts/dev/` тесты без робота |

## 2. Образы

Базовые образы организаторов (реестр `registry.cookcloud.ru`, локальное зеркало `registry.lab.home.arpa`):

| Образ | Что внутри | Используем |
| --- | --- | --- |
| `base_images/ros2-base-humble-arm64:v1.0.1` | Ubuntu 22.04, ROS 2 Humble из apt, Python 3.10, CycloneDDS 0.10, пользователь `ros`, entrypoint с подгонкой UID/GID | да: база головного образа |
| `base_images/ros2-base-humble-jetson:v1.0.1` | Ubuntu 18.04 (L4T 32.7.1), ROS 2 Humble собран из исходников, Python 3.6 | нет для головного (нет Python 3.10 и apt-пакетов Nav2) |
| `unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0` | jetson-база + OpenCV 4.1.1 + UnitreeCameraSDK | да: база образа боковых камер |

Образы команды (имена и тег задаются в `config/robot.env`: `REGISTRY`, `REGISTRY_PROJECT`, `IMAGE_TAG`;
TODO(registry): уточнить у организаторов проект команды в Harbor, пока `go1-maped`):

| Образ | Компьютер | Назначение | Dockerfile |
| --- | --- | --- | --- |
| `registry.lab.home.arpa/go1-maped/go1-head:v0.1.0` | головной Jetson Nano | драйвер движения (`go1_highlevel`, `go1_gait_bridge` + `go1_gait`), лидар, RealSense, SLAM, Nav2, ArUco, миссия, bag | `docker/head/Dockerfile` |
| `registry.lab.home.arpa/go1-maped/go1-side-camera:v0.1.0` | штатные Nano №1 и №2 (один образ, разные параметры) | драйвер боковой камеры, сжатый поток в сеть робота | `docker/camera/Dockerfile` |

Содержимое головного образа: ROS 2 Humble (`navigation2`, `nav2_bringup`, `slam_toolbox`, `robot_localization`,
`image_transport_plugins`, `rosbag2` + sqlite3 и mcap, `realsense2_camera`), `python3-opencv` 4.5.4 с `cv2.aruco`, колесо FreeDog SDK
`free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_aarch64.whl` (хеш зафиксирован), librealsense с бэкендом RSUSB, драйвер лидара
`ldlidar_stl_ros2` (коммит `bf668a8`), `chrony`, наш рабочий каталог ROS и `go1_gait`. Версии: Python 3.10, ROS 2 Humble, CycloneDDS 0.10.

Порядок слоёв (редкие изменения первыми): apt → колесо SDK → librealsense → лидар → entrypoint и конфиги → `gait` → `ros2_ws`.
После правки кода пересобираются только два последних слоя.

### Почему librealsense собирается из исходников (RSUSB)

`ros-humble-librealsense2` из apt собран с бэкендом V4L2 (в библиотеке есть символ `v4l2_video_md_syncer`). Ему нужны
пропатченные модули ядра `uvcvideo`/`hid` от Intel; на штатном ядре L4T 4.9 Jetson Nano их нет (нет метаданных кадров,
потери кадров). Бэкенд RSUSB работает через libusb из пользовательского пространства на любом ядре. Dockerfile собирает ту же версию
librealsense, что и apt-пакет (версия читается из dpkg, сейчас 2.59.2), и подменяет `.so` на месте, так что `realsense2_camera`
из apt остаётся рабочим. Требования: контейнер `--privileged` с `-v /dev:/dev`, запуск от root (`RUN_AS=root`, по умолчанию),
USB 3.0. Узел RealSense запускается напрямую (`sensors.launch.py`), а не через `rs_launch.py`, чтобы получить топик
`/camera/color/image_raw/compressed` по контракту: стандартный launch кладёт камеру в `/camera/camera/...`.

## 3. Подготовка (один раз)

1. Узнать у организаторов `ROS_DOMAIN_ID`, номер сети `N` (адрес головного `10.10.N.200`), логин на головном Jetson.
   Заполнить `config/robot.env` (или переменные окружения): `HEAD_SSH`, `REGISTRY_PROJECT`, `HEAD_ROBOT_IP`.
2. На головном Jetson проверить хост: `scripts/preflight.sh` (Docker, swap, сеть, адреса, DNS, буферы ядра, USB, время).
3. Swap для сборки образа на Nano: `sudo fallocate -l 4G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile`
   (если sudo нет, собирать образ на другой arm64-машине и доставить `deploy.sh ship`).
4. Буферы сокетов для видео по DDS (нужен sudo, иначе пропустить и не включать `SocketReceiveBufferSize`):
   `sudo sysctl -w net.core.rmem_max=2147483647 net.ipv4.ipfrag_time=3 net.ipv4.ipfrag_high_thresh=134217728`.
5. Время (раздел 9).
6. Каталог данных на хосте (`GO1_HOST_DATA_DIR`, по умолчанию `~/go1_data`), он монтируется в контейнер как `/data`:
   `maps/` карты, `routes/` маршруты, `bags/` bag, `results/` итоговые списки ArUco. `run_head.sh` создаёт его сам.

## 4. Сборка и доставка образов

Собирать нужно на arm64 (на Mac и на удалённом x86-ноутбуке нельзя). Три способа доставки, по убыванию предпочтения:

```bash
# А. Сборка прямо на головном Jetson (долго: librealsense 30-60 минут, остальное быстрее; нужен swap)
docker/head/build.sh                                  # из каталога onsite/; теги go1-head:<тег> и <реестр>/<проект>/go1-head:<тег>
BASE_IMAGE=registry.lab.home.arpa/base_images/ros2-base-humble-arm64:v1.0.1 docker/head/build.sh   # база из локального зеркала
LRS_JOBS=1 EXTRA="--build-arg LRS_JOBS=1" docker/head/build.sh                                      # если не хватает памяти
SECCOMP_UNCONFINED=1 docker/head/build.sh             # если RUN-шаги падают с "Operation not permitted" (старый Docker)

# Б. Через реестр
scripts/deploy.sh login
PUSH=1 docker/head/build.sh                           # или: scripts/deploy.sh push <образ>
scripts/deploy.sh pull <образ> student@10.10.N.200    # на целевой машине

# В. Без реестра: docker save | ssh | docker load
scripts/deploy.sh ship-head                           # $HEAD_IMAGE → $HEAD_SSH
scripts/deploy.sh ship-camera both                    # $CAMERA_IMAGE → оба штатных Nano через головной Jetson (ssh -J)
```

Образ камер собирается по `docker/camera/README.md` (на штатном Nano или на arm64-машине), затем тот же `deploy.sh`.
Если реестр работает без TLS, нужна запись `insecure-registries` в `/etc/docker/daemon.json` (требует sudo): иначе способ В.

Перед зачётом версия кода и образов фиксируется: тег `IMAGE_TAG`, git-коммит записан в метке образа
(`docker inspect <образ> --format '{{ index .Config.Labels "org.opencontainers.image.revision" }}'`).

## 5. Запуск компонентов

Все команды выполняются на головном Jetson, из каталога `onsite/`. `ROS_DOMAIN_ID` обязателен (без него запуск отказывается стартовать).

```bash
export ROS_DOMAIN_ID=<выдали организаторы>
scripts/run_head.sh check                  # самопроверка образа и окружения, робот не двигается
scripts/run_head.sh shell                  # оболочка (если контейнер go1-head запущен, входит в него)
scripts/run_head.sh sensors                # только лидар + RealSense + статические TF
scripts/run_head.sh robot mode:=stock enable_motion:=true
scripts/run_head.sh mapping enable_motion:=true
scripts/run_head.sh navigation map:=/data/maps/poligon.yaml route:=/data/routes/route.yaml bag_name:=scored_1 enable_motion:=true
scripts/run_head.sh task1 enable_motion:=true
scripts/run_head.sh down                   # остановить контейнер go1-head
```

Эквивалент без скрипта (то, что делает `run_head.sh`):

```bash
docker run --rm -it --init --name go1-head --network host --ipc host --privileged -v /dev:/dev -v ~/go1_data:/data \
  -e HOST_UID=0 -e HOST_GID=0 -e ROS_DOMAIN_ID=$ROS_DOMAIN_ID <образ go1-head> robot mode:=stock enable_motion:=true
```

Режимы entrypoint: `shell`, `sensors|robot|mapping|navigation|task1|task2|bag` (= `ros2 launch go1_bringup <режим>.launch.py ...`),
`launch <пакет> <файл> ...`, `check`, любая другая команда выполняется как есть (например `ros2 topic list`). Интерфейсы DDS (сеть
робота 192.168.123.x и VLAN 10.10.x.x) entrypoint определяет сам, их можно задать `GO1_ROBOT_IFACE` / `GO1_TEAM_IFACE`.
Внутри контейнера уже настроены ROS, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` и `CYCLONEDDS_URI=/opt/go1/config/cyclonedds.xml`.

Другие переменные `run_head.sh`: `RUN_AS=host` (файлы в каталоге данных ваши, но RealSense через libusb может не открыться без прав
на `/dev/bus/usb`), `DETACH=1` (в фоне, `scripts/run_head.sh logs`), `GO1_OPERATOR_IP` (адрес ноутбука для unicast-обнаружения DDS),
`EXTRA_DOCKER_ARGS` (например `-v $PWD/gait:/opt/go1/gait` для правок походки без пересборки).

### Боковые камеры (штатные Nano)

Образ и параметры камер описаны в `docker/camera/README.md`. Штатные Nano видны только из сети робота, поэтому доступ идёт через
головной Jetson как через SSH-прыжок (`ssh -J student@10.10.N.200 unitree@192.168.123.14`; пароль штатных Nano в заметке организаторов).

```bash
scripts/run_camera.sh up left 0            # камера camera_left на Nano $CAMERA_LEFT_NANO, /dev/video0
scripts/run_camera.sh up right 0
scripts/run_camera.sh status               # состояние контейнеров на обоих Nano
scripts/run_camera.sh logs left
scripts/run_camera.sh down both
```

Скрипт запускает на Nano `docker run -d --restart unless-stopped --network host --ipc host --privileged -v /dev:/dev` с переменными
`CAMERA_NAME`, `DEVICE_NODE`, `ROS_DOMAIN_ID`, `DDS_PEERS=<адрес головного в сети робота>` (`HEAD_ROBOT_IP`). С самого головного Jetson
запускать с `NO_JUMP=1`. Перед первым запуском освободить камеры от штатных процессов (`go1_side_camera/tools/free_camera.sh --kill`).

Соответствие «какой Nano какая камера и какой `/dev/video<N>`» (заполнить после пробы, см. раздел 11):

| Nano | Камера | `DEVICE_NODE` | Проверено |
| --- | --- | --- | --- |
| `192.168.123.14` | TODO: `camera_left` или `camera_right` | TODO | нет |
| `192.168.123.15` | TODO | TODO | нет |

### Параметры модулей

Полный список любого launch-файла: `ros2 launch <пакет> <файл> --show-args`. Каждая часть `go1_bringup` отключается своим `enable_*`.

**go1_bringup** (подробно: `ros2_ws/src/go1_bringup/README.md`)

| Аргумент | По умолчанию | Смысл |
| --- | --- | --- |
| `mode` | `stock` | `stock` или `rl` (в `task1` всегда `rl`) |
| `enable_motion` | `false` | разрешение движения драйверу |
| `enable_sensors`, `enable_driver`, `enable_robot`, `enable_nav`, `enable_aruco`, `enable_mission`, `enable_bag` | true (в `mapping` aruco, mission, bag выключены; в `task1` sensors и bag выключены) | включение частей |
| `lidar_model` | `LD19` | `LD06`, `LD19`, `STL27L`: отличается только `product_name` (и скорость порта 921600 у STL27L) |
| `lidar_port`, `lidar_baud` | `/dev/ttyUSB0`, 230400 | порт и скорость |
| `lidar_frame`, `lidar_topic` | `laser`, `scan_raw` | кадр и топик |
| `lidar_scan_dir` | `true` | `true` против часовой стрелки (ROS), при зеркальной карте поменять |
| `rs_color_profile` | `640x480x15` | цвет, ШxВxFPS (допустимо `1280x720x15`) |
| `rs_enable_depth`, `rs_depth_profile` | `false`, `640x480x15` | глубина выключена |
| `rs_republish` | `false` | запасной `image_transport republish`, если драйвер не публикует `/compressed` |
| `extrinsics_file` | пусто | пусто = `config/extrinsics.yaml` пакета (ЗАГЛУШКИ, измерить на роботе) |
| `map`, `route`, `results_dir` | `/data/maps/latest.yaml`, `/data/routes/route.yaml`, `/data/results` | пути |
| `initial_x`, `initial_y`, `initial_yaw` | `0.0` | начальная поза AMCL |
| `bag_dir`, `bag_name`, `bag_storage`, `bag_extra_topics` | `/data/bags`, `run_<время>`, `sqlite3`, пусто | запись bag |
| `use_sim_time` | `false` | только для локальных тестов |

**Драйвер лидара** `ldlidar_stl_ros2_node` (параметры узла): `product_name`, `topic_name`, `frame_id`, `port_name`, `port_baudrate`,
`laser_scan_dir`, `enable_angle_crop_func`, `angle_crop_min/max`. Публикует `LaserScan` 0..2π на 10 Гц (`range_max` в сообщении 25 м,
реальная дальность LD06/LD19 до 12 м). Если порт недоступен, узел завершается; `sensors.launch.py` перезапускает его (`respawn`).

**Драйвер RealSense**: `realsense2_camera_node`, имя `camera`, пространство имён пусто. Публикует `/camera/color/image_raw` и, через
плагин `compressed_image_transport`, `/camera/color/image_raw/compressed`; кадры `camera_link`, `camera_color_optical_frame`.

**Остальные модули** (параметры и запуск в README пакетов):

| Модуль | Запуск | Описание |
| --- | --- | --- |
| `go1_highlevel` | `ros2 launch go1_highlevel highlevel.launch.py enable_motion:=true` | `ros2_ws/src/go1_highlevel/README.md` |
| `go1_gait_bridge` + `go1_gait` | `ros2 launch go1_gait_bridge gait.launch.py enable_motion:=true` | TODO(go1_gait_bridge): параметры и README пока не готовы; сеть: UDP `192.168.123.10:8007`, локальный порт 8090 по `gait/config/robot.json` |
| `go1_nav` | `ros2 launch go1_nav mapping.launch.py` / `navigation.launch.py map:=<yaml>` | `ros2_ws/src/go1_nav/README.md` |
| `go1_aruco` | `ros2 launch go1_aruco aruco.launch.py results_dir:=/data/results` | `ros2_ws/src/go1_aruco/README.md`, словарь `DICT_4X4_50` проверить `dict_probe` |
| `go1_mission` | `ros2 launch go1_mission mission.launch.py route:=<yaml> results_dir:=/data/results` | `ros2_ws/src/go1_mission/README.md` |
| `go1_side_camera` | `ros2 launch go1_side_camera side_camera.launch.py camera_name:=camera_left device_node:=0` | `ros2_ws/src/go1_side_camera/README.md` |

## 6. Топики

Топики, имена которых ТЗ задаёт явно (`/cmd_vel`, `/tf`, `/tf_static`), и выбранные командой:

| Топик | Тип | Источник |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2, телеуправление, миссия |
| `/odom`, `/imu/data` | `nav_msgs/Odometry`, `sensor_msgs/Imu` | драйвер движения (+ TF `odom → base_link`) |
| `/scan_raw` | `sensor_msgs/LaserScan`, кадр `laser` | драйвер лидара |
| `/scan` | `sensor_msgs/LaserScan` | `go1_nav/scan_filter` (без лучей по корпусу) |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox или map_server |
| `/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | RealSense |
| `/camera_left/image_raw/compressed`, `/camera_right/image_raw/compressed` | `sensor_msgs/CompressedImage` (jpeg) | боковые камеры |
| `/aruco/detections`, `/aruco/unique_ids` | `std_msgs/String` (JSON) | `go1_aruco` |
| `/aruco/debug/<камера>/compressed` | `sensor_msgs/CompressedImage` | `go1_aruco` (для RViz2: боковые камеры в VLAN не видны) |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz2, слушает только `go1_mission` (Nav2 слушает `/goal_pose_nav2`) |
| `/mission/state` | `std_msgs/String` (JSON) | `go1_mission` |
| `/global_costmap/costmap`, `/local_costmap/costmap`, `/plan`, `/amcl_pose` | стандартные Nav2 | Nav2, AMCL |

Состав bag (ТЗ п. 6): `/cmd_vel`, `/tf`, `/tf_static`, `/odom`, `/map`, `/scan`, `/scan_raw`, две карты стоимости, `/plan`, три сжатых
видеопотока, `/aruco/detections`, `/aruco/unique_ids`, `/mission/state`, `/amcl_pose`, `/goal_pose`, дополнительно `/imu/data`, `/initialpose`,
`/cmd_vel_nav`. Список: `ros2_ws/src/go1_bringup/config/bag_topics.yaml`.

TF: `map → odom → base_link`; статические `base_link → laser`, `camera_link`, `camera_left`, `camera_right` из `config/extrinsics.yaml`.

## 7. Задание №1 (походка, 40 баллов)

Своя RL-походка, штатная запрещена. Команды скорости вручную. Лидар и камеры не нужны.

1. Робот на ровном полу в начале коридора шириной 0,8 м, рядом оператор с готовой аварийной остановкой. Перед `rl` штатный
   режим походки на Go1 должен быть остановлен (TODO(go1_gait_bridge): точная процедура переключения штатной походки и низкого
   уровня, см. `docs/` форка SDK; не проверено на роботе).
2. Время: `scripts/time_sync.sh check` (раздел 9). Самопроверка: `scripts/run_head.sh check`.
3. Запуск: `scripts/run_head.sh task1 enable_motion:=true` (в первом терминале; контейнер `go1-head`).
4. Второй терминал: `scripts/run_head.sh shell` и команды ниже. Нулевая команда или остановка публикации останавливает робота по таймауту драйвера.

```bash
# Этап 1: прямая 3 м, v = 0,3 м/с (около 10 с), остановить Ctrl+C у отметки
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"                       # явный стоп
# Этап 2: поворот на месте на 180°, ω = 0,5 рад/с (π / 0,5 ≈ 6,3 с)
timeout 6.3 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
# Этап 3: дуга, R = v/ω = 0,4 / 0,12 ≈ 3,3 м (нужно 3...4 м); Ctrl+C на уровне стартовой линии
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}, angular: {z: 0.12}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Пределы ТЗ: линейная скорость 0,1...0,6 м/с, модуль угловой 0,1...0,6 рад/с. Ручной поворот курса запрещён, стабилизацию курса делает походка.
Материалы для баллов за самостоятельность (конфигурации, журналы обучения, сравнение политик): `gait_training/`, `gait/`.

## 8. Задание №2 (навигация, 60 баллов)

### 8.1 Картирование (тренировка)

```bash
scripts/run_head.sh mapping enable_motion:=true               # терминал 1: драйвер stock, лидар, slam_toolbox
scripts/run_head.sh shell                                     # терминал 2
  ros2 run teleop_twist_keyboard teleop_twist_keyboard        # или ros2 run go1_highlevel teleop_keyboard
  ros2 run nav2_map_server map_saver_cli -f /data/maps/poligon   # сохранить карту (yaml + pgm)
```

На ноутбуке оператора RViz2 (раздел 10): карта `/map`, скан `/scan`, TF. Проехать весь полигон, убедиться, что нет пропусков.
Переносные препятствия центральной части из карты убрать (отредактировать `poligon.pgm`, свободное пространство 254, стены 0).

### 8.2 Маршрут осмотра

```bash
scripts/run_head.sh navigation map:=/data/maps/poligon.yaml enable_mission:=false enable_bag:=false enable_motion:=true   # терминал 1
scripts/run_head.sh shell                                                                                 # терминал 2
  ros2 run go1_mission route_recorder --ros-args -p output:=/data/routes/route.yaml
```

Точки осмотра задаются в RViz2 («Publish Point»); формат маршрута и стратегия: `ros2_ws/src/go1_mission/README.md`. Пробные проходы
делать в режиме 8.3 без записи в зачёт.

### 8.3 Зачётный прогон

1. Перед попыткой: `scripts/time_sync.sh check`; камеры запущены (`scripts/run_camera.sh up both`, статус `status`); `scripts/run_head.sh check` без FAIL.
2. На головном Jetson из каталога `onsite/` запустите стек. Карта, её изображение и файл маршрута должны лежать в каталогах `maps/` и `routes/` внутри `GO1_HOST_DATA_DIR` (по умолчанию `~/go1_data`). Имя bag выбирайте новое для каждой попытки.

```bash
export ROS_DOMAIN_ID=90
bash scripts/t2.sh scored poligon.yaml route.yaml scored_1
```

   Это проверочный запуск без разрешения движения. Для зачёта оператор на площадке добавляет `--enable-motion` и использует новое имя bag после остановки проверочного запуска.

   `navigation.launch.py` поднимает датчики, драйвер (`mode:=stock`; для своей походки `mode:=rl`), `go1_nav` (AMCL, Nav2),
   `go1_aruco`, `go1_mission` и запись bag. Начальная поза: параметрами `initial_*` или «2D Pose Estimate» в RViz2.
   По умолчанию используется `controller:=dwb`. Для сравнения в симуляции доступны `controller:=rpp` и `nav_params:=<путь>`.
   Запасная одометрия по лидару включается через `odometry:=lidar`, слой препятствий по глубине RealSense — через
   `depth_obstacles:=true`. Оба варианта требуют отдельной проверки на оборудовании.
3. В RViz2: карта, локализация, costmap, маршрут `/plan`, видеопотоки `/aruco/debug/<камера>/compressed`. Одна цель «2D Goal Pose»
   (`/goal_pose`). С этого момента вмешательство запрещено, разрешена только аварийная остановка. Аварийная остановка программно:
   `ros2 service call /mission_manager/abort std_srvs/srv/Trigger`; для драйвера `go1_highlevel`:
   `ros2 service call /go1_highlevel_driver/disable std_srvs/srv/Trigger`.
3a. Не запускайте второй `ros2 bag record` (в том числе `go1_nav record.launch.py`): запись уже идёт из `go1_bringup/bag.launch.py`.
4. По завершении миссия печатает `FINAL ARUCO IDS` и пишет `/data/results/<время>/aruco_ids.json`; список ID показать судье.
5. Остановить запись ОДНИМ Ctrl+C в терминале запуска и дождаться «Recording stopped» (иначе у bag не будет `metadata.yaml`).
   Если контейнер убит жёстко: `ros2 bag reindex /data/bags/scored_1`.

### 8.4 Диагностическая запись при ручном управлении

Для записи проезда со штатного пульта запустите датчики и камеры отдельно. Затем на головном Jetson из `onsite/`:

```bash
export ROS_DOMAIN_ID=90
bash scripts/t2.sh record manual_01
```

Скрипт запускает только подписку и запись в `~/go1_data/bags/manual_01` (каталог меняется через `GO1_HOST_DATA_DIR`). Он не запускает драйвер походки, Nav2 или миссию. Если при управлении пультом ROS-узлы не публикуют `/cmd_vel`, одометрию, TF или карту, этих данных в записи не будет. Такой bag нужен для отладки. На зачёте пишется bag из режима `scored`.

По окончании нажмите Ctrl+C и дождитесь завершения записи. Проверьте содержимое:

```bash
bash scripts/run_head.sh ros2 bag info /data/bags/manual_01
```

### 8.5 Результаты и загрузка bag

Проверка: `scripts/run_head.sh ros2 bag info /data/bags/scored_1` (длительность от цели до остановки, 20+ топиков, видеопотоки не пустые).
Загрузка в локальный Nextcloud (`https://cloud.lab.home.arpa`) по WebDAV, логин и пароль или токен публичной папки спрашиваются/берутся из окружения:

```bash
export NEXTCLOUD_USER=<логин> NEXTCLOUD_PASS=<пароль приложения>
scripts/upload_bag.sh ~/go1_data/bags/scored_1 ~/go1_data/results/<время>/aruco_ids.json   # скрипт работает на хосте (каталог $GO1_HOST_DATA_DIR)
# публичная папка: NEXTCLOUD_SHARE_TOKEN=<токен> scripts/upload_bag.sh ...;  самоподписанный сертификат: NEXTCLOUD_INSECURE=1
```

Скрипт пакует каталог bag в `.tar`, пишет `.sha256` и загружает оба файла. Каталог на хосте: `~/go1_data/bags/scored_1`.
Если WebDAV недоступен, загрузить `.tar` через веб-интерфейс Nextcloud с ноутбука (`scp` с головного Jetson).

## 9. Время

Часы Go1 уходят и прыгают. Источник: `ntp.lab.home.arpa` = `192.168.88.50` (chrony, без авторизации). Порядок: сначала время, потом ROS 2 и bag.

```bash
scripts/time_sync.sh check     # смещение относительно сервера, часы не меняются
scripts/time_sync.sh head      # однократная установка часов головного Jetson (привилегированный контейнер go1-head образа, chronyd -q)
scripts/time_sync.sh body      # часы обоих штатных Nano выставляются по часам головного (ssh, sudo date -u -s)
```

Если sudo на хосте есть, лучше способ организаторов: `apt install chrony`, закомментировать `pool`/`server` в `/etc/chrony/chrony.conf`,
добавить `server 192.168.88.50 iburst`, `systemctl restart chrony`, проверить `chronyc sources -n -v` (нужна строка `^* 192.168.88.50`)
и `chronyc waitsync 60 0.01`. На ноутбуке оператора то же самое (иначе сообщения с метками времени в RViz2 и `use_sim_time=false` дают расхождения).

## 10. Ноутбук оператора (RViz2, цель, телеуправление)

На ноутбуке Рената можно запустить RViz2 из существующего контейнерного образа в режиме `lite`.
Порядок запуска и изолированной репетиции описан в [инструкции оператора](docker/operator/README.md).

Ноутбук в VLAN команды видит только то, что публикует головной Jetson. Головной Jetson имеет два интерфейса: сеть робота
(192.168.123.x: MCU, RasPi, штатные Nano с боковыми камерами) и VLAN (10.10.N.x: ноутбук, реестр, NTP, Nextcloud). CycloneDDS по умолчанию
привязывается к одному интерфейсу, поэтому либо камеры, либо ноутбук остались бы невидимыми. `config/cyclonedds.xml` включает оба
интерфейса (имена из `GO1_ROBOT_IFACE`, `GO1_TEAM_IFACE`; несуществующий интерфейс пропускается), `Peers` содержит штатные Nano и
`GO1_OPERATOR_IP` на случай, если VLAN режет multicast.

На ноутбуке (ROS 2 Humble или Jazzy; конфиг организаторов для `l4tbr0` не подходит, он для USB-подключения к Jetson):

```bash
export ROS_DOMAIN_ID=<тот же, что на роботе>
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GO1_LAPTOP_IFACE=<интерфейс с адресом VLAN>     # ip -br -4 addr
export GO1_HEAD_IP=10.10.N.200
export CYCLONEDDS_URI=file://$PWD/onsite/config/cyclonedds_laptop.xml
ros2 daemon stop; ros2 topic list
rviz2     # Fixed Frame: map; добавить Map (/map), LaserScan (/scan), TF, Path (/plan), Map (/global_costmap/costmap, /local_costmap/costmap),
          # Image/Compressed: /aruco/debug/camera_left/compressed, /aruco/debug/camera_right/compressed, /camera/color/image_raw/compressed
```

Лёгкая нагрузка: RViz2 на ноутбуке, не на Jetson. Для сенсорных display выбирать Reliability = Best Effort. Конфигурация RViz2 в `go1_nav` (`rviz/`), если там есть.

## 11. Что проверить на роботе, по порядку

Головной Jetson подключён к ноутбуку оператора по Wi-Fi и к платам робота по Ethernet. `eth0 UP` подтверждает физический линк. Для связи с платами ему ещё нужны IPv4 и маршрут в `192.168.123.0/24`. Если DHCP на этом сегменте отсутствует, организаторы назначают свободный статический адрес. При запуске контейнера с `--network host` (как в `run_head.sh`) контейнер использует адреса и маршруты хоста. Если организаторы предоставляют контейнер в отдельном сетевом пространстве, проверку маршрута выполняйте внутри него.

```bash
ip -br -4 addr show dev eth0
ip route get 192.168.123.161
```

Для прямого подключения ожидаются `dev eth0` и исходный адрес из `192.168.123.0/24`. Если маршрут уходит через Wi-Fi, штатный драйвер и камеры пока недоступны по этому пути. `ROS_DOMAIN_ID=90` нужен всем ROS-узлам команды, но не назначает IP и не создаёт маршрут.


Ничего из этого не проверялось на железе и не собиралось под arm64. Без робота проверено только (в контейнере ROS 2 Humble на x86):
launch-файлы `go1_bringup` с заглушками соседних пакетов (`scripts/dev/test_bringup_stubs.sh`), entrypoint и самопроверка
(`scripts/dev/test_entrypoint.sh`), разбор `cyclonedds.xml` с двумя интерфейсами, запись и закрытие bag, загрузка на тестовый WebDAV.

1. Образ собирается: `docker/head/build.sh` на Jetson (swap, `LRS_JOBS=1` при нехватке памяти; при `Operation not permitted` взять `SECCOMP_UNCONFINED=1`).
   В конце сборки проходят самопроверки: импорт SDK, нет символа V4L2 в librealsense, `ldd -r` без undefined, лидар найден. Затем
   `scripts/run_head.sh check` (ожидаются только WARN про пинги, если робот выключен).
2. Хост: `scripts/preflight.sh`; адреса `192.168.123.x` и `10.10.N.200`, `ping 192.168.123.10`, `.161`, `.14`, `.15`; реальный адрес головного в сети
   робота (`HEAD_ROBOT_IP`, ожидается `.13`).
3. Время: `scripts/time_sync.sh check`, затем `head` и `body`.
4. DDS: `scripts/run_head.sh shell` → `ros2 topic list`; на ноутбуке `ros2 topic list` с `cyclonedds_laptop.xml`. Если ноутбук не видит топики: `GO1_OPERATOR_IP`, multicast, имена интерфейсов.
5. Лидар: `ls /dev/ttyUSB*`, `scripts/run_head.sh sensors enable_realsense:=false`; `ros2 topic hz /scan_raw` (~10 Гц); модель (LD06/LD19) и направление: стена прямо перед роботом должна быть прямой перед ним.
6. RealSense: `rs-enumerate-devices -s` в контейнере; `scripts/run_head.sh sensors enable_lidar:=false`; `ros2 topic hz /camera/color/image_raw/compressed` (15 Гц). Если топика нет: `rs_republish:=true`.
   Загрузка CPU на Nano (`top`), при перегрузке уменьшить профиль. USB 3.0 порт, питание.
7. Камеры: освободить от штатных процессов, `scripts/run_camera.sh up left 0`, `up right 0`; проба `/dev/video<N>` и соответствие Nano → камера (таблица выше); `ros2 topic hz /camera_left/image_raw/compressed` на головном Jetson.
8. Измерить смещения датчиков и вписать в `ros2_ws/src/go1_bringup/config/extrinsics.yaml` (сейчас заглушки), пересобрать слой `ros2_ws`.
9. Драйвер `stock` (`go1_highlevel`) без движения: `robot mode:=stock` (без `enable_motion`), `/odom` ~50 Гц, потом с `enable_motion:=true` при оператор-страховке.
   Имена аргументов, которые `go1_bringup` передаёт в соседние launch-файлы, сверить по `--show-args` (лишние аргументы launch молча игнорирует).
10. Картирование и сохранение карты, затем локализация и Nav2 в навигационном режиме, ArUco с боковых камер (словарь меток).
11. Запись bag: `ros2 bag info`, размер файла за минуту; свободное место на диске Jetson.
12. Загрузка в Nextcloud: пробный `scripts/upload_bag.sh` с маленьким bag.
13. Задание №1: `task1` без движения, затем движение на стенде/с подвесом по правилам организаторов (TODO(go1_gait_bridge)).

## 12. Диагностика

| Симптом | Что делать |
| --- | --- |
| `ROS_DOMAIN_ID is not set` | `export ROS_DOMAIN_ID=...`; значение выдают организаторы |
| С ноутбука нет топиков | совпадает ли `ROS_DOMAIN_ID`; `ros2 daemon stop`; `CYCLONEDDS_URI` ноутбука; в контейнере строка `[go1] DDS interfaces` не пустая; включить трассировку блоком `Tracing` в `cyclonedds.xml` |
| Нет видео с боковых камер на головном | драйверы запущены (`run_camera.sh status`), тот же домен, `DDS_PEERS` указывает на адрес головного в сети робота |
| `failed to increase socket receive buffer size` | в `cyclonedds.xml` включён `SocketReceiveBufferSize`, а `net.core.rmem_max` не поднят: закомментировать или поднять |
| Лидар: `ldlidar communication is abnormal` | порт (`lidar_port`), модель, скорость 230400, провод, нет ли другого процесса на порту |
| RealSense не найден, `Frames didn't arrive` | `privileged` и `/dev:/dev`, root (`RUN_AS=root`), USB 3.0, не V4L2-библиотека (`run_head.sh check`), `usbcore.autosuspend=-1` на хосте |
| Нет `/camera/color/image_raw/compressed` | установлен `compressed_image_transport` (`check`), `rs_republish:=true` |
| Драйвер `stock` не получает HighState | `ip route get 192.168.123.161`, `local_ip:=<адрес интерфейса робота>` у `go1_highlevel` |
| Робот не двигается | `enable_motion:=true`; сервисы `enable` драйвера; в README драйвера проверка минимальной скорости шага |
| Bag без `metadata.yaml` | остановка не была чистой: `ros2 bag reindex <каталог>` |
| `Operation not permitted` в `apt` при сборке | `SECCOMP_UNCONFINED=1 docker/head/build.sh` (старый Docker на JetPack 4.6 и Ubuntu 22.04) |
| Сборка образа убита (`Killed`) | swap 4 ГБ, `LRS_JOBS=1` |
| Нет места на диске | `docker image prune`, `docker system df`; bag пишутся в `~/go1_data/bags` |
| Время прыгает | `scripts/time_sync.sh head`/`body` до запуска ROS 2 |

## 13. Ограничения и отступления от ТЗ и контракта

- `task1.launch.py` запускает Задание №1 (походка, `mode:=rl`); для зачётного прогона Задания №2 есть `navigation.launch.py` и синоним `task2.launch.py`.
- Запись bag выполняет `go1_bringup/bag.launch.py` (тот же состав, что `go1_nav/record.launch.py`); одновременно включать оба нельзя.
- В головном образе нет `go1_side_camera` и `go1_fake_sim` (они исключены `Dockerfile.dockerignore`).
- Для сборки через BuildKit используется `docker/head/Dockerfile.dockerignore`; для устаревшего сборщика файл копируется в `onsite/.dockerignore` (делает `build.sh` при `SECCOMP_UNCONFINED=1`).
- GPU Jetson в образе не используется: база Ubuntu 22.04 для arm64 без CUDA от L4T 32.7. Инференс RL-политики на CPU (numpy).
