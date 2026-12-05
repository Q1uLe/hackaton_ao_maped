# Go1, очный этап: архитектура и контракт интерфейсов

Документ обязателен для всех пакетов в `onsite/`. Если что-то приходится сделать иначе, это фиксируется здесь же.

ТЗ очного этапа: [TZ_onsite.txt](TZ_onsite.txt). Код очного этапа лежит только в `onsite/`. Каталог `participant/` (заочный этап, симулятор) не меняем, но переиспользуем из него идеи и код.

## 1. Задания

| Задание | Что нужно | Баллы |
| --- | --- | --- |
| №1. Походка | Своя походка (RL), команды скорости вручную: прямая 3 м в коридоре 0,8 м, разворот на 180° на месте, дуга R = v/ω от 3 до 4 м. Отправка только через SDK с защитой. Штатная походка запрещена. | 40 |
| №2. Навигация | Свой драйвер `/cmd_vel` штатной походки, свой драйвер боковых камер, карта, локализация, Nav2, ArUco (5 в коридорах, 4 в центре), запись bag. | 60 |

## 2. Вычислители и сеть

| Узел | Адрес | Что на нём работает |
| --- | --- | --- |
| Головной Jetson Nano (`dog_hat`), контейнер команды | VLAN команды `10.10.N.200` и сеть робота `192.168.123.0/24` | всё, кроме боковых камер |
| Штатный Nano №1 | `192.168.123.14` | драйвер боковой камеры |
| Штатный Nano №2 | `192.168.123.15` | драйвер боковой камеры |
| MCU, низкий уровень | `192.168.123.10:8007` UDP | LowCmd/LowState, только через `Go1Client.send_safe()` |
| RasPi, Legged_sport, высокий уровень | `192.168.123.161:8082` UDP | HighCmd/HighState |
| Ноутбук оператора | VLAN команды | RViz2, цель, телеуправление |

- ROS 2 Humble, `rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID` выдают организаторы (берётся из окружения).
- Время настенное (`use_sim_time=false`). Все launch-файлы принимают аргумент `use_sim_time` (нужен для локальных тестов).
- Боковые камеры видны только из сети робота. Ноутбук оператора видит только то, что публикует головной Jetson, поэтому потоки камер для RViz2 ретранслирует головной Jetson (см. `/aruco/debug/...`).

## 3. Режимы управления (взаимоисключающие)

| Режим | Кто управляет | Куда |
| --- | --- | --- |
| `stock` | `go1_highlevel` (штатная походка) | HighCmd → `192.168.123.161:8082` |
| `rl` | `go1_gait` (RL-походка) | `Go1Client.send_safe()` → `192.168.123.10:8007` |

Одновременно два режима запускать нельзя. Любой драйвер не двигает робота без явного разрешения (`enable_motion`).

## 4. Системы координат

`map → odom → base_link`, статические: `base_link → laser`, `base_link → camera_link` (RealSense), `base_link → camera_left`, `base_link → camera_right`.

- `base_link`: центр корпуса, x вперёд, y влево, z вверх.
- `map → odom` публикует slam_toolbox (картирование) или AMCL (локализация).
- `odom → base_link` публикует активный драйвер движения (или лидарная одометрия в режиме `rl`).
- Смещения датчиков задаются в `go1_bringup/config/extrinsics.yaml` и измеряются на роботе.

## 5. Топики

| Топик | Тип | Кто публикует | Примечание |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | `go1_nav/cmd_vel_gate`, телеуправление, миссия | вход драйвера движения |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | Nav2 (контроллер и behaviors) | внутренний: `cmd_vel_gate` поднимает малые скорости до минимальной скорости шага или обнуляет их и публикует `/cmd_vel` |
| `/odom` | `nav_msgs/Odometry` (`odom` → `base_link`) | драйвер движения | плюс TF `odom → base_link` |
| `/imu/data` | `sensor_msgs/Imu` | драйвер движения | |
| `/scan_raw` | `sensor_msgs/LaserScan` | драйвер лидара | frame `laser` |
| `/scan` | `sensor_msgs/LaserScan` | `go1_nav/scan_filter` | без лучей, попавших в корпус; вход SLAM, AMCL, costmap |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox или map_server | |
| `/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | драйвер RealSense | |
| `/camera_left/image_raw/compressed` | `sensor_msgs/CompressedImage` (jpeg) | `go1_side_camera` на штатном Nano | frame `camera_left` |
| `/camera_right/image_raw/compressed` | `sensor_msgs/CompressedImage` (jpeg) | `go1_side_camera` на штатном Nano | frame `camera_right` |
| `/aruco/detections` | `std_msgs/String`, JSON `{"ids": [3, 7]}` | `go1_aruco` | метки в текущих кадрах |
| `/aruco/unique_ids` | `std_msgs/String`, JSON `{"ids": [...]}` | `go1_aruco` | подтверждённые уникальные ID, transient local |
| `/aruco/debug/<camera>/compressed` | `sensor_msgs/CompressedImage` | `go1_aruco` | уменьшенный кадр с разметкой, для RViz2 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz2 (2D Goal Pose) | читает только `go1_mission` |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz2 | AMCL |
| `/mission/state` | `std_msgs/String`, JSON | `go1_mission` | состояние прохода, transient local |

Сервисы (`std_srvs/Trigger`): `/aruco_detector/reset` очищает список уникальных меток (его вызывает `go1_mission` при старте прохода), `/mission_manager/abort` отменяет текущую цель и останавливает проход.

Стандартные топики и action-серверы Nav2 не переименовываются (`/plan`, `/global_costmap/costmap`, `/local_costmap/costmap`, `/navigate_to_pose`, `/follow_waypoints`, `/spin`). Исключение: `bt_navigator` не должен слушать `/goal_pose`, его входная цель перенаправляется на `/goal_pose_nav2`. Цель из RViz2 принимает `go1_mission` и сам вызывает Nav2.

Состав bag по ТЗ п. 6: `/cmd_vel`, `/tf`, `/tf_static`, `/odom`, `/map`, `/scan`, `/scan_raw`, `/global_costmap/costmap`, `/local_costmap/costmap`, `/plan`, три сжатых видеопотока, `/aruco/detections`, `/aruco/unique_ids`, `/mission/state`, `/amcl_pose`, `/goal_pose`.

## 6. Каталоги и пакеты

| Каталог | Назначение |
| --- | --- |
| `onsite/gait/` | RL-походка на реальном роботе без ROS: Python-пакет `go1_gait`, эмулятор низкого уровня на MuJoCo, тесты |
| `onsite/gait_training/` | Проверка политик по сценарию Задания №1, дообучение, материалы для подтверждения |
| `onsite/ros2_ws/src/go1_gait_bridge/` | ROS 2-мост для RL-походки (`/cmd_vel`, телеметрия) |
| `onsite/ros2_ws/src/go1_highlevel/` | Драйвер штатной походки: `/cmd_vel` → HighCmd, HighState → `/odom`, TF, `/imu/data` |
| `onsite/ros2_ws/src/go1_side_camera/` | C++-драйвер боковой камеры (UnitreecameraSDK) → `CompressedImage` |
| `onsite/ros2_ws/src/go1_nav/` | Фильтр скана, конфигурации и launch: картирование, локализация, Nav2, RViz2, запись bag |
| `onsite/ros2_ws/src/go1_fake_sim/` | Лёгкий 2D-симулятор для локальных тестов (не для робота) |
| `onsite/ros2_ws/src/go1_aruco/` | Распознавание ArUco по сжатым потокам, список уникальных ID |
| `onsite/ros2_ws/src/go1_mission/` | Логика прохода: цель из RViz2, осмотр, финиш, итоговый список меток |
| `onsite/ros2_ws/src/go1_bringup/` | Общие launch-файлы, лидар, RealSense, статические TF |
| `onsite/docker/` | Dockerfile для головного Jetson и для штатных Nano |
| `onsite/README.md` | Инструкция запуска всех компонентов (ТЗ п. 6) |

## 7. Точки входа

| Команда | Что запускает |
| --- | --- |
| `ros2 launch go1_highlevel highlevel.launch.py` | драйвер штатной походки |
| `ros2 launch go1_gait_bridge gait.launch.py` | RL-походка с ROS-мостом |
| `ros2 launch go1_side_camera side_camera.launch.py camera_name:=camera_left` | драйвер боковой камеры |
| `ros2 launch go1_nav mapping.launch.py` | фильтр скана и slam_toolbox (без драйверов) |
| `ros2 launch go1_nav navigation.launch.py map:=<yaml>` | фильтр скана, map_server, AMCL, Nav2 (без драйверов) |
| `ros2 launch go1_aruco aruco.launch.py` | распознавание меток |
| `ros2 launch go1_mission mission.launch.py route:=<yaml>` | логика прохода |
| `ros2 launch go1_fake_sim sim.launch.py` | 2D-симулятор вместо робота |

## 8. Параметры робота (значения по умолчанию, уточняются на площадке)

- Контур для Nav2: x от −0,33 до +0,38 м, y ±0,17 м.
- Штатная походка в Nav2: линейная скорость до 0,35 м/с, угловая до 0,7 рад/с. По данным организаторов при 0,1 м/с походка не включалась, точный порог неизвестен. Поэтому у драйвера есть параметр минимальной скорости шага, а Nav2 не должен выдавать ненулевые скорости ниже него.
- Задание №1: линейная скорость 0,1–0,6 м/с, угловая 0,1–0,6 рад/с.
- Лидар: ожидается LD06 или LD19 (`ldlidar_stl_ros2`), 10 Гц, до 12 м.
- Коридоры полигона около 1 м, метки ArUco на высоте боковых камер. Словарь меток по умолчанию `DICT_4X4_50`, задаётся параметром.

## 9. Порядок работы на площадке (Задание №2)

1. Тренировка: `stock`-драйвер, лидар, `mapping.launch.py`, ручной проезд, сохранение карты. Переносные препятствия центральной части из карты убираются.
2. Тренировка: запись точек осмотра в файл маршрута (`route.yaml`), пробные проходы.
3. Зачёт: `navigation.launch.py`, ArUco, миссия, запись bag. Оператор задаёт начальную позу при необходимости и одну конечную цель в RViz2. Дальше вмешательство запрещено.
4. После остановки: `go1_mission` сохраняет итоговый список уникальных ID в файл и печатает его.
