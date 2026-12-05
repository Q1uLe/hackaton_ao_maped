# go1_fake_sim — лёгкий 2D-симулятор для проверки навигации

Только для локальных тестов. На роботе не запускается.

Заменяет драйвер штатной походки и лидар: принимает `/cmd_vel`, публикует `/odom` + TF `odom → base_link`, `/scan_raw` (frame `laser`), статический TF `base_link → laser`, `/clock` (симуляционное время), эталон и метрики столкновений.

## Модель

- Мир в YAML (`worlds/course.yaml`): стены и неподвижные барьеры (прямоугольники), переносные препятствия центральной комнаты в виде раскладок (`training`, `scored_a`, `scored_b`, `scored_c`, `random` + `seed`), 9 меток ArUco (5 в коридорах, 4 на стенах комнаты: id, x, y, z, yaw, size), маршрут оператора для картирования (`mapping_route`) и точки осмотра (`waypoint_route`). Геометрия взята из `course_w10.world` публичного симулятора (коридоры 1 м).
- Походка: голономная (vx, vy, wz), инерционное звено (τ = 0,25 с) + ограничения ускорений; если линейная скорость команды ниже `min_linear_speed` (0,10 м/с) и угловая ниже `min_angular_speed` (0,15 рад/с), робот стоит (походка не запускается). Таймаут команды 0,5 с.
- Столкновения: прямоугольный контур из контракта (x −0,33…+0,38, y ±0,17) проверяется по границам всех препятствий (точки через 1 см). Шаг, ведущий в препятствие, отменяется, робот останавливается; непрерывный контакт считается одним эпизодом.
- Лидар: 450 лучей, 10 Гц, 0,02…12 м, шум 1 см, 1 % пропусков, сектор самозатенения (по умолчанию 150…210° в кадре лазера, дальность 0,12 м) — проверка `scan_filter`.
- Одометрия с дрейфом (`drift:=true`): ошибки масштаба (vx +4 %, vy −8 %, wz +3 %), смещение скорости рыскания `yaw_bias` (0,004 рад/с), шум 0,02 м/с и 0,02 рад/с.
- Низкие препятствия (`height` < 0,40 м в YAML, раскладка `low_a`: ящик 0,5×0,5×0,15 м и цилиндр высотой 0,20 м): лидар их не видит, контур с ними сталкивается — проверка `depth_obstacles`.
- Жёсткий режим (`hard:=true`, ближе к Gazebo и роботу): задержка команды 0,2 с, τ = 0,45 с, ускорение 0,5 м/с², раскачка корпуса (рыскание ±0,05 рад и боковое ±0,015 м с частотой 1,8 Гц, видна в скане и одометрии), шум дальности 3 см, 5 % пропусков, шум одометрии 0,05 м/с / 0,04 рад/с.
- IMU `/imu/data` (25 Гц, только ориентация по рысканию с дрейфом 0,0003 рад/с и шумом) — для `lidar_odom`.
- `/clock` с коэффициентом `real_time_factor`; при нехватке CPU симуляция просто замедляется, поэтому тесты устойчивы к нагрузке.

## Топики симулятора

| Топик | Тип | Что |
| --- | --- | --- |
| `/sim/ground_truth` | `nav_msgs/Odometry` (frame `world`) | истинная поза |
| `/sim/collisions` | `std_msgs/Int32`, latched | число эпизодов столкновения |
| `/sim/in_collision` | `std_msgs/Bool` | контакт сейчас |
| `/sim/min_clearance` | `std_msgs/Float32` | текущий зазор контура до препятствий, м |
| `/sim/status` | `std_msgs/String` JSON | время, поза, столкновения, минимальный зазор, пройденный путь |
| `/sim/world` | `std_msgs/String` JSON, latched | раскладка и метки |

## Запуск

```bash
ros2 launch go1_fake_sim sim.launch.py layout:=scored_b seed:=3 drift:=true real_time_factor:=1.0
```

Аргументы: `world`, `layout`, `seed`, `real_time_factor`, `drift`, `yaw_bias`, `min_linear_speed`, `min_angular_speed`, `start_x/start_y/start_yaw` (по умолчанию старт из файла мира), `hard` (`false`), `odom_tf` (`true`; `false` — одометрию и TF даёт `go1_nav lidar_odom`), `odom_topic` (`odom`; для лидарной одометрии `odom_driver`, как у драйвера в `go1_bringup odometry:=lidar`).

## Инструменты проверки

- `scripted_teleop` — «оператор» для картирования: ведёт робота по `mapping_route` по эталонной позе.
- `nav_rehearsal` — шлёт цели `NavigateToPose` (и `Spin` 360°) как `go1_mission`, считает: достигнута ли цель по эталону (0,25 м, 15°), столкновения, минимальный зазор, время, восстановления, остановки > 3 с, ошибку локализации AMCL, скорости ниже порога в `/cmd_vel`.
- `map_compare` — эталонная карта из мира (`--export-gt`) и метрики карты SLAM (precision/recall стен, остаток препятствий в комнате, PNG-наложение).
- `fake_cameras` — синтетические кадры JPEG (5 Гц) для `/camera_left`, `/camera_right` и `/camera/color` (`.../image_raw/compressed`): метки DICT_4X4_50 из файла мира рисуются по модели pinhole, если они в кадре, смотрят лицом к камере, ближе 4 м и не закрыты стенами/препятствиями (2D-луч к центру метки). Без дисторсии и смаза, фон — серый шум. Только для тестов go1_aruco/go1_mission.
- `mission_rehearsal` — «оператор» для настоящего `go1_mission`: ждёт Nav2 и миссию в WAITING_GOAL, публикует ОДИН `/goal_pose` на финиш (в системе карты, через позы картирования), следит за `/mission/state` до DONE/ABORTED и сверяет с эталоном: ошибка финиша, столкновения, зазор, время, пропущенные пункты, ID ArUco (верные/лишние), файл результата.
- `scripts/run_mapping.sh OUT [RTF]` — репетиция картирования; `scripts/run_scored.sh LAYOUT SEED MAP OUT [GOALS] [RTF] [PARAMS]` — репетиция зачётного прохода; `scripts/build.sh` — сборка в контейнере (go1_nav, go1_fake_sim, go1_mission, go1_aruco, go1_bringup).
- `scripts/make_route.py LAYOUT LANDMARKS OUT` — маршрут миссии как у оператора: точка обзора в комнате, разворот 360° по 90° с паузами 1 с, точка внутри препятствия (должна быть пропущена), вторая точка обзора.
- `scripts/run_mission.sh LAYOUT SEED MAPDIR OUT [YAW_BIAS]` — интеграционная репетиция: симулятор + fake_cameras + go1_nav navigation.launch + go1_aruco + go1_mission + mission_rehearsal; `scripts/batch_mission.sh MAPDIR OUT` — три раскладки.
- `scripts/run_bringup.sh MAPDIR OUT` — то же через `go1_bringup navigation.launch.py` (enable_robot:=false): проверка стыков — список узлов, издатели `/cmd_vel`, подписчики `/goal_pose`, bag (одна запись).
- `fake_depth` — синтетическая глубина передней RealSense (`/camera/depth/image_rect_raw` 16UC1 424x240 + `camera_info`, статические TF камеры, параметр `pitch_deg`): пол, высокие и низкие препятствия, шум как у D435 (≈ 0,2 % · d²), 1 % пропусков.
- `odom_eval` — ошибка одометрий (`topics`, по умолчанию `/odom` и `/odom_driver`) относительно эталона после совмещения в первый момент: позиция и курс (среднее/макс/конечное), пройденный путь; пишет JSON (`output`) и `ODOM_EVAL {...}`.
- `scripts/run_options.sh LAYOUT SEED MAPDIR OUT ODOMETRY DEPTH [GOALS]` — зачётный проход с `odometry:=driver|lidar` и `depth_obstacles:=true|false`, плюс `odom_eval` и CPU узлов (`ps`).
- `scripts/run_chicane.sh LABEL NAV2_PARAMS SEED MAPDIR OUT [HARD] [ODOMETRY]` — сравнение контроллеров: старт перед перегородками (проходы 0,65 м), цель за ними; печатает `CHICANE {...}` (дошёл, ошибка финиша, столкновения, зазор, время, восстановления, «collision ahead», «patience exceeded», «BT tick rate»).
- `scripts/nav2_override.py IN OUT node.path=value ...` — копия файла Nav2 с изменёнными параметрами (для A/B без правки конфигов).
- `scripts/run_mission.sh`: переменная окружения `ODOMETRY=lidar` запускает миссию на лидарной одометрии.
