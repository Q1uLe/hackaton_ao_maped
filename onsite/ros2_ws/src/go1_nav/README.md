# go1_nav — карта, локализация и Nav2 для Go1 (штатная походка)

Пакет не запускает драйверы. Нужны: драйвер движения (`/cmd_vel` → робот, `/odom` + TF `odom → base_link`), драйвер лидара (`/scan_raw`, frame `laser`), статический TF `base_link → laser` (`go1_bringup`).

## Состав

| Что | Где |
| --- | --- |
| `scan_filter`: `/scan_raw` → `/scan` (дальности, секторы, «коробка» корпуса) | `go1_nav/scan_filter.py`, `config/scan_filter.yaml` |
| `cmd_vel_gate`: `/cmd_vel_nav` → `/cmd_vel`, ненулевая скорость не ниже порога шага | `go1_nav/cmd_vel_gate.py`, секция `cmd_vel_gate` в `config/nav2.yaml` |
| Картирование: scan_filter + slam_toolbox (online async) | `launch/mapping.launch.py`, `config/slam.yaml` |
| Сохранение карты (pgm+yaml и pose graph) | `ros2 run go1_nav save_map` |
| Очистка карты от переносных препятствий | `tools/clean_map.py` (`ros2 run go1_nav clean_map`) |
| Локализация + Nav2 | `launch/navigation.launch.py`, `config/bt/navigate_to_pose.xml` |
| Профили Nav2: DWB (по умолчанию, `controller:=dwb`) и RPP (`controller:=rpp`) | `config/nav2_dwb.yaml`, `config/nav2.yaml` |
| Препятствия ниже лидара из глубины RealSense (`depth_obstacles:=true`) | `go1_nav/depth_obstacles.py`, `config/depth_obstacles.yaml`, `config/nav2_depth.yaml` |
| Лидарная одометрия вместо одометрии драйвера (`odometry:=lidar`) | `go1_nav/lidar_odom.py`, `go1_nav/scan_match.py`, `config/lidar_odom.yaml` |
| RViz2 для ноутбука оператора | `launch/rviz.launch.py`, `rviz/go1.rviz`, узел `state_marker` |
| Запись bag зачётной попытки | `launch/record.launch.py` — обёртка над `go1_bringup/launch/bag.launch.py` (один рекордер, список топиков `go1_bringup/config/bag_topics.yaml`) |
| Результаты проверки в 2D-симуляторе | `docs/` |

## 1. Картирование (тренировка)

```bash
# на Jetson: драйвер штатной походки + лидар + статические TF уже запущены
ros2 launch go1_nav mapping.launch.py
# на ноутбуке: rviz (карта растёт), телеуправление в /cmd_vel
ros2 launch go1_nav rviz.launch.py
```

Как ездить: старт в известной точке (её поза станет началом системы `map`; удобно ставить робота на старт носом вдоль коридора), скорость 0,2–0,3 м/с, повороты на месте медленно (≤ 0,5 рад/с), в центральной комнате объехать препятствия по кругу, проехать весь полигон до финиша, вернуться назад по возможности (замыкание цикла улучшает карту). Не останавливаться надолго лицом в пустой коридор.

Сохранение (каталог по умолчанию `/data/maps`, должен быть примонтирован в контейнер):

```bash
ros2 run go1_nav save_map --ros-args -p dir:=/data/maps -p name:=course
# -> /data/maps/course.pgm, course.yaml, course.posegraph, course.data
```

## 2. Очистка карты от переносных препятствий

Препятствия центральной комнаты перед зачётом переставляют, в карте должны остаться только стены. В RViz2 инструментом «Publish Point» снять углы комнаты (топик `/clicked_point`), отступить внутрь на 5–10 см:

```bash
ros2 run go1_nav clean_map /data/maps/course.yaml -o /data/maps/course_clean \
    --rect 3.35 -2.15 8.75 2.15            # xmin ymin xmax ymax в системе map
# или многоугольник: --poly "x1,y1 x2,y2 x3,y3 x4,y4"; несколько областей — повторить ключ
```

По умолчанию стирается только «пятно» занятых клеток, целиком лежащее внутри области; всё, что касается границы области (стены), сохраняется. Скрипт печатает, сколько клеток оставлено; `--force` стирает всё внутри. Неизвестные «сердцевины» убранных препятствий становятся свободными. Скрипт без ROS (numpy + PyYAML), можно запускать на ноутбуке. Обязательно открыть `course_clean.pgm` и проверить глазами.

## 3. Навигация (зачёт)

```bash
ros2 launch go1_nav navigation.launch.py map:=/data/maps/course_clean.yaml \
    initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0
```

- Начальная поза задаётся параметрами (значения — float, с точкой) и выставляется AMCL автоматически при старте. Если робот стоит не там — «2D Pose Estimate» в RViz2 (`/initialpose`) работает как обычно.
- `bt_navigator` слушает `/goal_pose_nav2`, а не `/goal_pose`: цель из RViz2 забирает `go1_mission` и вызывает `/navigate_to_pose` и `/spin`.
- Команды контроллера и behaviors идут в `/cmd_vel_nav`, наружу в `/cmd_vel` их выдаёт `cmd_vel_gate`.
- Аргументы: `map`, `use_sim_time`, `controller` (`dwb` | `rpp`, по умолчанию `dwb`), `params_file` (полный путь к файлу Nav2; пусто = по `controller`), `scan_filter_params`, `bt_xml`, `initial_x/y/yaw`, `autostart`, `log_level`, `odometry` (`driver` | `lidar`, по умолчанию `driver`), `lidar_odom_params`, `depth_obstacles` (`false`), `depth_params`, `depth_costmap_params`. В `mapping.launch.py` тоже есть `odometry` и `lidar_odom_params`.
- Через `go1_bringup navigation.launch.py` / `task2.launch.py` те же переключатели: `controller`, `nav_params` (→ `params_file`), `odometry`, `depth_obstacles`.

Проверка локализации перед стартом: в RViz2 скан (красный) должен лечь на стены карты, облако частиц AMCL — компактное. Пройти 1–2 м вручную и убедиться, что облако не расползается. Число и положение частиц: `/particle_cloud`, поза: `/amcl_pose`.

## 4. RViz2 и запись

```bash
ros2 launch go1_nav rviz.launch.py          # ноутбук оператора
ros2 launch go1_nav record.launch.py dir:=/data/bags prefix:=attempt1   # Jetson
```

В `go1.rviz`: карта, TF, скан (фильтрованный; сырой выключен), частицы и поза AMCL, глобальная и локальная costmap, контур, план `/plan`, дуга контроллера, цель `/goal_pose`, текст состояния миссии (`/mission/state` → `/mission/state_marker`), три потока `/aruco/debug/{camera_left,camera_right,camera}/compressed`. Инструменты: 2D Pose Estimate, 2D Goal Pose (→ `/goal_pose`), Publish Point. На ноутбуке нужны пакеты `rviz2`, `nav2_rviz_plugins` (частицы), `compressed_image_transport` (видео), сборка `go1_nav` (или запуск `rviz2 -d go1.rviz` напрямую).

Bag пишет `go1_bringup/bag.launch.py` (в зачётном запуске `go1_bringup navigation.launch.py` он включён по умолчанию, `enable_bag`); `go1_nav record.launch.py` лишь включает его, второй раз не запускать. Топики по ARCHITECTURE.md §5 + `/imu/data`, `/initialpose`, `/cmd_vel_nav`; без сжатия, латченые топики с `transient_local`.

## 5. Выбор планировщика и контроллера

- Планировщик: `SmacPlanner2D`, `cost_travel_multiplier 2.5` — путь держится середины коридора и подальше от препятствий; `allow_unknown: false` — не планирует через дыры карты. Перепланирование 1 Гц.
- Контроллер по умолчанию: голономный DWB (`config/nav2_dwb.yaml`, `controller:=dwb`). Раньше был RPP, но в Gazebo (полная физика, CHAMP, лидарная одометрия) RPP с корпусом 0,71 м в проходах 0,65 м между перегородками и у стен давал «collision ahead» → «Controller patience exceeded» → прерывание финальной цели (2 попытки из 2), DWB на той же раскладке дошёл с первой попытки. В 2D-симуляторе в жёстком режиме (`hard:=true`: задержка команды, раскачка корпуса, шумный скан, лидарная одометрия) то же самое: RPP 76–828 «collision ahead» за проход, застревание с контактами у настроенного RPP, DWB 7 из 7 без предупреждений (`docs/RESULTS.md`, раздел 7). RPP (`config/nav2.yaml`, `controller:=rpp`) оставлен выбираемым.
- Восстановления: очистка costmap → ожидание 2 с (по кругу, до 4 раз, затем цель прерывается). Вращений и отъезда назад в восстановлениях нет: длинный корпус в коридоре 1 м, а сзади робот слеп (зад корпуса в `body_box` фильтра скана). На интеграционной репетиции BackUp рядом с препятствием заклинил робота (docs/RESULTS.md, раздел 6).
- Скорости: до 0,30 м/с (шлюз ограничивает 0,35), угловая до 0,7 рад/с.
- Финиш (оба профиля): цель xy 0,20 м, курс 0,2 рад (~11°), `stateful: true` (достигнутое xy не теряется, пока робот доворачивает). DWB: `xy_goal_tolerance` в `FollowPath` = 0,20 (внутри него включается критик RotateToGoal), `failure_tolerance` 2,0 с (короткая потеря допустимой траектории не прерывает цель). Финальная цель задаётся оператором вдоль коридора, поэтому доворот на месте маленький; доворот на 90° в коридоре 1 м возможен только по центру (радиус корпуса 0,42 м).
- `bt_loop_duration` 50 мс (20 Гц): при 20 мс под нагрузкой Nav2 писал «BT tick rate exceeded».

## 6. Ручки настройки

| Параметр | Где | Смысл |
| --- | --- | --- |
| `min_linear`, `min_angular` | `cmd_vel_gate` | порог запуска шага; поставить чуть выше измеренного |
| `max_vel_x`, `max_speed_xy`, `min_speed_xy` | DWB | крейсерская скорость (0,30) и порог шага (0,12) |
| `PathAlign/PathDist/GoalAlign/GoalDist.scale` | DWB | держаться пути против идти к цели |
| `desired_linear_vel` | RPP | крейсерская скорость (0,30) |
| `regulated_linear_scaling_min_speed`, `min_approach_linear_velocity` | RPP | нижняя граница скорости, держать ≥ порога шага |
| `rotate_to_heading_angular_vel` | RPP | скорость разворота на месте |
| `inflation_radius`, `cost_scaling_factor` | costmap | насколько путь сторонится стен; при «зависаниях» в узких местах уменьшить `inflation_radius` до 0,45 или увеличить `cost_scaling_factor` |
| `footprint`, `footprint_padding` | costmap | контур робота (контракт), запас 1 см |
| `alpha1..alpha5` | AMCL | шум одометрии; если частицы «не успевают» за поворотами — увеличить alpha1 |
| `z_hit/z_rand`, `max_beams` | AMCL | устойчивость к переставленным препятствиям / CPU |
| `mask_sectors_deg`, `body_box` | `scan_filter` | маска корпуса и креплений |
| `max_laser_range`, `*_penalty` | slam | дальность скана в SLAM, доверие одометрии |

## 7. Что измерить на роботе в первую очередь

1. Лидар: TF `base_link → laser` (смещение и особенно курс). Проверка: робот стоит перед стеной, скан в RViz2 параллелен и на верном расстоянии; повернуть робота на месте — стены карты не должны «плыть».
2. Маска корпуса: `ros2 topic echo /scan_raw` / RViz2 на сыром скане: какие лучи бьют в голову, крепления, провода → `mask_sectors_deg` и `body_box` в `config/scan_filter.yaml`.
3. Минимальная скорость шага штатной походки (vx, vy и wz отдельно): подавать 0,08 / 0,10 / 0,12 / 0,15 м/с, смотреть, идёт ли робот → `cmd_vel_gate.min_linear/min_angular`, RPP `min_approach_linear_velocity`, `regulated_linear_scaling_min_speed`, `behavior_server.min_rotational_vel`.
4. Одометрия: проехать 3 м прямо и сделать полный разворот, сравнить `/odom` с рулеткой → масштаб и дрейф курса; при большом дрейфе курса поднять AMCL `alpha1`, `alpha2`.
5. Задержка `/cmd_vel` → движение и реальные ускорения (если робот «запаздывает» — уменьшить `desired_linear_vel`, увеличить `lookahead_dist`).
6. Нагрузка CPU Jetson при всём запущенном (`top`): при нехватке снизить `controller_frequency` до 8, `max_particles` до 1000, `max_beams` до 60, `update_frequency` costmap.

## 8. Препятствия ниже плоскости лидара (`depth_obstacles:=true`)

Лидар видит только свою плоскость (~0,42 м над полом), низкий ящик для него невидим. Узел `depth_obstacles` берёт глубину передней RealSense (`/camera/depth/image_rect_raw` + `camera_info`, как их даёт `go1_bringup/sensors.launch.py`), прореживает (каждый 4-й пиксель, не чаще 5 Гц), переводит точки в `base_link` по статическому TF `base_link → camera_link → camera_depth_optical_frame` (наклон камеры учтён), оставляет полосу 0,06–0,55 м над полом в пределах 1,8 м и публикует виртуальный `LaserScan` `/depth_obstacles/scan` (шаг 1°, в `base_link`): ближайшая точка препятствия → отметка; пол без препятствий → `+inf` (очистка); мало валидных пикселей → `NaN` (ничего не трогать).
- Почему LaserScan, а не PointCloud2: ~90 чисел вместо тысяч точек, costmap трассирует 90 лучей; высота costmap не нужна — полоса уже отфильтрована в узле.
- Отдельный слой `depth_layer` (`config/nav2_depth.yaml`) в локальной и глобальной costmap, а не второй источник `obstacle_layer`: иначе лучи лидара, проходящие НАД ящиком, стирали бы его. `raytrace_min_range 0,9`: камера не видит пол ближе ~0,9 м от `base_link`, там отметки не стираются, пока робот обходит ящик (узел пишет точное значение в лог).
- Включение на роботе: `go1_bringup ... depth_obstacles:=true` включает и поток глубины (`rs_depth_small_profile` 424x240x6), и слой. Измерить: `base_height` (высота `base_link` над полом стоя, по умолчанию 0,30) и наклон `camera_link` в `extrinsics.yaml`. Если пол на 1,5–1,8 м начинает «светиться» отметками при раскачке корпуса — уменьшить `max_range` до 1,4 или поднять `min_height` до 0,08.

## 9. Лидарная одометрия (`odometry:=lidar`)

Запасной вариант, если одометрия штатного драйвера (HighState) плохая. `lidar_odom` сопоставляет каждый скан `/scan` с ключевым (point-to-line ICP из командного `odometry_block/lidar_odometry.py`, перенесён в `go1_nav/scan_match.py`), курс берёт из `/imu/data`, если он свежий, и публикует `/odom` и TF `odom → base_link` (30 Гц, экстраполяция между сканами). При неудачном сопоставлении (пустой коридор, мало перекрытия) поза идёт по прогнозу (курс IMU + затухающая скорость). `go1_bringup odometry:=lidar` сам выключает TF драйвера (`publish_tf:=false`) и переносит его одометрию в `/odom_driver` (пишется в bag для сравнения). В `mode:=rl` (своя походка) одометрии драйвера нет вовсе — только `lidar`.

## 10. Своя походка в навигации (не сделано, оценка)

Задание 2 со своей RL-походкой (+5 баллов) технически возможно: `go1_bringup mode:=rl odometry:=lidar` — Nav2 шлёт `/cmd_vel` в `go1_gait_bridge`, одометрия лидарная (IMU есть в телеметрии моста). Что нужно, прежде чем пробовать:
1. **Квантование команд в шлюзе.** Политика onsite ведёт себя только на определённых командах: разворот на месте ровно ±0,55 рад/с (иначе trim не включается и робот уползает на 0,8–1,9 м), без рамп (команда ступенькой), нулевая команда сразу ведёт в стойку. Режим `cmd_vel_gate` «rl»: |ω| при |v| < порога → ровно ±0,55; линейная скорость → из короткого списка проверенных (например 0 / 0,3 / 0,6), без промежуточных значений; гистерезис, чтобы не дёргать ноль↔ход.
2. **Nav2.** DWB с выборками только по разрешённым скоростям (`vx_samples`, `vtheta_samples` и пределы под список), без бокового хода (`max_vel_y 0`), `min_speed_theta 0,55`; поворот на месте с фактической скоростью 0,2–0,3 рад/с (MuJoCo) — курс замыкается по одометрии, допуск курса финиша увеличить до 0,3 рад. Behavior `spin` — тоже 0,55.
3. **Одометрия:** только `lidar`; проверить на роботе её дрейф на развороте 0,55 рад/с.
4. **Проверка:** сначала эмулятор `onsite/gait/sim` + мост + Nav2 с картой коридора, потом подвешенный робот. Оценка работы: 1–1,5 дня; риск — разворот/остановки по нулевой команде в узких проходах. Рекомендация: только после надёжного прохода штатной походкой.

## Тесты

Юнит-тесты: `python3 -m pytest test/` (фильтр скана, шлюз скоростей, очистка карты, `depth_obstacles` на синтетических кадрах глубины, `lidar_odom` на синтетических сканах). Сквозная проверка — в 2D-симуляторе `go1_fake_sim`, результаты и метрики — `docs/RESULTS.md`.
