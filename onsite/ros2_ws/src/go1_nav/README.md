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
| Локализация + Nav2 | `launch/navigation.launch.py`, `config/nav2.yaml`, `config/bt/navigate_to_pose.xml` |
| Альтернатива с голономным DWB | `config/nav2_dwb.yaml` (`params_file:=...`) |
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
- Аргументы: `map`, `use_sim_time`, `params_file`, `scan_filter_params`, `bt_xml`, `initial_x/y/yaw`, `autostart`, `log_level`.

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
- Контроллер по умолчанию: Regulated Pure Pursuit (RPP). Причины — см. `docs/RESULTS.md`: в симуляторе без столкновений на всех раскладках, ровная скорость (скорость не ниже 0,15 м/с при регулировании, `min_approach_linear_velocity 0.12`), разворот на месте до курса пути, проверка столкновения контуром по дуге, дешёвый по CPU. Голономный DWB (`config/nav2_dwb.yaml`) оставлен как альтернатива.
- Восстановления: очистка costmap → ожидание 2 с (по кругу, до 4 раз, затем цель прерывается). Вращений и отъезда назад в восстановлениях нет: длинный корпус в коридоре 1 м, а сзади робот слеп (зад корпуса в `body_box` фильтра скана). На интеграционной репетиции BackUp рядом с препятствием заклинил робота (docs/RESULTS.md, раздел 6).
- Скорости: до 0,30 м/с (шлюз ограничивает 0,35), угловая до 0,7 рад/с. Цель: xy 0,15 м, курс 0,2 рад (~11°).

## 6. Ручки настройки

| Параметр | Где | Смысл |
| --- | --- | --- |
| `min_linear`, `min_angular` | `cmd_vel_gate` | порог запуска шага; поставить чуть выше измеренного |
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

## Тесты

Юнит-тесты: `python3 -m pytest test/` (фильтр скана, шлюз скоростей, очистка карты). Сквозная проверка — в 2D-симуляторе `go1_fake_sim`, результаты и метрики — `docs/RESULTS.md`.
