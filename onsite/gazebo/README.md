# onsite/gazebo: репетиция Задания №2 в Gazebo организаторов

Испытательный стенд, на роботе не используется. Симулятор организаторов (`go1-sim:v1.0`, сцена Course с проходом 1 м) запускается без окна и связывается с нашим очным стеком из `onsite/ros2_ws/src`: `go1_nav`, `go1_aruco`, `go1_mission`, `go1_bringup`. Для этого есть слой адаптеров (пакет `go1_gazebo_bridge`), скрипты запуска и «судья» по ground truth.

## Состав

| Что | Где |
| --- | --- |
| Подмены для образа симулятора (монтируются только для чтения): лидар → `/scan_raw` с frame `laser`; камеры face, chin и rearDown выключены; боковые камеры только RGB; тени выключены | `sim_overrides/` (подробности в `README_overrides.txt`) |
| Запуск и остановка симулятора (headless, lockstep, домен 170, DDS только через loopback) | `scripts/sim_up.sh`, `scripts/sim_down.sh` |
| Раскладки препятствий центральной комнаты (training, scored_g, scored_h) | `scripts/make_world.py`, переменная `WORLD_LAYOUT` |
| Контейнер стека и сборка пакетов | `scripts/stack_up.sh`, `scripts/in_stack.sh`, `scripts/stack_stop.sh` |
| Адаптеры: статический TF `base_link → trunk`, `/odom` и TF `odom → base_link` (лидарно-IMU одометрия команды с заочного этапа, режим `ground_truth` для диагностики), переименование фронтальной камеры в `/camera/color/image_raw/compressed` | `go1_gazebo_bridge/` (`adapters.launch.py`) |
| Смоук-тест: SLAM на лету + Nav2 → ближняя цель | `scripts/smoke_run.sh`, `smoke.launch.py` |
| Картирование: скриптовый «оператор» + slam_toolbox → `save_map` → `clean_map` → сравнение с геометрией мира | `scripts/mapping_run.sh`, `mapping.launch.py` |
| Зачётная попытка: `go1_bringup navigation.launch.py enable_robot:=false` (AMCL + Nav2 + ArUco + миссия + bag) | `scripts/scored_run.sh`, `scored.launch.py`, `config/route_gazebo.yaml` |
| Судья: отправляет одну цель `/goal_pose`, по ground truth пишет JSON | `gt_monitor` |
| Результаты (JSON, карты) | `results/` |

Отличия симулятора от контракта и как они закрыты:

- Базовый фрейм — `trunk`, это и есть `base_link` (статический TF identity).
- Симулятор не публикует `odom → trunk`. Это делает `sim_odometry` (код команды с заочного этапа).
- Лидар в симуляторе называется `/scan`, а `/scan` у нас — выход `scan_filter`. Поэтому URDF подменён: симулятор сразу публикует `/scan_raw` с frame `laser`.
- JPEG боковых камер симулятор уже публикует на контрактных топиках `/camera_left|camera_right/image_raw/compressed` (image_transport). Фронтальный поток `/camera/image_raw/compressed` пересылается в `/camera/color/image_raw/compressed` с ограничением 5 Гц.
- Вспомогательная цель симулятора выключена (`auto_goal:=false`), иначе через 15 с она сама запустила бы `go1_mission`.

## Команды (на удалённом ноутбуке, из `~/work/hackaton_ao_maped`)

```bash
# синхронизация с Mac
rsync -az --delete /Users/samvel/hackaton/go1-onsite/onsite/gazebo/ hackaton:work/hackaton_ao_maped/onsite/gazebo/

bash onsite/gazebo/scripts/stack_up.sh                    # контейнер onsite-gazebo + colcon build (~10 с)

# 1. смоук-тест (свежий симулятор: робот в точке спавна, map == world)
CAMS=none bash onsite/gazebo/scripts/sim_up.sh
GOAL_X=2.5 bash onsite/gazebo/scripts/smoke_run.sh        # -> /runs/smoke_*/result.json
bash onsite/gazebo/scripts/sim_down.sh

# 2. картирование (раскладка training, как в мире организаторов)
CAMS=none bash onsite/gazebo/scripts/sim_up.sh
bash onsite/gazebo/scripts/mapping_run.sh                 # -> /runs/maps/course{,_clean}.{pgm,yaml}
bash onsite/gazebo/scripts/sim_down.sh

# 3. зачётная попытка на очищенной карте при других препятствиях
WORLD_LAYOUT=scored_g CAMS=all bash onsite/gazebo/scripts/sim_up.sh
bash onsite/gazebo/scripts/scored_run.sh                  # -> /runs/scored_*/result.json (KEEP_BAG=1 — оставить bag)
ALL=1 bash onsite/gazebo/scripts/sim_down.sh              # остановить симулятор и контейнер стека
```

`/runs` = `/srv/samvel-work/runs/gazebo` (диск `/srv`). Системный диск почти заполнен, поэтому логи симулятора пишутся в tmpfs, а сборка стека идёт в tmpfs `/tmp` контейнера. Bag по умолчанию удаляется после `ros2 bag info`: попытка длиной 540 с занимает 376 МБ.

Переменные `sim_up.sh`: `CAMS=none|side|front|all`, `CAM_W/CAM_H/CAM_RATE` (по умолчанию 320x276 при 5 Гц), `WORLD_LAYOUT`, `SIM_CPUS` (4), `DOMAIN` (170). Переменные `scored_run.sh`: `MAP`, `ROUTE`, `GOAL_X/Y/YAW`, `ODOM=lidar|ground_truth`, `NAV_PARAMS` (yaml Nav2 для A/B; пусто = `go1_bringup`, как на роботе), `ARUCO`, `BAG`, `CAMERAS` (true/false), `TIMEOUT`, `KEEP_BAG`.

## Что меряет судья (`gt_monitor`)

Ground truth берётся из `/odom/ground_truth` (p3d Gazebo). Робот появляется в (0, 0, 0), поэтому мировая система совпадает с `map`.

- Цель достигнута, если расстояние до финиша (22.7, 0) не больше 0.5 м; отдельно пишется ошибка курса.
- Время в sim-секундах от цели до `DONE` и в настенных секундах.
- Длина пути.
- Столкновения: прямоугольник корпуса x −0.25…0.30, y ±0.15 в позе GT пересекается со стенами, перегородками или цилиндрами из файла мира. Это геометрическая оценка: топика контактов корпуса в симуляторе нет. Эпизоды разделяются паузой больше 1 с. Пишется также минимальный зазор.
- Ошибка локализации (TF `map → base_link` против GT) и дрейф одометрии.
- ArUco: `/aruco/unique_ids` сравнивается с метками в файле мира (19 меток, id 0–18; в центральной комнате мира организаторов меток нет), ошибочные ID, пропущенные.

## Результаты (5 декабря, ноутбук под нагрузкой других агентов, load average 12–30 на 8 потоков)

**Симулятор.** Без теней и с RGB-камерами коэффициент реального времени (RTF) 0.47–0.69 при любом наборе камер. С тенями: 0.08 для двух боковых depth-камер 464x400 и 0.05 для всех. Готовность наступает через 12–45 с.

**Адаптеры.** TF `odom → base_link → trunk → laser` есть, `/scan_raw` идёт с frame `laser` на 20 Гц sim. Одометрия команды совмещает 99–100 % сканов в движении. `/camera/color/image_raw/compressed` и боковые JPEG публикуются.

**Смоук-тест.** SLAM на лету, Nav2 RPP, цель (2.5, 0): `SUCCEEDED` за 9.5 с sim. Ошибка до цели по GT 0.12 м, локализация в среднем 0.06 м, контактов 0 (`results/smoke/result.json`).

**Картирование.** Скриптовый оператор прошёл 24 точки за 212 с sim (244 с настенных), контактов 0. Затем `save_map` и `clean_map --rect 3.35 -2.15 8.75 2.15`: стёрто 205 клеток, 6 клеток у стен оставлено. Сравнение со стенами мира при допуске 0.10 м:

| карта | precision | recall | средняя ошибка | клетки препятствий в комнате |
| --- | --- | --- | --- | --- |
| `course` | 0.902 | 0.989 | 0.131 м | 205 |
| `course_clean` | 0.977 | 0.989 | 0.025 м | 0 |

Картинка: `results/mapping/compare_course_clean.png`.

**Зачётная попытка, раскладка `scored_g`, 3 камеры.** Карта очищенная, одометрия лидарная. Маршрут: точка осмотра (6.1, 1.5) в центральной комнате, spin 4×90°, затем финиш (`results/scored_g_all_cams/result.json`).

- По GT робот остановился в 0.23 м от финиша (допуск 0.5 м), ошибка курса 21.7°. Но сама миссия записала `final_reached: false`: последняя цель 6 раз прервалась (RPP «collision ahead» → «patience exceeded» у стены коридора), миссия закончилась `DONE` с пропуском финала.
- 185.5 с sim, 493 с настенных (RTF 0.38), путь 31.5 м.
- Контактов 0, минимальный зазор 0.12 м.
- Локализация: среднее 0.12 м, p95 0.19 м, максимум 0.21 м, курс до 4.8°. Дрейф одометрии на финише 0.22 м.
- ArUco: 19 из 19 правильных, ошибочных 0. Одиночная ложная детекция id 21 в `/aruco/detections` подтверждение не прошла.

**Зачётная попытка, раскладка `scored_h`, 2 боковые камеры, RPP** (`results/scored_h_side_cams/result.json`).

- Цель не достигнута: робот застрял в (15.97, −0.04) перед первой перегородкой (x 16.3, проход 0.65 м), в 6.73 м от финиша. Финальная цель 6 раз быстро прервалась («Controller patience exceeded»), миссия `DONE`, `final_reached: false`.
- 169 с sim, 232 с настенных, путь 25.2 м. Контактов 0, минимальный зазор 0.08 м.
- Локализация: среднее 0.078 м, p95 0.126 м, максимум 0.22 м. Дрейф одометрии 0.17 м.
- ArUco: 14 из 19 (id 0–13), ошибочных 0. Не найдены 14–18: они за точкой остановки. Кадры с боковых камер у финиша (снятые отдельно) дают id 17 и 18, то есть боковые камеры метки видят.

**A/B: тот же `scored_h`, без камер и ArUco, Nav2 из `go1_nav/config/nav2_dwb.yaml` (DWB)** (`results/ab_dwb_scored_h_nocams/result.json`, запуск `NAV_PARAMS=/tmp/ws/install/go1_nav/share/go1_nav/config/nav2_dwb.yaml ARUCO=false BAG=false CAMERAS=false bash onsite/gazebo/scripts/scored_run.sh`).

- Цель достигнута с первой попытки, `final_reached: true`: 0.25 м от финиша, курс 2.2°, ни одного прерывания.
- 124 с sim, 144 с настенных, путь 31.6 м. Контактов 0, минимальный зазор 0.09 м.
- Локализация: среднее 0.075 м, p95 0.16 м. Дрейф одометрии 0.11 м.

Не сделано (работы остановлены координатором, чтобы освободить CPU): RPP без камер на `scored_h` (запуск сорвался из-за ошибки в `scored_run.sh` с пустым `nav_params:=`, теперь исправлено) и полная попытка с DWB, тремя камерами, ArUco и bag.

## Что найдено

1. RPP (`go1_bringup` по умолчанию) с корпусом 0.71 м плохо проходит змейку из перегородок (проходы 0.65 м) и подход к финишу: «detected collision ahead», затем «Controller patience exceeded» и прерывание цели. В двух попытках из двух финал прерван, в одной робот застрял. DWB на той же раскладке прошёл чисто. Предложение: сделать DWB (`nav2_dwb.yaml`) профилем по умолчанию для Задания 2 или настроить RPP (`rotate_to_heading_min_angle` 0.3, меньше `max_allowed_time_to_collision_up_to_carrot`, больше терпение контроллера и `failure_tolerance`, инфляция и `cost_scaling_factor`, чтобы путь шёл по центру проходов).
2. `go1_mission`: 6 повторов финальной цели тратятся за секунды. Лучше ограничивать повторы временем (например `final_timeout_s`) с паузой между попытками.
3. Python-узлы (`scan_filter`) падают с RuntimeError в `take_message` при SIGINT. Лечится `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` и своим обработчиком сигнала либо try/except вокруг spin.
4. Под нагрузкой Nav2 пишет «BT tick rate exceeded».
5. Bag со всеми камерами пишет около 0.7 МБ/с (376 МБ за 540 с): место на диске Jetson нужно планировать.

## Ограничения

- Стены и препятствия в Gazebo идеальные, походка CHAMP, а не Legged_sport. Одометрия здесь лидарная (код с заочного этапа), а на роботе её даст `go1_highlevel`. Поэтому пороги скорости шага, задержки и дрейф реального робота здесь не проверяются.
- Столкновения оцениваются геометрически по прямоугольнику, а не по контактам физики.
- Боковые камеры уменьшены до 320x276 при 5 Гц (у робота 928x800 при 16 Гц), кадры не перевёрнуты.
