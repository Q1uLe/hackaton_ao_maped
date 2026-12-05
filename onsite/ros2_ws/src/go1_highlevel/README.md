# go1_highlevel: драйвер штатной походки Go1

ROS 2-драйвер штатной походки Unitree (Legged_sport) поверх FreeDog SDK: `/cmd_vel` (`geometry_msgs/Twist`) превращается в `HighCmd` (UDP `192.168.123.161:8082`), а `HighState` публикуется как `/odom`, TF `odom -> base_link`, `/imu/data` и JSON-статус. Это драйвер из п. 4.1 ТЗ: им водят робота вручную при построении карты и его же использует Nav2 на зачёте. Режим `stock` из ARCHITECTURE.md; одновременно с RL-походкой (`go1_gait_bridge`) запускать нельзя.

Состав пакета:

| Файл | Что это |
| --- | --- |
| `go1_highlevel/driver_node.py` | узел `go1_highlevel_driver` |
| `go1_highlevel/shaping.py` | лимиты, подъём до минимальной скорости, ускорения, автомат режимов (без ROS, покрыт тестами) |
| `go1_highlevel/protocol.py`, `odom.py` | кодирование HighCmd/HighState через `ucl`, UDP-канал, одометрия |
| `go1_highlevel/teleop_keyboard.py` | телеуправление с клавиатуры |
| `go1_highlevel/fake_legged_sport.py` | фейковый робот (UDP-сервер с протоколом Legged_sport) для локальных тестов |
| `launch/highlevel.launch.py`, `config/highlevel.yaml` | запуск и параметры |
| `launch/highlevel_fake.launch.py` | драйвер + фейковый робот на localhost |
| `test/` | unit-тесты и интеграционный прогон |

## Запуск

```bash
ros2 launch go1_highlevel highlevel.launch.py                       # только телеметрия, робот не двигается
ros2 launch go1_highlevel highlevel.launch.py enable_motion:=true   # с движением
ros2 launch go1_highlevel highlevel.launch.py use_sim_time:=true odom_source:=integrate local_ip:=192.168.123.X
ros2 run go1_highlevel teleop_keyboard                              # ручное управление (отдельный терминал)
# проверка без робота:
ros2 launch go1_highlevel highlevel_fake.launch.py
```

Без `enable_motion` драйвер не отправляет ни одного кадра движения. Включение и выключение на лету:

```bash
ros2 service call /go1_highlevel_driver/enable     std_srvs/srv/Trigger   # нейтральный кадр, 3 с FORCE_STAND, потом готов к /cmd_vel
ros2 service call /go1_highlevel_driver/disable    std_srvs/srv/Trigger   # нули, FORCE_STAND, отправка прекращается
ros2 service call /go1_highlevel_driver/stand_up   std_srvs/srv/Trigger   # STAND_UP, затем FORCE_STAND (нужен enable)
ros2 service call /go1_highlevel_driver/stand_down std_srvs/srv/Trigger   # STAND_DOWN, /cmd_vel игнорируется
ros2 param set /go1_highlevel_driver min_linear_speed 0.2                 # лимиты и минимумы меняются без перезапуска
```

## Как работает

- Поток отправки (отдельный поток, `send_rate_hz`) шлёт кадр на каждом тике. Последовательность как в `examples/high_walk.py`: один нейтральный кадр (mode 0), `FORCE_STAND` `start_stand_duration` (3 с), затем `VEL_WALK + TROT` при ненулевой команде. После `idle_stand_delay` (2 с) нулевой команды возвращается `FORCE_STAND`. Команды во время старта игнорируются.
- Формирование команды: ограничение `max_vx/max_vy/max_wz` (0,35 / 0,25 / 0,7), ограничение ускорения (`max_accel_*`, 0 отключает), подъём до минимума. Если `0 < |v| < min_linear_speed`, вектор (vx, vy) растягивается до минимума с тем же направлением. Если линейная скорость нулевая, а `0 < |wz| < min_angular_speed`, поворот на месте поднимается до минимума (при движении по дуге wz не трогается). 0 отключает подъём. Ступенчатая рампа не задерживается в мёртвой зоне ниже минимума.
- Сторож: нет `/cmd_vel` дольше `cmd_timeout` (0,5 с) означает нулевая скорость немедленно (без рампы). При остановке (SIGINT/SIGTERM) отправляются нулевые скорости `shutdown_time` (0,2 с) и затем `FORCE_STAND` 0,2 с.
- Телеметрия: приёмный поток принимает кадры только с `robot_ip`, проверяет длину 1087 и заголовок `FE EF`, разбирает не чаще `state_parse_rate_hz` (100 Гц). Нет данных или они старше `telemetry_timeout` (1 с): предупреждение раз в 5 с, `/odom` не публикуется, узел работает дальше. Ошибки сокета считаются (`socket_errors` в статусе), сокет переоткрывается.
- `/odom` (`odom -> base_link`) и TF одновременно с частотой `publish_rate_hz` (50 Гц), `/imu/data` (frame `imu_frame`, по умолчанию `base_link`, считается, что IMU сонаправлена с корпусом), `/highlevel/status` (String JSON, 2 Гц): `driver_state`, `motion_enabled`, `mode`, `gait`, `battery_soc`, `bms_current_ma`, `foot_force`, `telemetry_age_s`, `tx_frames`, `rx_frames`, `socket_errors`, `sent_vel`.
- `odom_source`: `position` (x, y из `HighState.position`, курс из кватерниона IMU) или `integrate` (интегрирование `HighState.velocity` с курсом IMU). В обоих случаях при `zero_odom_at_start` одометрия стартует из (0, 0, 0). `velocity_frame` (`body` или `world`) задаёт систему координат `HighState.velocity`.
- `use_sim_time` поддерживается для штампов сообщений; поток отправки и сторож используют монотонные часы.

## Чек-лист запуска на реальном роботе

1. Сеть. Головной Nano и робот в `192.168.123.0/24`; на интерфейсе, смотрящем в сеть робота, задан статический адрес (например `192.168.123.16/24`, не занятый другими). Проверка:
   ```bash
   ip -br addr                                  # адрес на нужном интерфейсе
   ip route get 192.168.123.161                 # dev должен быть интерфейсом робота, src = ваш адрес
   ping -c 3 192.168.123.161
   ```
   Если маршрут идёт через другой интерфейс, задайте `local_ip:=<адрес интерфейса робота>`.
2. Состояние робота. Робот включён, стоит на ровном полу, штатная Legged_sport запущена (штатный режим, не низкоуровневый). Не должен работать никакой другой процесс управления: RL-мост, низкоуровневые примеры, пульт в режиме, который шлёт команды. Вокруг свободно 2 м, оператор у кнопки аварийной остановки.
3. Только телеметрия: `ros2 launch go1_highlevel highlevel.launch.py` (без `enable_motion`). Если данных нет, `ros2 topic echo /highlevel/status` пуст и в логе «no HighState received». Робот может не слать HighState сам: тогда запустите с `request_telemetry:=true` (драйвер шлёт нейтральные кадры mode 0 с частотой 5 Гц; это не команда движения, но проверьте на роботе, что он остаётся спокойным).
4. Ожидаемая телеметрия: `ros2 topic hz /odom` около 50 Гц; `battery_soc` 0..100; `foot_force` ненулевая, когда стоит; при неподвижном роботе `/odom` не дрейфует, `/imu/data` показывает ускорение около 9,8 по z. `ros2 topic echo /highlevel/status --field data`.
5. Безопасный первый тест. Робот стоит, площадка свободна. Запустите с `enable_motion:=true` (или сервис `enable`): робот 3 с принимает FORCE_STAND. Затем в другом терминале `ros2 run go1_highlevel teleop_keyboard`, нажмите `w` на 1-2 с и пробел. Сначала малая скорость (0,2 м/с, `-` и `+`). Проверьте остановку по пробелу и по Ctrl-C телеопа (через 0,5 с сторож). Только потом `a/d` и `q/e`.
6. Проверка одометрии (обязательно, по ARCHITECTURE.md): пройти вперёд 1 м по рулетке и сравнить `ros2 topic echo /odom --field pose.pose.position`. Затем повернуть на месте на 90° и убедиться, что yaw в `/odom` меняется в нужную сторону (против часовой = плюс). Если x уезжает не по оси, проверьте `velocity_frame` и `odom_source` (см. ниже).
7. Остановка: `ros2 service call /go1_highlevel_driver/disable std_srvs/srv/Trigger` либо Ctrl-C драйвера.

## Подбор минимальных скоростей и масштаба

- По данным организаторов 0,1 м/с походку не запускает. Порог неизвестен; в `config/highlevel.yaml` стоят `min_linear_speed: 0.12` и `min_angular_speed: 0.25` (оба значения угаданы и должны совпадать с `min_linear` и `min_angular` узла `cmd_vel_gate` из `go1_nav`; значения 0.15 и 0.3 в коде действуют только при запуске без этого файла). Проверка: телеоп на малой скорости (`-` до 0,05) или `ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.12}}"` при `min_linear_speed:=0`. Найдите наименьшую скорость, при которой робот стабильно идёт, и задайте минимум чуть выше (`ros2 param set ... min_linear_speed 0.2`). То же для поворота: `angular: {z: 0.2}` при `min_angular_speed:=0`.
- Nav2 не должен выдавать ненулевые скорости ниже минимума (иначе драйвер поднимет их до минимума и робот пойдёт быстрее, чем просил Nav2). Согласуйте с `nav`: `min_vel_x`/порог скорости в контроллере не меньше `min_linear_speed`.
- Масштаб команды `cmd_scale_linear/angular` (по умолчанию 1,0: значение в кадре трактуется как м/с, как в примере организаторов). В документации Unitree скорость HighCmd нормирована в диапазон -1..1. Проверьте измерением: команда 0,2 при масштабе 1 должна давать около 0,2 м/с по рулетке и секундомеру. Если фактическая скорость другая, подберите масштаб (wire = скорость / масштаб).

## Проверить на роботе первым делом

- Система координат и оси `HighState.position` и `HighState.velocity` (инерциальная или собственная система, знак y и yaw). Оба режима `odom_source` работают, `velocity_frame` переключает интерпретацию скорости. Выберите тот режим, который совпадает с рулеткой.
- Кто отвечает на кадры: шлёт ли робот HighState сам или только в ответ на кадры; порт назначения ответа (драйвер слушает `local_port: 8090` и отвечает с того же сокета).
- Частота отправки: по умолчанию 250 Гц (организаторы 500 Гц, 2 мс). Если походка дёргается, поднимите `send_rate_hz` до 500; смотрите загрузку CPU Nano.
- Какой режим нужен перед стартом (робот стоит или лежит) и что происходит при `idle_stand_delay` (VEL_WALK с нулём или FORCE_STAND); при переключении режима возможен рывок.
- Согласованность IMU с корпусом (`imu_frame`), знак yaw в одометрии.

## Телеуправление

`ros2 run go1_highlevel teleop_keyboard` (окно терминала должно быть в фокусе): `w/s` вперёд/назад, `a/d` вбок, `q/e` поворот, пробел или `x` стоп, `+/-` линейная скорость (шаг 0,05), `]/[` угловая (шаг 0,1), Esc или Ctrl-C выход со стопом. Нажатая клавиша удерживается (команда повторяется 10 Гц) до следующей клавиши или пробела; параметр `key_timeout` (например `--ros-args -p key_timeout:=0.5`) сбрасывает команду через заданное время. Скорости по умолчанию 0,2 м/с и 0,4 рад/с, максимумы 0,35 и 0,7 (и всё равно ограничиваются драйвером). При обрыве связи сработает сторож драйвера. Во время зачётной попытки телеоп не запускать.

## Параметры (config/highlevel.yaml)

Сеть: `robot_ip`, `robot_port`, `local_ip`, `local_port`. Безопасность: `enable_motion`, `request_telemetry`, `telemetry_request_hz`, `cmd_timeout`. Отправка: `send_rate_hz`. Режимы: `start_stand_duration`, `stand_up_duration`, `idle_stand_delay`, `shutdown_time`. Ограничения: `max_vx`, `max_vy`, `max_wz`, `max_accel_linear`, `max_accel_angular`, `min_linear_speed`, `min_angular_speed`, `cmd_scale_linear`, `cmd_scale_angular`. Имена: `cmd_vel_topic`, `odom_topic`, `imu_topic`, `status_topic`, `odom_frame`, `base_frame`, `imu_frame`, `publish_tf`. Телеметрия: `odom_source`, `velocity_frame`, `zero_odom_at_start`, `publish_rate_hz`, `status_rate_hz`, `telemetry_timeout`, `state_parse_rate_hz`, ковариации `pose_cov_xy`, `pose_cov_yaw`, `twist_cov_lin`, `twist_cov_ang`. На лету меняются лимиты, минимумы, `cmd_timeout`, `idle_stand_delay`, масштабы и `enable_motion`.

## Тесты

Внутри контейнера разработки (SDK: `pip3 install --user <wheel>`; тянет `crcmod`):

```bash
/repo/onsite/ros2_ws/src/go1_highlevel/run_tests.sh                 # сборка и unit-тесты (23)
source /tmp/ws/install/setup.bash
python3 /repo/onsite/ros2_ws/src/go1_highlevel/test/integration_run.py --out /runs [--only s3,s7]
```

Интеграционный прогон поднимает фейкового робота и драйвер отдельными процессами, публикует `/cmd_vel` по сценарию и сверяет `/odom`/TF с истиной фейка; сценарии s1-s7 перечислены в начале файла. Фейк: `ros2 run go1_highlevel fake_legged_sport --port 8082` (порог шага `--walk-threshold`, `--velocity-frame body|world`, `--pos0/--yaw0` задают сдвинутую систему координат робота, `--stream-to host:port` шлёт HighState без команд). Фейк считает кадры HighCmd валидными только при верных заголовке, длине 129 и CRC; HighState формируется по смещениям `ucl.highState.parseData` (CRC у состояния SDK не проверяет).
