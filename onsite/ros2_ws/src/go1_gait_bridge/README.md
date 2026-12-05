# go1_gait_bridge

ROS 2-мост для RL-походки `go1_gait` (каталог `onsite/gait`). Сам мост к роботу не обращается: он пересылает `/cmd_vel` в UDP-порт команд рантайма и публикует его телеметрию. Вся безопасность (ограничения, таймауты, E-STOP, `send_safe`) находится в рантайме.

## Что делает

| Интерфейс | Тип | Описание |
| --- | --- | --- |
| `/cmd_vel` (вход) | `geometry_msgs/Twist` | `linear.x`, `linear.y`, `angular.z` → JSON `{"vx","vy","wz"}` на `127.0.0.1:9870`. Повтор 20 Гц, пока `/cmd_vel` свежий (0,5 с). Потом мост молчит, и рантайм сам останавливает робота по своему таймауту. |
| `/joint_states` | `sensor_msgs/JointState` | 12 суставов FR, FL, RR, RL × hip/thigh/calf: `q`, `dq`, `tauEst` |
| `/imu/data` | `sensor_msgs/Imu` | кватернион, гироскоп, акселерометр IMU корпуса, `frame_id=base_link` |
| `~/state` | `std_msgs/String` (JSON) | состояние автомата, ошибки, команда, R, крен/тангаж |
| `~/stand_up`, `~/sit_down`, `~/estop`, `~/reset` | `std_srvs/Trigger` | запросы режима в рантайм |

Одометрия в этом режиме не публикуется (вне объёма).

## Запуск

```bash
# рантайм + мост, без движения (только чтение телеметрии)
ros2 launch go1_gait_bridge gait.launch.py
# с разрешением движения и своими коэффициентами
ros2 launch go1_gait_bridge gait.launch.py enable_motion:=true runtime_args:="--kp 20 --kd 0.5"
ros2 launch go1_gait_bridge gait.launch.py enable_motion:=true runtime_args:="--policy onsite --kp 45 --kd 1.0"
ros2 service call /gait_bridge/stand_up std_srvs/srv/Trigger
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}}"
ros2 service call /gait_bridge/estop std_srvs/srv/Trigger
```

Аргументы launch: `gait_dir` (каталог `onsite/gait`, по умолчанию `$GO1_GAIT_DIR` или `/repo/onsite/gait`), `config` (JSON рантайма, по умолчанию `<gait_dir>/config/robot.json`), `enable_motion` (`false`), `start_runtime` (`true`; `false` — только мост к уже запущенному рантайму), `runtime_port` (9870), `runtime_args` (любые флаги `go1_gait.run`, например `--policy pretrained|t3|onsite`, см. README `onsite/gait`), `use_sim_time`.

Параметры ноды: `runtime_host`, `runtime_port`, `bind_port`, `cmd_vel_topic`, `cmd_vel_timeout`, `cmd_rate_hz`, `joint_states_topic`, `imu_topic`, `imu_frame_id`.

## Проверка на роботе

- Одновременно с мостом можно держать `python3 -m go1_gait.teleop`, но команды смешиваются (побеждает последняя). Во время зачёта используйте один источник.
- Ковариации IMU условные; рыскание IMU интегрируется и дрейфует.
- Тест: `python3 -m pytest test/` после `colcon build` и `source install/setup.bash`.
