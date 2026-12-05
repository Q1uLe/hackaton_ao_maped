# go1_side_camera: драйвер боковых камер Go1 (ROS 2, C++)

Собственный драйвер штатных боковых камер Unitree на основе официального
[UnitreecameraSDK](https://github.com/unitreerobotics/UnitreecameraSDK). Работает на штатных
Jetson Nano в корпусе (`192.168.123.14` и `.15`), публикует **сжатое** видео в сеть робота.

| Топик | Тип | QoS |
| --- | --- | --- |
| `/<camera_name>/image_raw/compressed` | `sensor_msgs/CompressedImage`, `format: jpeg`, `frame_id = camera_name` | best effort, volatile, depth 2 |
| `/<camera_name>/camera_info` (если `publish_camera_info:=true`) | `sensor_msgs/CameraInfo` (приближение по FOV) | то же |

`camera_name` = `camera_left` или `camera_right` (имена из `ARCHITECTURE.md`). Метка времени кадра:
время съёмки из SDK, если оно совпадает с системными часами (отличие не больше `max_stamp_skew`,
0,5 с), иначе системное время в момент получения кадра (предупреждение в логе).

Важное про OpenCV: SDK собрано под **OpenCV 4.1.1**, поэтому в пакете нет `cv_bridge`; JPEG кодируется
напрямую `cv::imencode`. CMake при сборке с SDK требует именно 4.1.1 (`/opt/opencv-4.1.1` в образе
организаторов) и отказывается собираться с другим.

## Что внутри

- `side_camera_node`: узел. Один поток захвата -> (опционально уменьшение/поворот/отражение) -> JPEG -> публикация.
  Если камера не открывается или пропадает, узел пишет в лог вероятные причины и повторяет попытку с нарастающей
  паузой (1, 2, 4, 8, 10, 10... с).
- `probe_camera`: проба `/dev/video0..5` через SDK, сохраняет по одному кадру на диск (см. ниже). Каждый номер пробуется
  в отдельном дочернем процессе с таймаутом: падение или зависание SDK не убьёт утилиту.
- `scripts/check_stream.py`: проверка потока (приём, декодирование, ArUco, частота, задержка, CPU узла).
- `scripts/view_stream.py`: простое окно просмотра (нужны дисплей и `cv2`).
- `tools/free_camera.sh`: показать/остановить штатные процессы, держащие камеры (запускается на хосте Nano).
- `source:=test_pattern`: синтетические кадры (ArUco `DICT_4X4_50` id `test_marker_id` + 16-битный счётчик кадров)
  через тот же путь кодирования и публикации, без SDK и без камеры.

## Сборка

Без SDK (x86, разработка, только `test_pattern`):
```bash
colcon build --packages-select go1_side_camera --cmake-args -DWITH_UNITREE_SDK=OFF
```
С SDK (в образе организаторов на Nano; пути по умолчанию совпадают с образом):
```bash
colcon build --packages-select go1_side_camera --cmake-args \
  -DWITH_UNITREE_SDK=ON -DUNITREE_CAMERA_SDK_DIR=/opt/UnitreecameraSDK -DOPENCV_PREFIX=/opt/opencv-4.1.1
```
Сборка Docker-образа и запуск на Nano: [`onsite/docker/camera/README.md`](../../../docker/camera/README.md).

## Запуск

```bash
# настоящая камера (на штатном Nano, в контейнере); device_node определить пробой, см. ниже
ros2 launch go1_side_camera side_camera.launch.py camera_name:=camera_left device_node:=0

# без камеры
ros2 launch go1_side_camera side_camera.launch.py source:=test_pattern camera_name:=camera_right
```

### Параметры (launch-аргументы; полный список со значениями по умолчанию: `config/side_camera_defaults.yaml`)

| Параметр | По умолчанию | Смысл |
| --- | --- | --- |
| `camera_name` | `camera_left` | `camera_left`/`camera_right`: имя топика и `frame_id` |
| `source` | `sdk` (без SDK в сборке: `test_pattern`) | `sdk` или `test_pattern` |
| `device_node` | `0` | номер `/dev/video<N>` этой камеры на этом Nano |
| `config_file` | пусто | yaml конфигурации SDK (`stereo_camera_config.yaml`); тогда размер/частоту задаёт он |
| `frame_width`, `frame_height`, `fps` | `1856`, `800`, `30` | сырой кадр (обе половины стереопары рядом; допустим и 928x400) |
| `eye` | `left` | `left` / `right` / `stereo`: какую половину публиковать |
| `swap_eyes` | `false` | поменять смысл left/right, если на месте окажется наоборот |
| `use_rectified` | `false` | брать ректифицированный кадр SDK (`getRectStereoFrame`) вместо сырого |
| `rect_width/height`, `auto_flip_rect` | `0`, `0`, `true` | размер ректификации (0 = как в примере SDK: w/4 x h/2); поворот на 180 градусов как в примерах SDK |
| `publish_rate` | `15.0` | Гц публикации (0 = каждый кадр); лишние кадры отбрасываются до кодирования |
| `jpeg_quality` | `80` | 1..100 |
| `scale` | `1.0` | уменьшение (0, 1], `INTER_AREA` |
| `rotate`, `flip` | `0`, `none` | поворот 0/90/180/270 по часовой; `none`/`horizontal`/`vertical`/`both` |
| `stamp_source` | `auto` | `auto` / `sdk` / `ros` |
| `preflight_fork` | `true` | перед открытием камеры пробует открыть её в дочернем процессе: SDK может упасть (segfault) вместо `isOpened()==false`, а узел должен пережить это и повторить попытку |
| `qos_depth` | `2` | глубина очереди |
| `retry_min_s`, `retry_max_s`, `frame_timeout_s` | `1`, `10`, `3` | повторное открытие камеры |
| `publish_camera_info`, `hfov_deg` | `false`, `90` | приближённый `camera_info` (калибровка SDK не читается) |

Размер кадра на выходе при значениях по умолчанию: 928x800, около 40-100 КБ на кадр, то есть примерно 1 МБ/с на камеру.

## Штатные процессы Unitree держат камеры занятыми

На штатных Nano (`unitree@192.168.123.14` / `.15`, пароль в заметке организаторов) при загрузке стартуют
программы Unitree (скрипты в `~/Unitree/autostart`), которые сами открывают камеры через SDK:
`point_cloud_node`, `mqttControlNode`, `live_human_pose`, а также `rosnode` (список из заметок про
референсный драйвер `ngmor/unitree_camera`, `kill_camera_processes.sh`; **точные имена и раскладку autostart на
вашем роботе нужно проверить**). Пока они работают, SDK не откроет камеру (или откроет, но без кадров).

```bash
# на хосте Nano (не в контейнере)
bash tools/free_camera.sh                    # (скопировать файл на хост Nano) покажет, кто держит /dev/video*, и список процессов/autostart
bash tools/free_camera.sh --kill             # остановит процессы (SIGTERM, затем SIGKILL)
sudo fuser -v /dev/video*                    # то же вручную
ps aux | grep -Ei 'point_cloud|mqttControl|live_human|rosnode|unitree' | grep -v grep
```
Что нужно знать:
- После перезагрузки процессы вернутся. Чтобы они не стартовали, нужно отключить соответствующие записи в
  `~/Unitree/autostart/*` (например, переименовать каталог в `<имя>.off`; **сначала записать, что меняли**, и
  не трогать то, что нужно роботу для ходьбы: RasPi `192.168.123.161` и MCU не трогаем вообще).
- Останавливать только процессы на body Nano, использующие камеры. Останов `point_cloud_node` и
  `live_human_pose` не влияет на `Legged_sport`/ходьбу.
- Запасной вариант: организаторы предоставляют резервный драйвер камер (по ТЗ п. 6 это исключение).

## Какая камера на каком Nano: проба (сделать первым делом на роботе)

Заранее неизвестно, на каком Nano какая боковая камера и какой у неё номер `/dev/video<N>`.

```bash
# в контейнере образа (см. docker/camera/README.md), штатные процессы уже остановлены
docker run --rm --network host --privileged -v /dev:/dev -v /tmp/probe:/tmp/probe go1-side-camera:latest \
    probe --nodes 0,1,2,3,4,5 --out /tmp/probe
# или без ROS из исходников: tools/build_probe.sh && /tmp/probe_camera --nodes 0,1,2,3 --out /tmp/probe
```
Утилита печатает список `/dev/video*`, затем для каждого номера: открылась ли камера, `pos_number`, серийный номер,
размер кадра, и сохраняет `dev<N>_raw.jpg` (кадр целиком), `dev<N>_leftEye.jpg`, `dev<N>_rightEye.jpg`. Посмотрите
картинки (scp на ноутбук) и решите: какая это сторона робота (`camera_left`/`camera_right`), какая половина
(`eye`) лучше, нужен ли поворот (`rotate`). Если сегфолт: почти наверняка не тот OpenCV. Если «NO FRAME»: камеру
держит штатный процесс.

Названия `left`/`right` у SDK: в примере `example_getRawFrame.cc` «левый» глаз это ПРАВАЯ половина сырого кадра.
Мы следуем SDK; если картинка окажется зеркальной относительно ожидаемого, включите `swap_eyes:=true`.

## Чек-лист первого запуска на body Nano

1. `ssh unitree@192.168.123.14`; `docker --version` (есть ли Docker на штатном Nano? Если нет, см. запасной путь
   ниже); `df -h` (место под образ, он большой), `date` (часы; сравнить с головным Nano, `chronyc tracking`/`timedatectl`).
2. Загрузить образ из локального registry (`docker pull registry.lab.home.arpa/...`) или собрать на месте
   (`docker/camera/README.md`).
3. Остановить штатные процессы: `tools/free_camera.sh --kill`.
4. `probe`: найти камеру и `device_node`, определить сторону. Записать результат в таблицу в `onsite/README.md`.
5. Запуск драйвера (команда `docker run`) с `CAMERA_NAME`, `DEVICE_NODE`, `ROS_DOMAIN_ID`.
6. На головном Nano: `ros2 topic list | grep camera`, `ros2 topic hz /camera_left/image_raw/compressed`
   (ожидается >= 10 Гц), `ros2 run go1_side_camera check_stream.py --topic ... --duration 10`.
7. Загрузка CPU Nano (`top`): драйвер при 15 Гц и 928x800 должен занимать меньше одного ядра; если больше, уменьшить
   `publish_rate`, `scale`, `jpeg_quality`.
8. Запись в bag: `ros2 bag record /camera_left/image_raw/compressed /camera_right/image_raw/compressed`
   (QoS best effort; рекордер должен подписываться совместимо, `--qos-profile-overrides-path` при необходимости).

## Как судьям показать поток

```bash
ros2 topic list | grep camera
ros2 topic hz /camera_left/image_raw/compressed      # ожидается >= 10 Гц
ros2 topic bw /camera_left/image_raw/compressed
ros2 topic echo --no-arr /camera_left/image_raw/compressed   # заголовок, format: jpeg
ros2 run go1_side_camera check_stream.py --topic /camera_right/image_raw/compressed --duration 10
ros2 run go1_side_camera view_stream.py /camera_left/image_raw/compressed       # окно (нужен дисплей)
ros2 run rqt_image_view rqt_image_view   # нужен пакет compressed_image_transport на стороне просмотра
```
Ноутбук оператора видит только то, что публикует головной Nano (VLAN команды), поэтому для RViz2 потоки ретранслирует
`go1_aruco` (`/aruco/debug/<camera>/compressed`, ARCHITECTURE.md п. 2 и 5).

## Что проверено, а что нет

Проверено на x86 (контейнер `onsite-camera`, Ubuntu 22.04, ROS 2 Humble, OpenCV 4.5.4): сборка без SDK, 12 unit-тестов
(кодирование JPEG, ROI, преобразования, выбор метки времени, тестовый кадр), `source:=test_pattern` end to end
(ArUco id 7 распознаётся `cv2.aruco` в 100% кадров, частота 15,0 Гц, QoS best effort/depth 2), чистое завершение по SIGTERM.

Ветка SDK проверена на x86 без камеры: SDK-репозиторий + его amd64-библиотеки + OpenCV 4.1.1, собранный из исходников
(`tools/build_opencv411_x86.sh`, только для разработки): пакет собирается строгим путём CMake (`find_package(OpenCV 4.1.1 EXACT)`,
`ldd` показывает только `libopencv_core.so.4.1`), `probe_camera` и `side_camera_node source:=sdk` запускаются и честно
сообщают «Cannot detect any unitree camera», узел повторяет попытки с нарастающей паузой. С OpenCV 4.5.4 (`-DALLOW_ANY_OPENCV=ON`)
то же собирается и линкуется, но SDK падает с segfault при открытии устройства: это подтверждает заметку организаторов про
OpenCV 4.1.1, а `preflight_fork` (проба открытия в дочернем процессе) не даёт такому падению убить узел.

**Не проверено (только на роботе):** открытие настоящей камеры (`UnitreeCamera(int)`), порядок половин стереопары,
сборка и компоновка с SDK под arm64 в образе организаторов, реальная частота/CPU на Nano, поведение при отсутствии
камеры (не вызывает ли конструктор SDK `exit()`; если да, процесс завершится и его должен перезапустить Docker
`--restart unless-stopped`), согласованность часов трёх Nano, Docker на штатном Nano.

Что смотреть на роботе первым делом: (1) `probe`, (2) `ros2 topic hz`, (3) картинка (`check_stream.py --save`),
(4) `top` на Nano, (5) в логе узла строка `published ... Hz (grabbed ... Hz), encode ... ms`.
