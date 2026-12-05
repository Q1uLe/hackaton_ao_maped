# Образ драйвера боковых камер (`go1-side-camera`)

Один универсальный образ для обоих штатных Nano в корпусе (`192.168.123.14` и `.15`): какая камера и какой
`/dev/video<N>`, задаётся переменными окружения. База: образ организаторов (arm64, Ubuntu 18.04, ROS 2 Humble из
исходников, OpenCV 4.1.1 в `/opt/opencv-4.1.1`, UnitreeCameraSDK в `/opt/UnitreecameraSDK`; его исходники:
<https://github.com/cyberbanana777/unitree-go1-hackathon-images>, папка `extra-humble-jetson-camera`).

Образ собирает пакет `go1_side_camera` (`onsite/ros2_ws/src/go1_side_camera`) с `-DWITH_UNITREE_SDK=ON`, проверяет
через `ldd`, что бинарники скомпонованы только с OpenCV 4.1.x, и стартует через `entrypoint.sh`. Контейнер работает от
root (доступ к `/dev/video*`); entrypoint базового образа (смена пользователя на `ros`) не используется.

## Базовый образ

```bash
docker pull registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0
# локальный registry на площадке (то же самое):
docker pull registry.lab.home.arpa/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0
```
Для сборки с локальным registry: `--build-arg BASE_IMAGE=registry.lab.home.arpa/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0`.

## Путь А: `docker build` (на Nano или на любой arm64-машине)

Контекст сборки: каталог `onsite/` (не эта папка).
```bash
cd onsite
docker build -f docker/camera/Dockerfile -t go1-side-camera:latest .
# локальный registry:
docker build -f docker/camera/Dockerfile -t go1-side-camera:latest \
  --build-arg BASE_IMAGE=registry.lab.home.arpa/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0 .
# публикация в локальный registry (имя команды/версию подставить):
docker tag go1-side-camera:latest registry.lab.home.arpa/<команда>/go1-side-camera:<версия>
docker push registry.lab.home.arpa/<команда>/go1-side-camera:<версия>
```
Сборка самого пакета короткая (минуты); OpenCV 4.1.1 и SDK уже в базе. На x86 образ не собрать (arm64-база).

## Путь Б: сборка прямо на Nano без `docker build` (быстрые итерации, если нет места/времени)

Исходники монтируются в базовый образ организаторов, результат остаётся на хосте:
```bash
onsite/docker/camera/build_in_base_image.sh ~/side_camera_ws        # colcon внутри базового образа
```
Запуск из этой сборки (тот же entrypoint, смонтированный install):
```bash
docker run --rm --network host --ipc host --privileged -v /dev:/dev \
  -v ~/side_camera_ws/install:/opt/side_camera_ws/install:ro \
  -v $PWD/onsite/docker/camera/entrypoint.sh:/usr/local/bin/side_camera_entrypoint.sh:ro \
  -e CAMERA_NAME=camera_left -e DEVICE_NODE=0 -e ROS_DOMAIN_ID=<ID> \
  --entrypoint /usr/local/bin/side_camera_entrypoint.sh \
  registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0 launch
```
Самый быстрый вариант без ROS вообще (только проверить камеру): `tools/build_probe.sh` из пакета (g++ + SDK + OpenCV 4.1.1).

## Запуск

Перед запуском остановить штатные процессы, держащие камеры (`go1_side_camera/tools/free_camera.sh --kill`, см. README пакета).

```bash
# штатный Nano №1 (.14), например камера camera_left на /dev/video0
docker run -d --name side_camera --restart unless-stopped \
  --network host --ipc host --privileged -v /dev:/dev \
  -e CAMERA_NAME=camera_left -e DEVICE_NODE=0 -e ROS_DOMAIN_ID=<ID_от_организаторов> \
  go1-side-camera:latest

# штатный Nano №2 (.15)
docker run -d --name side_camera --restart unless-stopped \
  --network host --ipc host --privileged -v /dev:/dev \
  -e CAMERA_NAME=camera_right -e DEVICE_NODE=0 -e ROS_DOMAIN_ID=<ID_от_организаторов> \
  go1-side-camera:latest

docker logs -f side_camera
```
Соответствие «какой Nano какая камера и какой `DEVICE_NODE`» неизвестно до проверки на роботе: см. пробу ниже и
вписать результат в таблицу в `onsite/README.md`.

Проба камер (контейнер завершится сам; кадры лягут в `/tmp/probe` на хосте):
```bash
docker run --rm --network host --privileged -v /dev:/dev -v /tmp/probe:/tmp/probe go1-side-camera:latest \
  probe --nodes 0,1,2,3,4,5 --out /tmp/probe
```
Проверка потока с головного Nano / стенда:
```bash
docker run --rm --network host -e ROS_DOMAIN_ID=<ID> go1-side-camera:latest \
  check --topic /camera_left/image_raw/compressed --duration 10
```
Режим без камеры (проверка сети и просмотра): `-e SOURCE=test_pattern`.

### Переменные окружения

| Переменная | По умолчанию | Смысл |
| --- | --- | --- |
| `CAMERA_NAME` | `camera_left` | `camera_left` / `camera_right` (топик и frame_id) |
| `DEVICE_NODE` | `0` | `/dev/video<N>` |
| `CONFIG_FILE` | пусто | yaml SDK (смонтировать в контейнер) |
| `EYE`, `SWAP_EYES`, `USE_RECTIFIED` | `left`, `false`, `false` | какая половина стереопары, ректификация |
| `PUBLISH_RATE`, `JPEG_QUALITY`, `SCALE`, `ROTATE`, `FLIP` | см. README пакета | выход |
| `FRAME_WIDTH`, `FRAME_HEIGHT`, `FPS` | `1856`, `800`, `30` | режим камеры |
| `SOURCE` | `sdk` | `sdk` / `test_pattern` |
| `STAMP_SOURCE` | `auto` | `auto` / `sdk` / `ros` |
| `EXTRA_LAUNCH_ARGS` | пусто | любые `имя:=значение` через пробел |
| `ROS_DOMAIN_ID` | не задан (предупреждение) | выдают организаторы |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | |
| `DDS_INTERFACE` | авто | имя интерфейса или IP для CycloneDDS; авто = адрес из `ROBOT_SUBNET_PREFIX` (`192.168.123.`) |
| `DDS_PEERS` | пусто | unicast-пиры через запятую, если multicast-обнаружение не проходит |
| `CYCLONEDDS_URI` | генерируется | если задан, используется как есть |

Команды entrypoint: без аргументов или `launch` запускает драйвер; `probe [аргументы]`; `check [аргументы]`; любая другая
команда выполняется как есть (`bash`).

## Что не проверялось здесь

Образ не собирался (на тестовом x86-ноутбуке нет arm64-базы; по правилам образы там не собираются). Проверены: сам
пакет (сборка и тесты без SDK; проверка ветки SDK на x86 в отчёте), синтаксис entrypoint. Первая сборка на Nano и
сообщения `ldd` в Dockerfile проверяются на месте.
