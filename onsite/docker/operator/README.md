# Ноутбук оператора: RViz2 в Docker

На ноутбуке оператора (Ubuntu 24.04, x86_64) ROS не установлен, поэтому RViz2 работает в контейнере, а окно выводится на рабочий стол через X11 (сокет `/tmp/.X11-unix` и cookie из `XAUTHORITY`). `--privileged` не нужен.

## Образ: два варианта

| Вариант | Что это | Когда |
| --- | --- | --- |
| `image` | `go1-operator:latest`, собирается `docker/operator/build.sh` (НЕ на ноутбуке оператора, см. ниже) из `go1-participant:t5-live-costmap-footprint` (+14 МБ: `rviz2`, `compressed_image_transport`, Xvfb) с нашими пакетами внутри | если на системном диске есть ~200 МБ |
| `lite` | без сборки: тот же базовый образ + каталог `overlay` с двумя распакованными .deb (`rviz2` и `compressed_image_transport`, ~150 КБ), наши пакеты собираются из репозитория при каждом старте контейнера в tmpfs (~1 мин) | сейчас: на системном диске места нет |

Скрипты сами выбирают `image`, если образ есть, иначе `lite` (`OPERATOR_MODE=image|lite` выбирает вариант явно). В базовом образе уже есть `rviz_common`, `rviz_default_plugins`, `rviz_ogre_vendor`, `nav2_rviz_plugins` версии 11.2.30, `rviz2` той же версии.

Подготовка `lite` (один раз, нужен интернет, ~150 КБ): `docker/operator/make_overlay.sh` → `$OPERATOR_DATA/overlay`.
**На ноутбуке оператора `docker build` НЕ запускать никогда**: BuildKit распаковывает весь базовый образ (~3 ГБ) в свой кэш, и единственная 11-секундная попытка заполнила системный диск до 0. `Dockerfile` и `build.sh` оставлены как документация для машины, где есть место (≥ 5 ГБ на диске Docker). На этом ноутбуке — только `lite`.
Сборка `image` на другой машине: `docker/operator/build.sh`; перенос на другую машину: `docker save go1-operator:latest | gzip > go1-operator.tar.gz`, там `docker load -i go1-operator.tar.gz`.

`OPERATOR_DATA` по умолчанию `/srv/samvel-work/runs/operator`: там кэш карты для репетиции, маршруты, результаты, overlay.

## Права владельца ноутбука

Репозиторий лежит в `/srv/samvel-work` (раздел NTFS, доступ только у `samvel`). Владельцу (`q1ule`, группы `sudo`, `docker`) проще всего запускать через `sudo`, сохранив переменные дисплея:

```bash
R=/srv/samvel-work/hackaton_ao_maped/onsite
sudo --preserve-env=DISPLAY,XAUTHORITY,ROS_DOMAIN_ID,GO1_LAPTOP_IFACE,GO1_HEAD_IP bash $R/scripts/operator.sh check
```

Если `XAUTHORITY` пустая или RViz2 пишет `could not connect to display`, в терминале рабочего стола (без sudo): `xhost +si:localuser:root`, после работы `xhost -si:localuser:root`.
Запускать в терминале САМОГО рабочего стола (не по ssh): там задан `DISPLAY` (обычно `:0` или `:1`).

## Реальный робот: `scripts/operator.sh`

```bash
export ROS_DOMAIN_ID=<выдали организаторы>
export GO1_LAPTOP_IFACE=<интерфейс с адресом 10.10.N.x>      # ip -br -4 addr
export GO1_HEAD_IP=10.10.<N>.200
scripts/operator.sh check     # проверка переменных, Docker, дисплея (ROS не запускает)
scripts/operator.sh topics    # видим ли топики головного Jetson
scripts/operator.sh rviz      # RViz2 + узел state_marker (текст состояния миссии)
scripts/operator.sh teleop    # клавиатура -> /cmd_vel: w/s вперёд-назад, a/d вбок, q/e поворот, пробел стоп
scripts/operator.sh route [имя.yaml]   # запись точек маршрута в $OPERATOR_DATA/routes/
scripts/operator.sh probe [топик]      # какой словарь ArUco у реальных меток
scripts/operator.sh down
```

Контейнеры идут с `--network host`, CycloneDDS ограничен интерфейсом `$GO1_LAPTOP_IFACE` и unicast-пиром `$GO1_HEAD_IP` (`onsite/config/cyclonedds_laptop.xml`). Другой конфиг RViz2: `RVIZ_CONFIG=/путь/к/файлу.rviz scripts/operator.sh rviz`.

### Что должно быть видно в RViz2 (зачёт, ТЗ 4.2 п.5)

- Fixed Frame `map`, вид сверху, камера следует за `base_link`.
- `Map` — карта (серая); `Scan (filtered)` — красные точки ложатся на стены; `AMCL Particles` — компактное зелёное облако; `AMCL Pose` — стрелка с эллипсом ковариации.
- `Global Costmap`, `Local Costmap` — цветные зоны инфляции; `Footprint` — зелёный контур робота.
- `Global Plan` — голубой путь `/plan`; `Local Plan (DWB)` — жёлтый; `Controller Arc` — только при контроллере RPP.
- `Mission State` — текст над роботом: state, item, unique_ids.
- Слева три панели `camera_left`, `camera_right`, `camera (RealSense)` — `/aruco/debug/<камера>/compressed`.
- Статус каждого display в дереве слева должен быть `Ok` (зелёный). `No map received` / `No messages` — топик не приходит: проверить `scripts/operator.sh topics`, домен, интерфейс.

### Начальная поза и цель

1. Если скан не совпадает со стенами: кнопка `2D Pose Estimate` на панели инструментов, щёлкнуть в точку робота на карте и, не отпуская, протянуть по направлению носа. Облако частиц должно собраться, скан лечь на стены.
2. Под наблюдением судьи: `2D Goal Pose`, щелчок в точку финиша, протянуть по нужному курсу. Цель уходит в `/goal_pose`, её принимает `go1_mission`. ОДИН раз, после начала движения ничего не трогать (разрешены только наблюдение и аварийная остановка).
3. После `DONE` список уникальных ID печатает миссия на Jetson и пишет в `results_dir` (`aruco_ids.json`).

### Запись точек маршрута (тренировка)

`scripts/operator.sh route course1.yaml` и в RViz2 инструмент `Publish Point`: каждый щелчок добавляет пункт `goto` (курс — направление от предыдущей точки). В терминале рекордера: `p`+Enter — текущая поза робота, `s`+Enter — осмотр 360°, `u` — отменить последний, `q` — выход. Файл: `$OPERATOR_DATA/routes/course1.yaml`, скопировать на Jetson в `/data/routes/route.yaml`. Точки не ставить ближе радиуса инфляции к стенам.

## Репетиция без робота: `scripts/operator_rehearsal.sh`

```bash
scripts/operator_rehearsal.sh            # симулятор + Nav2/AMCL + ArUco + миссия, RViz2 на рабочем столе
scripts/operator_rehearsal.sh result     # итоговый список ArUco последнего прохода
scripts/operator_rehearsal.sh down
LAYOUT=scored_c INITIAL="0.6 0.3 0.4" scripts/operator_rehearsal.sh   # другая раскладка; заведомо неверная начальная поза — потренировать 2D Pose Estimate
```

Внутри: 2D-симулятор `go1_fake_sim` (вместо робота и лидара), синтетические камеры, `go1_bringup navigation.launch.py enable_robot:=false` (Nav2, AMCL, ArUco, миссия, маршрут `make_route.py`), bag выключен (`ENABLE_BAG=true` включает). Карта: кэш `$OPERATOR_DATA/map` (если его нет — один проход `run_mapping.sh`, 10–20 мин; `scripts/operator_rehearsal.sh map`). Финиш — восточный конец полигона за центральной комнатой. Изоляция: контейнер стека с `--network none` (есть только loopback), DDS только на `lo` (`cyclonedds_loopback.xml`), RViz2 в том же сетевом пространстве; в Wi-Fi и сеть робота ничего не уходит.

Самопроверка без экрана: `scripts/operator_rehearsal.sh selftest` (Xvfb, цель публикует `mission_rehearsal`, скриншоты в `$OPERATOR_DATA/rehearsal/*.png`, лог RViz2 `rviz.log`).

## Что проверено, а что нет

Проверено (на ноутбуке оператора, 2026-12-05):
- apt dry-run: в базе `go1-participant` не хватает только `rviz2` и `compressed_image_transport` (4,5 МБ загрузки, +13,9 МБ); в `go1-sim:v1.0` нет rviz совсем (+66,5 МБ).
- Оба .deb скачаны и распакованы в `$OPERATOR_DATA/overlay`; версия `rviz2` 11.2.30 совпадает с `rviz_common` базы.
- Синтаксис всех скриптов (`bash -n`).

НЕ проверено (остановлено координатором: системный диск ноутбука заполнен на 100 %):
- сборка образа `go1-operator` (одна попытка упала на `apt-get update` из-за полного диска);
- запуск RViz2 с `go1.rviz` под Xvfb, статусы displays, скриншот;
- `operator_rehearsal.sh` (стек + миссия) и `selftest`;
- `operator.sh` с реальным роботом не запускался и не будет запускаться агентом (только синтаксис).
Только человек у экрана может подтвердить: окно RViz2 открывается на его рабочем столе (X11/cookie), все displays `Ok`, клики 2D Pose Estimate / 2D Goal Pose доходят.
