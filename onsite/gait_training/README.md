# gait_training: проверка RL-походки по сценарию Задания №1 и дообучение residual

Пакет без ROS. Использует без изменений проверенную цепочку заочного этапа из `participant/t3`:
`WalkingPolicy` (замороженная Walk These Ways + residual), `SafetyBlock` (пределы суставов, не более 5° за тик 10 мс,
проверка 655 пар самоколлизий) и headless-модель `Plant` (закон PD публичного Lowlevel, физика MuJoCo 3.3.7).
Каталог `participant/` не меняется, код импортируется оттуда.

| Файл | Что делает |
| --- | --- |
| `common.py` | Вариации условий (`Domain`): коэффициенты PD, груз на корпусе со смещением центра масс, трение, сила моторов, демпфирование суставов, задержка команды, шум датчиков, толчки, режим регулятора курса. `Runner`: политика 50 Гц → задержка → Safety Block 100 Гц → физика. `RuntimeController`: зеркало логики рантайма робота `onsite/gait` (STAND ↔ WALK, `CommandShaper` с плавным нарастанием команды и регулятором курса по IMU, шаг на месте при нулевой команде, переход в стойку), импортирует `go1_gait.shaping` и `go1_gait.config` только для чтения. |
| `scenario_eval.py` | Сценарий Задания №1: прямая 3 м (ω = 0) → стоп → разворот 180° (оператор отпускает команду, когда рыскание IMU достигло 180°) → стоп → дуга R = v/ω до уровня линии старта → стоп и проверка стойки. JSON + таблица Markdown. |
| `train_onsite.py` | PPO-дообучение residual под распределение команд очного этапа с рандомизацией. Сам останавливается по времени, пишет чекпойнты. |
| `select_checkpoints.py` | Отбор чекпойнта на отдельных сидах (5100+), не пересекающихся с сидами отчёта (7100+). |
| `make_evidence.py` | Графики, CSV и `RESULTS.md` для судей. |
| `team_checks.py` | Проверки варианта команды (`participant/t3`, `OnsiteWalkingPolicy` + компенсация поворота) **их же стендом** `tools/onsite_course.py`: `candidates` (мои residual против их варианта на их сидах) и `robustness` (коэффициенты PD, груз до 3 кг, задержка, низкие скорости). |
| `repro_team_compare.py` | Запуск `tools.onsite_compare` команды без изменений под Python 3.10 (подставляет `hashlib.file_digest`). |
| `finalize.sh`, `post_train_host.sh` | Устарели: цепочка для собственного дообучения, которое остановлено (у команды уже есть дообученный вариант). Оставлены для воспроизводимости. |
| `configs/onsite_finetune.json` | Конфигурация дообучения (PPO, команды, рандомизация, награда). |
| `evidence/` | Материалы для судей (README на русском). |

## Запуск (на удалённом ноутбуке, в контейнере)

Проверки варианта команды (нужны только MuJoCo и numpy из образа):

```bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd /repo/participant/t3      # повтор их сравнения (код participant/ не меняется)
python3 /repo/onsite/gait_training/repro_team_compare.py --candidate weights/onsite_robust_residual.npz \
  --turn-residual weights/residual.npz --seed-base 722000 --workers 3 --output /runs/team/repro_722000.json
cd /repo/onsite/gait_training
python3 team_checks.py candidates --workers 3 --residual mine_v2=/runs/train_v2/final.npz --out /runs/team/candidates.json
python3 team_checks.py robustness --workers 3 --seeds 6 --out /runs/team/robustness.json
```

Собственное дообучение (остановлено, оставлено как перекрёстная проверка):

Зависимости обучения (torch CPU, stable-baselines3 2.7.0, gymnasium 1.2.0, matplotlib) поставлены в
`~/work/runs/gait_training/pydeps{,2}` и подключаются через `PYTHONPATH`. Для оценки нужны только MuJoCo и numpy из образа.

```bash
# оценка: исходная WTW против residual заочного этапа и нового residual
cd /repo/onsite/gait_training
python3 scenario_eval.py --policies wtw=none residual_8h=orig residual_onsite=/runs/train_v1/best_selected.npz \
  --suite full --seeds 3 --first-seed 7100 --workers 3 --out /runs/eval/report.json

# обучение (3 CPU, остановка по времени)
PYTHONPATH=/runs/pydeps2:/runs/pydeps:/repo/participant/t3 python3 train_onsite.py --out /runs/train_v1 --hours 2.85
touch /runs/train_v1/STOP          # досрочная остановка
python3 train_onsite.py --out /runs/train_v1 --resume   # продолжение после сбоя, срок сохраняется

# всё итоговое одной командой
bash finalize.sh /runs/train_v1 3 3
```

Параметры `scenario_eval.py`: `--suite quick|select|full`, `--conditions`, `--profiles slow mid fast`, `--seeds`,
`--first-seed`, `--workers`. Политика задаётся как `имя=путь[@режим_курса][%масштаб_residual]`, путь `none`
(только WTW) или `orig` (`participant/t3/weights/residual.npz`); например `r=orig@turns`, `r=/runs/x.npz%0.2`.
Режим курса по умолчанию `track`. Оценка идёт через зеркало рантайма (`RuntimeController`); файл
`evidence/baseline_direct_plant.*` получен более ранней версией в прямом контуре t3 (нулевая команда = стойка).

Полная цепочка рантайма проверяется тестом агента `gait`: `onsite/gait/tests/scenario.py` (нужен FreeDog wheel,
поставлен в `~/work/runs/gait_training/pydeps_fd` вместе с `crcmod`), запускается из `finalize.sh`.
Для неё нужно 3 CPU: с 1 CPU рантайм не успевает (stand up failed).

Профили команд оператора: slow (0,3 м/с; 0,3 рад/с; дуга 0,3/0,10, R = 3,0 м), mid (0,45; 0,45; 0,45/0,13, R = 3,46 м),
fast (0,6; 0,6; 0,6/0,17, R = 3,53 м). Направление разворота и дуги чередуется по чётности сида.

Метрики эпизода: падение; максимум |бокового отклонения| на прямой (коридор 0,8 м, полуширина корпуса 0,14 м, допуск
0,26 м); ошибка угла разворота и смещение центра; радиус дуги по аппроксимации окружности; устойчивость финальной
стойки; RMS и пики крена/тангажа; колебание высоты; скорость изменения действий; ошибки отслеживания vx и wz.
`points_proxy` (до 15) — наша оценка объективных элементов (7 + 3 + 3 + 2), это не официальный балл.

## Что проверить на реальном роботе

- Коэффициенты PD. В этой модели MuJoCo (демпфирование суставов 2 Н·м·с/рад, сухое трение 0,2) при Kp = 20, Kd = 0,5
  исходная WTW почти не идёт, хотя на реальном Go1 её запускают именно так. Модель недостоверна для низких коэффициентов,
  поэтому подбор Kp/Kd на роботе обязателен (см. рекомендации в `evidence/README.md`).
- Реальная масса и положение навесного оборудования (в модели 0..2 кг, центр масс +0..0,15 м вперёд, +0,04..0,10 м вверх).
- Задержка от политики до мотора (в модели 0..20 мс) и знак/дрейф рыскания IMU.
- Переход в стойку при нулевой команде (`STAND`, Kp = 40, Kd = 2) после ходьбы.
