# Курсовий проєкт, варіант 31

Система автономного керування БПЛА в Gazebo Sim + ArduPilot SITL + ROS 2 (Humble).

## Індивідуальне завдання

| Параметр | Значення |
|---|---|
| Маршрут | R03: (4,6; 1,4) → (7,0; 0,5) → (8,2; -0,1) → (6,4; -1,4) → (4,6; -0,4) |
| Алгоритм | A: A*, манхеттенська евристика, 4 сусіди, вага 1.0 |
| Безпечний відступ | 0,5 м |
| Гранична швидкість | 0,7 м/с |
| Допуск досягнення точки | 0,20 м |
| Досліджуваний параметр | згладжування маршруту (вимкнене / одна ітерація / до припинення змін) |

## Структура

```
scripts/                 setup.sh, start_sim.sh, stop_sim.sh, run_mission.sh, run_tests.sh,
                         check_system.sh (+ check_sensors.py, тест Т1), obstacle.sh (add/remove),
                         check_route.py (маршрут і перешкода на карті стін зі світу Gazebo),
                         run_experiment.sh (один експериментальний політ)
src/fpv_coursework/      пакет ROS 2 (ament_python)
  config/                YAML-параметри місії, планувальника і SLAM, маршрут R03, конфіг RViz
  launch/                launch-файли
  test/                  flake8 / pep257
  fpv_coursework/
    flight_test_node.py  вузол місії: ROS-інтерфейси, параметри з YAML, виклик сервісів, main
    handlers.py          стани польоту і обробники до зльоту, набору висоти, посадки
    flying.py            стан FLYING: маршрут, реакція на перешкоди, тайм-аути
    grid.py              карта: метри <-> клітинки, відступ, вартості
    astar.py             A* / Weighted A* / Dijkstra (вага евристики)
    smoothing.py         скорочення і згладжування шляху
    planner.py           перевірки старту й цілі, пошук, метрики таблиці 7
    mission.py           маршрут з YAML, точки і похибка, метрики польоту (JSON)
    follower.py          команда швидкості за шляхом
    obstacles.py         перешкода на шляху, критична відстань
tests/                   модульні тести без симулятора
docs/                    світ і старт, експерименти Т2/Т5 (аналіз, таблиця, графіки)
experiments/             results.csv, польоти Т2/Т5 (runs/), журнали Т3 і Т4
```

## Вимоги

Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, `ros-humble-slam-toolbox`, воркспейс ArduPilot + `ardupilot_gz`
у `~/ardu_ws` (інший шлях: `export ARDU_WS=/шлях` перед запуском скриптів).

## Збирання

```bash
cd <repo>
source /opt/ros/humble/setup.bash && source ~/ardu_ws/install/setup.bash
colcon build --symlink-install
```

## Запуск

```bash
# Термінал 1: симуляція (світ iris_maze, 2D LiDAR, SLAM, RViz)
./scripts/start_sim.sh

# Термінал 2: перевірка готовності (тест Т1), коли в SITL з'явиться "EKF3 IMU0 is using GPS"
./scripts/check_system.sh

# Термінал 2: місія
./scripts/run_mission.sh

# Зупинка симуляції
./scripts/stop_sim.sh
```

Опції `start_sim.sh` (змінні середовища):

| Змінна | За замовчуванням | Призначення |
|---|---|---|
| `SIM_GUI` | `1` | Вікно Gazebo (у `iris_maze` камера одразу згори на весь лабіринт) |
| `SIM_RVIZ` | `1` | RViz з `config/coursework.rviz` (карта, LiDAR, модель дрона; вид згори TopDownOrtho, центр на маршруті R03) |
| `SIM_SLAM` | `1` | slam_toolbox: `/map` і `map -> odom` (журнал `~/sim_run/slam.log`) |
| `SIM_SOFTWARE_GL` | `1` у ВМ, `0` інакше | Програмний OpenGL для сервера Gazebo (у VirtualBox апаратний ламає `gpu_lidar`: усі промені `/scan` = `range_min`) |
| `SIM_GUI_SOFTWARE_GL` | `1` у ВМ, `0` інакше | Програмний OpenGL для вікна Gazebo (у VirtualBox апаратний дає чорне вікно) |
| `SIM_RVIZ_SOFTWARE_GL` | `0` | Програмний OpenGL для RViz |

ВМ визначається через `systemd-detect-virt`. У VirtualBox RTF ≈ 0,3–0,45.
Вузли працюють за часом симуляції (`use_sim_time`), тому тайм-аути й частоти не залежать від RTF.

## Світ і точка старту

`iris_maze`, старт (2,0; 4,5) (типово в `start_sim.sh`): з нього всі точки R03
щонайменше 0,70 м від стін, і шлях P1-P5 є на повній карті стін зі світу
(`python3 scripts/check_route.py 2.0 4.5`); зі старту (0; 0) точка P2 у стіні.
Обґрунтування: [docs/world_and_start.md](docs/world_and_start.md).

## Картографування

- LiDAR: 2D, 640 променів, 0,08–10 м, 10 Гц, кадр `base_scan`.
- SLAM: `slam_toolbox` (online async), параметри `config/slam_params.yaml`,
  карта `nav_msgs/OccupancyGrid` на `/map`, 0,05 м/клітинка.
- Дерево TF: `map -> odom` (slam_toolbox) `-> base_link` (Gazebo OdometryPublisher,
  точна поза симулятора) `-> base_scan` (robot_state_publisher).
- `fpv_coursework/grid.py`: перетворення метри <-> клітинки (формули 5-6 методички)
  і сітка планування (роздування перешкод на безпечний відступ, вартості клітинок).

Параметри місії: `src/fpv_coursework/config/mission_params.yaml`
(після зміни потрібен `colcon build`).

## Планування маршруту

- Маршрут: `config/route_r03.yaml`, зміщення (dx; dy) від фактичного старту,
  абсолютна точка (x0 - dx; y0 - dy).
- Алгоритм задається в `mission_params.yaml` (`planner.*`, NFR-2, NFR-8):
  варіант 31 - A* (`neighbors: 4`, `heuristic: manhattan`, `heuristic_weight: 1.0`).
  Заміна алгоритму вагою евристики: > 1 - Weighted A*, 0 - Dijkstra. Інші значення
  `neighbors` / `heuristic` - зрозуміла помилка при старті (`check_planner`).
- Карта: перешкоди роздуваються на `safety_margin` (0,5 м), невідомі клітинки
  прохідні з вартістю `unknown_cost`; карта розширюється до старту й усіх точок.
  Старт у зоні відступу (зупинка біля перешкоди): клітинки зони поруч прохідні з
  вартістю 100, тож A* спершу виходить із неї найкоротшим шляхом.
- Згладжування (`smoothing`): `none` | `one_pass` | `until_stable` -
  ітеративне видалення вершин з перевіркою, що відрізок не зачіпає заблокованих
  клітинок (суперпокриття, включно з кутами) і не довший у невідомих клітинках,
  ніж ділянка, яку він замінює. За одну ітерацію дві сусідні вершини не видаляються.
- Метрики (таблиця 7): довжина, повороти, переходи по горизонталі/вертикалі і
  діагоналі (з 4 сусідами - 0), розгорнуті клітинки, час планування, мс (журнал і JSON).
- Перевірка маршруту без симуляції за картою стін зі світу:
  `python3 scripts/check_route.py 2.0 4.5`.

Теми для RViz: `/planned_path` (nav_msgs/Path), `/route_markers` (S і P1-P5).

## Виконання маршруту (етап 8)

`./scripts/run_mission.sh`: зліт -> P1 ... P5 -> посадка.

- `mission.py`: поточна точка, фіксація похибки (формула 8), перемикання, метрики.
- `follower.py`: ціль - точка на лінії шляху за `lookahead_distance` (0,3 м)
  попереду від проєкції дрона, не далі за наступну вершину (кут не зрізається);
  швидкість v = `speed_gain` x відстань до точки вздовж шляху, не більше
  `max_speed` (0,7 м/с); сповільнення перед поворотами; допуск `waypoint_tolerance` (0,20 м).
- `flying.py`: план (A* за `/map`) -> рух -> нульова команда й утримання
  `waypoint_hold_time` -> фіксація -> наступна точка; перепланування кожні `replan_period`.
- Безпечна посадка з `Mission aborted: <причина>` (FR-12, п. 8.5): немає позиції
  (`position_timeout`), LiDAR (`scan_timeout`), шляху (`no_path_timeout`), точку не
  досягнуто за `segment_timeout`, маршрут довший за `mission_timeout`, тайм-аут зльоту.
  Відмова сервісу або неочікуване роззброєння - стан ERROR.
- Запис польоту для експериментів: `results_file:=шлях.json` (`mission.py`).

## Нова перешкода (етап 9)

```bash
./scripts/obstacle.sh add X Y [R=0.3] [назва=obstacle]   # циліндр у Gazebo
./scripts/obstacle.sh remove [назва=obstacle]
python3 scripts/check_route.py 2.0 4.5 --obstacle X Y [R]  # чи лишається прохід
```

Реакція (п. 8.4 методички) на кожному такті керування (10 Гц):

1. Перешкода на шляху: точки поточного скану LiDAR і зайняті клітинки карти
   ближче `blocking_distance` (0,30 м) до ще не пройденої частини шляху в межах
   `blockage_lookahead` (5 м). Відстань менша за безпечний відступ 0,5 м, тому
   стіни, повз які шлях законно проходить, не спрацьовують. FR-10: промінь LiDAR
   у секторі ±30° навколо напрямку руху ближче `critical_distance` (0,40 м).
2. Нульова горизонтальна швидкість, очікування `blocked_wait_time`.
3. Старий шлях скасовано; новий - від поточної позиції за картою і поточним
   сканом (перешкода, якої ще немає на карті SLAM, теж ураховується).
4. Новий шлях перевіряється тим самим детектором.
5. Рух продовжується.
6. Немає коректного шляху `blocked_timeout` (15 с) - посадка,
   `Mission aborted: no valid path ... after blockage`.

У журналі: `Blocked: ...`, `Route rebuilt after blockage, stopped X s`, а після
маршруту - `Route completed in X s: 5/5 waypoints, max error ..., N plans, N blockages,
..., min LiDAR distance X m at (x; y) on the way to Pn` (де був мінімум LiDAR).

## Експерименти (Т2, Т5)

```bash
./scripts/run_experiment.sh until_stable T5_until_stable_4   # один політ, свіжа симуляція
```

Метрики польоту - `experiments/runs/НАЗВА.json`. Зведення 9 польотів Т2/Т5
(`experiments/results.csv`, таблиця в `docs/experiments.md`, графіки в `docs/`) зроблено скриптами
аналізу, які прибрано при спрощенні коду 2026-12-17 (є в історії git, коміт `fd866eb`).

Результати і аналіз: [docs/experiments.md](docs/experiments.md).

Ілюстрації для пояснювальної записки (схеми, карти, знімки польоту, тести):
[docs/figures/README.md](docs/figures/README.md).

## Тести

```bash
./scripts/run_tests.sh
```

Модульні тести `tests/` з покриттям коду + flake8/pep257 пакета. На кожен модуль -
коректний, граничний і помилковий сценарій. `test_node.py` запускає справжній вузол
rclpy без симулятора (фіктивні час, поза, сервіси ArduPilot і LiDAR) і потребує
оточення ROS та зібраного пакета (`run_tests.sh` підключає), решта - лише numpy.
Залежності: `python3-pytest`, `python3-pytest-cov`, `numpy`.

## Запозичений код

Базові обробники станів польоту (`flight_test_node.py` з `main`, `handlers.py` зі
станами `FlightState`: очікування системи, pre-arm, GUIDED, arm, зліт, зависання, посадка)
взято з прикладу методичних вказівок до лабораторної роботи №2 (FlightState + handlers).
Змінено: обробники без власного стану - функції, виклик сервісів - спільний `request`,
стани з `flight_state.py` перенесено в `handlers.py`.
Скрипти запуску створено на основі наявних скриптів налаштованого середовища (віртуальна машина з Gazebo, ArduPilot SITL і ROS 2) і перероблено під курсовий проєкт.

## Ліцензія

Apache-2.0, див. `LICENSE`.
