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
                         check_system.sh (+ check_scan.py, check_tf.py)
src/fpv_coursework/      пакет ROS 2 (ament_python)
  config/                YAML-параметри місії і SLAM, конфіг RViz
  launch/                launch-файли
  test/                  flake8 / pep257
  fpv_coursework/
    handlers/            обробники станів польоту (з лаби 2)
    mission/ planning/ mapping/ follower/ safety/ telemetry/
tests/                   модульні тести без симулятора
docs/                    пояснювальна записка, схеми
experiments/             сценарії T1–T5 і результати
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
| `SIM_GUI` | `1` | Вікно Gazebo |
| `SIM_RVIZ` | `1` | RViz з `config/coursework.rviz` (карта, LiDAR, модель дрона) |
| `SIM_SLAM` | `1` | slam_toolbox: `/map` і `map -> odom` (журнал `~/sim_run/slam.log`) |
| `SIM_SOFTWARE_GL` | `1` у ВМ, `0` інакше | Програмний OpenGL для сервера Gazebo (у VirtualBox апаратний ламає `gpu_lidar`: усі промені `/scan` = `range_min`) |
| `SIM_GUI_SOFTWARE_GL` | `1` у ВМ, `0` інакше | Програмний OpenGL для вікна Gazebo (у VirtualBox апаратний дає чорне вікно) |
| `SIM_RVIZ_SOFTWARE_GL` | `0` | Програмний OpenGL для RViz |

ВМ визначається через `systemd-detect-virt`. У VirtualBox RTF ≈ 0,3–0,45.
Вузли працюють за часом симуляції (`use_sim_time`), тому тайм-аути й частоти не залежать від RTF.

## Картографування

- LiDAR: 2D, 640 променів, 0,08–10 м, 10 Гц, кадр `base_scan`.
- SLAM: `slam_toolbox` (online async), параметри `config/slam_params.yaml`,
  карта `nav_msgs/OccupancyGrid` на `/map`, 0,05 м/клітинка.
- Дерево TF: `map -> odom` (slam_toolbox) `-> base_link` (Gazebo OdometryPublisher,
  точна поза симулятора) `-> base_scan` (robot_state_publisher).
- `fpv_coursework/mapping/`: перетворення метри <-> клітинки (формули 5-6 методички)
  і роздування перешкод на безпечний відступ.

Параметри місії: `src/fpv_coursework/config/mission_params.yaml`
(після зміни потрібен `colcon build`).

## Тести

```bash
./scripts/run_tests.sh
```

Модульні тести `tests/` (без симулятора і без ROS) з покриттям коду + flake8/pep257 пакета.
Залежності: `python3-pytest`, `python3-pytest-cov`, `numpy`.

## Запозичений код

Базові обробники станів польоту (`flight_state.py`, `flight_test_node.py`, `main.py`,
`handlers/`: очікування системи, pre-arm, GUIDED, arm, зліт, зависання, посадка)
взято з прикладу методичних вказівок до лабораторної роботи №2 (FlightState + handlers).
Скрипти `scripts/` адаптовано з лабораторних робіт №2 і №7.

## Ліцензія

Apache-2.0, див. `LICENSE`.
