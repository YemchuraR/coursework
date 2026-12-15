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
scripts/                 setup.sh, start_sim.sh, stop_sim.sh, run_mission.sh, check_system.sh
src/fpv_coursework/      пакет ROS 2 (ament_python)
  config/                YAML-параметри (маршрут, швидкість, допуски, тайм-аути)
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

Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, воркспейс ArduPilot + `ardupilot_gz`
у `~/ardu_ws` (інший шлях: `export ARDU_WS=/шлях` перед запуском скриптів).

## Збирання

```bash
cd <repo>
source /opt/ros/humble/setup.bash && source ~/ardu_ws/install/setup.bash
colcon build --symlink-install
```

## Запуск

```bash
# Термінал 1: симуляція (світ iris_maze, 2D LiDAR, RViz)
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
| `SIM_SOFTWARE_GL` | `1` | Програмний OpenGL для сервера Gazebo. У VirtualBox апаратний рендеринг ламає `gpu_lidar` (усі промені `/scan` = `range_min`). На машині з GPU: `0` |
| `SIM_GUI` | `1` | Вікно Gazebo (апаратний OpenGL, окремий процес) |
| `SIM_RVIZ` | `1` | RViz з конфігурацією `iris_with_lidar.rviz` |

У VirtualBox RTF ≈ 0,3–0,4. Вузли працюють за часом симуляції (`use_sim_time`),
тому тайм-аути й частоти не залежать від RTF.

Параметри місії: `src/fpv_coursework/config/mission_params.yaml`
(після зміни потрібен `colcon build`).

## Перевірка коду

```bash
source scripts/setup.sh
python3 -m pytest src/fpv_coursework/test
```

## Запозичений код

Базові обробники станів польоту (`flight_state.py`, `flight_test_node.py`, `main.py`,
`handlers/`: очікування системи, pre-arm, GUIDED, arm, зліт, зависання, посадка)
взято з прикладу методичних вказівок до лабораторної роботи №2 (FlightState + handlers).
Скрипти `scripts/` адаптовано з лабораторних робіт №2 і №7.

## Ліцензія

Apache-2.0, див. `LICENSE`.
