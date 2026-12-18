# Ілюстрації для пояснювальної записки

Перелік за розділом 12 методички (обов'язково: структурна схема, схема обміну
між вузлами ROS 2, стани місії, карта й маршрут, знімки ключових етапів польоту,
таблиця результатів). Готові файли — у `docs/figures/` (схеми, карти, вивід тестів)
і `docs/screenshots/` (знімки з живого польоту).

## Перелік

| № | Ілюстрація | Файл | Розділ записки | Стан |
|---|---|---|---|---|
| 1 | Структурна схема системи (записка - повна `figures/01_structure_full.png`, слайд - спрощена `figures/01_structure.png`) | `figures/01_structure_full.png` | 9 | готово |
| 2 | Схема обміну між вузлами ROS 2 (теми, сервіси), компактна для A4 | `figures/02_ros_graph.png` | 9 | готово |
| 2б | Повна схема обміну ROS 2 (з /relay, /robot_state_publisher, /tf_static, /clock) | `figures/02_ros_graph_full.png` (за `ros2 node info`, `ros_introspection/`) | додаток | готово |
| 2а | rqt_graph живої системи | `screenshots/rqt_graph.png` | 9 | **зняти** (сценарій, крок 4) |
| 3 | Діаграма станів місії | `figures/03_states.png` | 9–10 | готово |
| 4 | Алгоритм реакції на перешкоду (стан FLYING) | `figures/04_obstacle_reaction.png` | 10 | готово |
| 5 | Дерево TF | `figures/05_tf_tree.png` (схема), `figures/frames.pdf` і `05_tf_frames_view.png` (`view_frames`) | 9 | готово |
| 6 | Карта, маршрут S, P1–P5, план і траєкторія Т2 | `figures/06_map_route.png` | 10–11 | готово |
| 7 | Перешкода: шлях до і після перебудови (Т3, Т4) | `figures/07_obstacle_replan.png` | 10, 12 | готово (розрахунок) |
| 7а | Те саме в RViz під час польоту | `screenshots/05_blocked_rviz.png`, `06_rebuilt_rviz.png` | 12 | готово (автоматично) |
| 8 | Ключові етапи польоту, RViz | `screenshots/02…10_*_rviz.png` | 12 | готово (автоматично) |
| 8а | Ключові етапи польоту, Gazebo | `screenshots/g01…g05_*.png` | 11–12 | **зняти** (сценарій, кроки 2–3) |
| 9 | Т5: графіки показників | `../t5_smoothing.png`, `../t5_reference.png` | 12 | готово (раніше) |
| 10 | Т5: траєкторії трьох режимів | `figures/08_t5_trajectories.png` | 12 | готово |
| 11 | Результати тестів і покриття (93 %, 22 + 2 тести) | `figures/09_tests_coverage.png`, `tests_output.txt`, `tests_list.txt` | 15 (додаток) | готово |
| 12 | Т1: перевірка готовності | `figures/10_t1_check_system.png`, `t1_check_system.txt` | 11–12 | готово |
| 13 | Журнал польоту (Blocked, Route rebuilt, Mission completed) | `screenshots/flight_log.txt`; знімок термінала `screenshots/term_mission_log.png` | 12 | текст готово, знімок **зняти** (крок 3) |

Підписи до рисунків — у записці (на самих рисунках назв немає).
Примітки для підписів:

- Рис. 6: на початку траєкторія Т2 відхиляється до (1,6; 3,9) — перший шлях до P1
  будується за неповною картою SLAM через невідомі клітинки; після виявлення стіни —
  перебудова (1 блокування в кожному польоті, `docs/experiments.md`).
- Рис. 7 — розрахунок планувальником вузла на еталонній карті стін
  (`scripts/check_route.py`), а не запис польоту; у польоті шлях будується за
  картою SLAM і сканом.

## Знімки з живого польоту (зроблено автоматично, 2026-12-18)

Повтор Т4: симуляція `start_sim.sh`, місія `run_mission.sh`, перешкода
`obstacle.sh add -1.8 7.5 0.3 obstacle_t4`, коли дрон був біля (0,39; 6,02).
Результат: 5/5 точок, макс. похибка 0,121 м, 3 блокування (стіна біля (−0,93; 3,03)
за неповною картою, перешкода двічі), маршрут 47,3 с, `Mission completed successfully`
(`screenshots/flight_log.txt`). Знімки RViz (`xwd`, вікно 1200×800, ракурс конфігу):

| Файл | Момент |
|---|---|
| `02_takeoff_rviz.png` | висоту набрано (`Target altitude reached`) |
| `03_path_P1_rviz.png` | перший шлях до P1 |
| `04_obstacle_added_rviz.png` | ~2 с після появи перешкоди |
| `05_blocked_rviz.png` | `Blocked: obstacle on path` — зупинка |
| `06_rebuilt_rviz.png` | `Route rebuilt after blockage` — обхід вище перешкоди |
| `07_P1_reached_rviz.png`, `08_P3_reached_rviz.png` | точки P1, P3 |
| `09_route_completed_rviz.png`, `10_landed_rviz.png` | маршрут пройдено, посадка |

Журнал записується у файл з буферизацією, тому знімки можуть відставати від події
на 1–3 с. Знімки Gazebo автоматично непридатні (камеру треба навести вручну), тож їх
і rqt_graph — за сценарієм нижче.

## Сценарій ручних знімків

Знімок вікна в GNOME (Wayland): клацнути у вікно, **Alt+Print Screen** — файл з'явиться
в `~/Pictures/Screenshots/` (або `~/Зображення/Знімки екрана/`); перейменувати і
перенести в `docs/screenshots/`. Терміналів три, усі з кореня репозиторію.

### Крок 1. Запуск і підготовка вікон

| Термінал | Команда | Що зробити |
|---|---|---|
| T1 | `./scripts/start_sim.sh` | дочекатися в журналі `EKF3 IMU0 is using GPS` (~2 хв) |
| — | вікно Gazebo | розгорнути на весь екран; ⋮ (праворуч угорі) → знайти плагін **View Angle** → кнопка виду зверху; колесом наблизити так, щоб лабіринт від x = −7 до 3 займав кадр |
| — | вікно RViz (за бажання переробити автоматичні знімки) | Panels → Views → Type: **TopDownOrtho**; зняти позначку Odometry (стрілки захаращують кадр) |
| T2 | `./scripts/check_system.sh` | має закінчитися `Т1: система готова` |

**Знімок `g01_world_start.png`** — Gazebo, вигляд зверху, дрон у S (2,0; 4,5), до старту місії.

### Крок 2. Місія з динамічною перешкодою (Т4)

| Термінал | Команда | Коли знімати | Файл |
|---|---|---|---|
| T2 | `./scripts/run_mission.sh` | після `Target altitude reached` (дрон на 2 м) | `g02_takeoff.png` (Gazebo; можна вид збоку) |
| T3 | `./scripts/obstacle.sh add -1.8 7.5 0.3 obstacle_t4` | запустити, коли в T2 позиція `-> P1: position` біля (0,3; 6,0) — дрон летить угору-ліворуч до коридору y ≈ 7,5 (≈ 15–20 с після `Path to P1`) | — |
| — | — | одразу після `Blocked: obstacle on path` у T2 (дрон завис перед червоним циліндром) | `g03_obstacle_added.png` (Gazebo), `r03_blocked.png` (RViz, якщо переробляєте) |
| — | — | 2–5 с після `Route rebuilt after blockage` (дрон обходить циліндр згори, y ≈ 8,3) | `g04_bypass.png` (Gazebo), `r04_rebuilt.png` (RViz) |
| — | — | після `Route completed` | `r05_route_done.png` (RViz: повна карта і останній шлях) |
| — | — | після `Mission completed successfully` | `g05_landed.png` (Gazebo, дрон на землі біля P5) |

### Крок 3. Журнал

Одразу після `Mission completed successfully`: прокрутити T2 так, щоб були видні
`Blocked: ...`, `Route rebuilt ...`, `P5 done ...`, `Route completed in ...`,
`Mission completed successfully` → **`term_mission_log.png`** (вікно термінала).

### Крок 4. rqt_graph (поки симуляція ще працює)

Запустити місію ще раз (T2: `./scripts/run_mission.sh`) і, поки дрон летить:

| Термінал | Команда | Що зробити | Файл |
|---|---|---|---|
| T3 | `rqt_graph` | розгорнути вікно; вгорі **Nodes/Topics (all)**; зняти позначки Hide: Debug, Leaf topics; натиснути оновлення (🔄) | `rqt_graph.png` |

Після цього: T3 `./scripts/obstacle.sh remove obstacle_t4`, T1 Ctrl+C або `./scripts/stop_sim.sh`.

### Крок 5 (необов'язково). Статична перешкода Т3

T1: `./scripts/start_sim.sh`; після готовності T3: `./scripts/obstacle.sh add 0.8 5.9 0.3 obstacle_t3`;
T2: `./scripts/run_mission.sh`. Знімки: `g06_t3_static.png` (Gazebo, до зльоту, циліндр
між S і стіною), `r06_t3_path.png` (RViz після `Route rebuilt`; за розрахунком, рис. 7, обхід іде через y ≈ 4,7 і x ≈ −0,35).
