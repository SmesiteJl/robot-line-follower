# Мобильный робот для следования по линиям

Проектный практикум по робототехнике, КФУ / ИТИС, группа 11-304.
Москалев Никита Олегович.

Робот движется по чёрной линии на белом полу, проходит прямые участки и повороты, останавливается у финишной метки и при потере линии. Проект использует ROS 2 Jazzy, Gazebo Harmonic, ros2_control и пакет `gz_ros2_control`.

## Структура ROS 2 workspace

```
ros2_ws/src/
├── line_follower_description/   # URDF (xacro) робота, камера, ros2_control
│   └── urdf/line_bot.urdf.xacro
├── line_follower_control/       # конфигурация и запуск контроллеров
│   ├── config/controllers.yaml
│   └── launch/controllers.launch.py
├── line_follower_sim/           # мир, трассы, launch и испытания симуляции
│   ├── worlds/track.sdf
│   ├── config/cases.json
│   ├── scripts/track.py
│   ├── scripts/make_track.py
│   ├── scripts/run_tests.py
│   └── launch/simulation.launch.py
└── line_follower/               # управление роботом по линии
    ├── scripts/line_follower.py
    └── config/line_follower.yaml
```

- `line_follower_description` — URDF-модель: `base_link`, два ведущих колеса, задняя опора, камера. Для колёсных суставов описаны интерфейсы `ros2_control` (команда скорости, обратная связь по положению и скорости).
- `line_follower_control` — `joint_state_broadcaster` и `diff_drive_controller` (`wheel_separation: 0.16`, `wheel_radius: 0.032`), а также launch для их запуска.
- `line_follower_sim` — мир Gazebo Harmonic, генератор трасс и скрипт испытаний `run_tests.py`. Launch-файл запускает Gazebo, `robot_state_publisher`, мост ROS 2 ↔ Gazebo, спавн робота, контроллеры и узел следования.
- `line_follower/scripts/line_follower.py` — узел следования по линии. Получает кадры из `/camera`, вычисляет команду и публикует `geometry_msgs/TwistStamped` в `/diff_drive_controller/cmd_vel`. Целевые скорости колёс задаёт `diff_drive_controller` через `ros2_control`.

## Сборка и запуск в ROS 2

Нужен Ubuntu 24.04 с ROS 2 Jazzy и пакетами:

```bash
sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher python3-numpy
```

Сборка и запуск:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch line_follower_sim simulation.launch.py
```

По умолчанию Gazebo запускается без окна (`headless:=true`). Чтобы открыть окно симулятора:

```bash
ros2 launch line_follower_sim simulation.launch.py headless:=false
```

Параметры launch:

- `world` — путь к SDF-миру (по умолчанию `worlds/track.sdf` с S-образной трассой);
- `spawn_y` — начальное смещение робота от оси трассы, м;
- `headless` — `true`/`false`.

Испытания (все сцены из `line_follower_sim/config/cases.json` или только выбранные):

```bash
ros2 run line_follower_sim run_tests.py
ros2 run line_follower_sim run_tests.py wave gap
```

По умолчанию новые данные пишутся в `test-results/` в текущем каталоге: сводка `results.csv`, журналы `.log`, миры `.sdf` и записи заездов `.npz`. Исходные измерения в `results/` остаются без изменений.

## Запуск через Docker

```bash
bash demo.sh          # все шесть испытаний
bash demo.sh wave gap # выбранные испытания
```

`demo.sh` при каждом запуске собирает образ `line-follower:jazzy` из текущей версии проекта. Docker повторно использует слои сборки, если их входные файлы не изменились. В образе собран workspace `/opt/line_follower_ws`, а результаты появляются в `test-results/` в корне репозитория.

## Что показать на защите

Для повторения двух показательных заездов запустите `bash demo.sh wave gap`:

- `wave` — робот проходит S-образную трассу и останавливается у поперечной финишной метки (`finish`).
- `gap` — робот останавливается у разрыва до финиша из-за потери линии (`lost`).

В `Демонстрация.mp4` покажите первые два заезда: «S-образная трасса» и «Разрыв разметки». Видео совмещает кадры камеры робота и вид сверху с визуализацией траектории по одометрии Gazebo. Это не запись окна симулятора. В новых прогонах соответствующие кадры и координаты сохраняются в `test-results/wave.npz` и `test-results/gap.npz`.

## Как устроено управление

1. Камера Gazebo публикует изображение 160×80 через мост в `/camera`.
2. Узел `line_follower` находит тёмные пиксели по зелёному каналу и вычисляет смещение линии в центральной полосе кадра.
3. По смещению `e` рассчитывается кривизна дуги до точки впереди (Pure Pursuit): `κ = 2e / (0.13² + e²)`, скорость `v = 0.28 / (1 + 0.07|κ|)`, угловая скорость `ω = vκ`.
4. Команда публикуется в `/diff_drive_controller/cmd_vel` (`TwistStamped`).
5. `diff_drive_controller` через `ros2_control` задаёт скорости колёсных суставов; `gz_ros2_control/GazeboSimSystem` применяет их в симуляторе.
6. Широкая поперечная метка — финиш; нехватка тёмных пикселей — потеря линии. В обоих случаях робот получает нулевые скорости.
7. `/truth` (одометрия Gazebo) используется только скриптом испытаний для расчёта отклонений и в управлении не участвует.

Параметры алгоритма лежат в `line_follower/config/line_follower.yaml`, трассы испытаний — в `line_follower_sim/config/cases.json`.

## Результаты испытаний

В таблице приведены исходные измерения из `results/results.csv`, а не данные повторного прогона.

| Трасса | Ширина линии, мм | Старт, мм | Время, с | Среднее отклонение, мм | Макс., мм | Потери | Итог |
|---|---:|---:|---:|---:|---:|---:|---|
| S-повороты | 40 | 0 | 11.56 | 1.10 | 2.85 | 0 | Финиш |
| Разрыв | 40 | 0 | 3.92 | 0.00 | 0.00 | 1 | Стоп |
| Прямая | 35 | +65 | 9.56 | 4.26 | 65.0 | 0 | Финиш |
| Прямая | 25 | −65 | 9.56 | 4.50 | 65.0 | 0 | Финиш |
| Перестроение | 45 | −40 | 9.64 | 2.85 | 40.0 | 0 | Финиш |
| S-повороты | 55 | +50 | 11.68 | 3.52 | 50.0 | 0 | Финиш |

Подробные результаты и выводы — в `Отчёт.pdf`, презентация — `Презентация.pptx`.
