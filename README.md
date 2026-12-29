# Робот для следования по линии

Никита Москалев, 11-304, ИТИС КФУ

Робот едет по чёрной линии в Gazebo. Камера смотрит вниз перед колёсами. По смещению линии в кадре робот выбирает направление поворота и снижает скорость на изгибах. На поперечной финишной полосе или при потере линии он останавливается.

[Видео заездов](Демонстрация.mp4) · [Отчёт с результатами](Отчёт.pdf)

## Запуск через Docker

Из корня проекта:

```bash
bash demo.sh wave gap
```

В первом заезде робот проходит S-образную трассу до финиша, во втором останавливается у разрыва. Docker запускает Gazebo без окна. Команда `bash demo.sh` запускает все шесть заездов и сохраняет результаты в `test-results/results.csv`.

## Запуск с окном Gazebo

Для Ubuntu 24.04 с ROS 2 Jazzy:

```bash
sudo apt install python3-colcon-common-extensions python3-numpy ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch line_follower_sim simulation.launch.py headless:=false
```

## Пакеты в `ros2_ws/src`

- `line_follower_description` — модель робота и камера в URDF (xacro).
- `line_follower_control` — настройки и запуск контроллеров `ros2_control`.
- `line_follower` — [обработка кадра и расчёт команды скорости](ros2_ws/src/line_follower/scripts/line_follower.py) для `diff_drive_controller`.
- `line_follower_sim` — мир Gazebo, генератор трасс и [параметры заездов](ros2_ws/src/line_follower_sim/config/cases.json).
