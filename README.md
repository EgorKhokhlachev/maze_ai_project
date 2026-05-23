# Maze AI Project

ROS2(Jazzy) проект для навигации робота в случайно сгенерированном лабиринте с использованием YOLO-детекции и алгоритма A*.

## Текущее состояние

Робот выидит обьект, но с движением есть проблема. Все это происзодит в заранее известном лабиринте

## Описание

Робот должен:
1. Исследовать лабиринт с помощью wall-follower
2. Найти КРАСНЫЙ шар (игнорируя зелёные)
3. Подъехать к нему
4. Найти выход из лабиринта и покинуть его

## Архитектура

- **vision_node** — YOLO + HSV-детекция красных или зеленых шаров с камеры
- **mapping_planner_node** — построение карты по /scan и A* планировщик
- **mission_node** — конечный автомат миссии (EXPLORE → APPROACH_RED → BACKUP → NAVIGATE_EXIT → DONE)

## Сборка

```bash
cd ~/ros2_ws
colcon build --packages-select maze_ai_project --symlink-install
source install/setup.bash
```

## Запуск

```bash
ros2 launch maze_ai_project fixed_maze.launch.py
# или
ros2 launch maze_ai_project random_maze.launch.py
```

## Зависимости

- ROS 2 Jazzy
- Gazebo Sim 8.x (gz-sim)
- Python 3, OpenCV, NumPy
- ultralytics (YOLO)

## Топики

| Топик | Тип | Назначение |
|---|---|---|
| `/camera` | sensor_msgs/Image | Изображение с камеры |
| `/scan` | sensor_msgs/LaserScan | LiDAR |
| `/odom` | nav_msgs/Odometry | Одометрия |
| `/cmd_vel` | geometry_msgs/Twist | Команды движения |
| `/vision/red_detected` | std_msgs/Bool | Красный шар в кадре |
| `/vision/red_area_norm` | std_msgs/Float32 | Доля красных пикселей |
| `/mission/debug` | std_msgs/String | Диагностика миссии |
| `/planner/status` | std_msgs/String | Статус планировщика |
