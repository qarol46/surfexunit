#!/bin/bash

# Сохранение карты этажа для многоэтажного стека.
# Раскладывает файлы в структуру, которую ждёт
# rtabmap_localization_floor.launch.py:
#   maps/floors/floor_<N>/floor_<N>_map.pgm   (2D карта)
#   maps/floors/floor_<N>/floor_<N>_map.yaml  (метаданные)
#   maps/floors/floor_<N>/floor_<N>.db        (база rtabmap)

MAP_ROOT="/home/kirill/ros2_ws/src/surfexunit/src/asump_localization/maps/floors"
DEFAULT_DB_PATH="$HOME/.ros/rtabmap.db"

# Проверка аргументов
if [ $# -eq 0 ]; then
    echo "Ошибка: не указан номер этажа"
    echo "Использование: $0 <номер_этажа> [путь_к_rtabmap.db]"
    echo "Пример: $0 1"
    echo "        $0 2 ~/maps/my_floor2.db"
    exit 1
fi

FLOOR_NUM=$1
DB_PATH=${2:-$DEFAULT_DB_PATH}
FLOOR_ID="floor_${FLOOR_NUM}"
FLOOR_DIR="${MAP_ROOT}/${FLOOR_ID}"
MAP_2D_PATH="${FLOOR_DIR}/${FLOOR_ID}_map"
DB_OUT="${FLOOR_DIR}/${FLOOR_ID}.db"

if [ ! -d "$FLOOR_DIR" ]; then
    echo "Создание директории: $FLOOR_DIR"
    mkdir -p "$FLOOR_DIR"
fi

# Проверка, существуют ли уже файлы этого этажа
if [ -f "${MAP_2D_PATH}.pgm" ] || [ -f "$DB_OUT" ]; then
    echo "Предупреждение: файлы этажа '${FLOOR_ID}' уже существуют."
    read -p "Перезаписать? (y/n): " -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        echo "Сохранение отменено."
        exit 1
    fi
fi

echo "========================================="
echo "Сохранение этажа: ${FLOOR_ID} -> ${FLOOR_DIR}"
echo "========================================="

# ---------------------------------------------------------
# ШАГ 1: Сохранение 2D карты (Occupancy Grid для Nav2/pose_initializer)
# ---------------------------------------------------------
echo "[1/2] Сохранение 2D карты (PGM + YAML)..."
ros2 run nav2_map_server map_saver_cli \
    -f "$MAP_2D_PATH" \
    --ros-args \
    -p save_map_timeout:=10.0 \
    -p free_thresh:=0.25 \
    -p occupied_thresh:=0.65

if [ $? -ne 0 ]; then
    echo "✗ Ошибка при сохранении 2D карты."
    echo "Убедитесь, что RTAB-Map запущен и публикует топик /map."
    exit 1
fi
echo "✓ 2D карта успешно сохранена."

# ---------------------------------------------------------
# ШАГ 2: Копирование базы rtabmap
# ---------------------------------------------------------
echo "[2/2] Копирование базы rtabmap: ${DB_PATH} -> ${DB_OUT}"
if [ ! -f "$DB_PATH" ]; then
    echo "✗ База не найдена: ${DB_PATH}"
    echo "Передай путь вторым аргументом: $0 ${FLOOR_NUM} /path/to/rtabmap.db"
    exit 1
fi

# rtabmap сбрасывает память в БД при корректном завершении; копирование
# базы работающего маппинга может дать обрезанную карту.
if ros2 node list 2>/dev/null | grep -q "^/rtabmap$"; then
    echo "⚠ ВНИМАНИЕ: нода /rtabmap ещё работает. Лучше сначала остановить"
    echo "  маппинг (Ctrl+C в лаунче) — иначе последние данные могут не"
    echo "  попасть в БД. Продолжить копирование? (y/n)"
    read -p "" -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        echo "Копирование БД пропущено (2D карта уже сохранена)."
        exit 0
    fi
fi

cp "$DB_PATH" "$DB_OUT"
if [ $? -ne 0 ]; then
    echo "✗ Ошибка при копировании базы."
    exit 1
fi
echo "✓ База скопирована."

echo "========================================="
echo "Готово! Файлы этажа ${FLOOR_ID}:"
echo "  - ${FLOOR_ID}_map.pgm  (2D карта для навигации)"
echo "  - ${FLOOR_ID}_map.yaml (метаданные 2D карты)"
echo "  - ${FLOOR_ID}.db       (база rtabmap для локализации)"
echo "После добавления нового этажа пересобери пакет:"
echo "  colcon build --symlink-install --packages-select asump_localization"
echo "========================================="
