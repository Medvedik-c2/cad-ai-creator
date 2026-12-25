"""Параметрический кронштейн на build123d — пример живого просмотра в OCP CAD Viewer.

Как запускать в VS Code:
    открыть этот файл и нажать ▷ "Run Python File" (или Ctrl+F5).
    Справа откроется интерактивное 3D-окно: вращение мышью, масштаб колесом,
    экспорт STEP/STL кнопками в окне. Поменяли параметры -> снова запустили ->
    картинка обновилась.

Расположение файлов:
    out/example_bracket.step — для обмена с другими CAD
    out/example_bracket.stl  — для 3D-печати
"""

from __future__ import annotations

from build123d import (
    Axis,
    BuildPart,
    BuildSketch,
    Circle,
    Locations,
    Mode,
    Plane,
    RectangleRounded,
    extrude,
    fillet,
)
from ocp_vscode import ignore_camera_warnings, show

from cad_export import export_part

# Не засорять консоль предупреждением про reset_camera=KEEP
ignore_camera_warnings()

# ── Параметры детали, мм ────────────────────────────────────────────────────
LENGTH = 90.0          # габарит плиты по X
WIDTH = 60.0           # габарит плиты по Y
THICKNESS = 6.0        # толщина плиты
CORNER_RADIUS = 12.0   # скругление углов плиты

BOSS_RADIUS = 15.0     # внешний радиус центральной втулки
BORE_RADIUS = 9.0      # радиус отверстия втулки
BOSS_HEIGHT = 20.0     # высота втулки над плитой

HOLE_RADIUS = 4.5      # радиус крепёжных отверстий
HOLE_EDGE_OFFSET = 12.0  # отступ центров отверстий от краёв плиты

FILLET_RADIUS = 1.5    # скругление верхней кромки втулки
PART_NAME = "example_bracket"


def build_bracket():
    """Собрать деталь из параметров выше и вернуть её как build123d-объект."""
    with BuildPart() as part:
        # 1. Плита со скруглёнными углами
        with BuildSketch():
            RectangleRounded(LENGTH, WIDTH, CORNER_RADIUS)
        extrude(amount=THICKNESS)

        # 2. Втулка по центру плиты
        with BuildSketch(Plane.XY.offset(THICKNESS)):
            Circle(BOSS_RADIUS)
        extrude(amount=BOSS_HEIGHT)

        # 3. Сквозное отверстие втулки (эскиз чуть ниже плиты, чтобы вырез был чистым)
        with BuildSketch(Plane.XY.offset(-1.0)):
            Circle(BORE_RADIUS)
        extrude(amount=THICKNESS + BOSS_HEIGHT + 2.0, mode=Mode.SUBTRACT)

        # 4. Крепёжные отверстия по четырём углам
        hx = LENGTH / 2 - HOLE_EDGE_OFFSET
        hy = WIDTH / 2 - HOLE_EDGE_OFFSET
        with BuildSketch(Plane.XY.offset(-1.0)):
            with Locations((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)):
                Circle(HOLE_RADIUS)
        extrude(amount=THICKNESS + 2.0, mode=Mode.SUBTRACT)

        # 5. Скругление верхней кромки втулки
        fillet(part.edges().group_by(Axis.Z)[-1], radius=FILLET_RADIUS)

    return part.part


if __name__ == "__main__":
    bracket = build_bracket()

    # Экспорт для печати и обмена (в папку out/)
    export_part(bracket, PART_NAME)

    size = bracket.bounding_box().size
    print(f"Габарит: {size.X:.1f} x {size.Y:.1f} x {size.Z:.1f} mm")
    print(f"Объём:   {bracket.volume / 1000:.1f} cm3")

    # Живой просмотр: окно OCP CAD Viewer обновится автоматически
    show(bracket, names=[PART_NAME], colors=["#e8b024"])
