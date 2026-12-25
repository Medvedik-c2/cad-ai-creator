"""Калибры-пробки внутреннего диаметра Ø15…Ø30 мм (шаг 1 мм) — build123d.

Как пользоваться:
    круглую головку калибра вставить в проверяемое отверстие.
    Входит с лёгким трением и без заметного люфта — внутренний диаметр ≈ номинал.
    Люфт есть — отверстие больше; не входит — меньше.

Конструкция (головка — на примере Ø30, остальное одинаково для всей серии):
    * измерительная головка — круг ровно номинального диаметра D, толщина 2 мм,
      на её лицевой стороне выгравирован номинал (например «30»);
    * ручка-пластина 15 мм с полукруглым концом и отверстием Ø8 под шнурок.

Ручка (15 мм), отверстие (Ø8), длина ручки (62 мм), скругления (R6), толщина (2 мм)
и глубина гравировки (0.8 мм) одинаковые для ВСЕЙ серии. Меняются только диаметр
головки и размер цифр на ней (шрифт 0.5·D, иначе номинал не влезет в головку).
У Ø15 головка равна ширине ручки, стык получается плавным сам собой — вогнутое
скругление R6 там вырождается в ноль и не строится.

Запуск в VS Code: ▷ "Run Python File" (или Ctrl+F5), либо из консоли:
    python bore_gauge.py                # вся серия Ø15…Ø30, шаг 1 мм
    python bore_gauge.py 30             # только Ø30
    python bore_gauge.py 15 20 25       # выбранные диаметры
    python bore_gauge.py 15-30:2        # диапазон с шагом 2 мм
Результат: out/bore_gauge_<D>.step и out/bore_gauge_<D>.stl для каждого диаметра.

ВАЖНО про точность: FDM/фотополимерная печать даёт отклонение ±0.1…0.2 мм.
Под печать можно поджать диаметр параметром FIT_CLEARANCE (например 0.15 мм).
"""

from __future__ import annotations

import colorsys
import math
import re
import sys
from dataclasses import dataclass

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Circle,
    FontStyle,
    GeomType,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    Text,
    extrude,
    fillet,
)
from ocp_vscode import ignore_camera_warnings, show

from cad_export import OUT_DIR, export_part

# Не засорять консоль предупреждением про reset_camera=KEEP
ignore_camera_warnings()

# ── Серия, мм ───────────────────────────────────────────────────────────────
SERIES_FROM = 15.0        # минимальный номинал серии
SERIES_TO = 30.0          # максимальный номинал серии
SERIES_STEP = 1.0         # шаг серии

# ── Параметры детали, мм (одинаковые для всей серии) ────────────────────────
FIT_CLEARANCE = 0.0       # поправка на печать: на столько уменьшить диаметр головки
THICKNESS = 2.0           # толщина пластины

HANDLE_WIDTH = 15.0       # ширина ручки
HANDLE_LENGTH = 62.0      # длина от центра головки до конца ручки
JUNCTION_RADIUS = 6.0     # скругление в месте стыка ручки с головкой
HOLE_RADIUS = 4.0         # отверстие Ø8 под шнурок / подвес
ENGRAVE_DEPTH = 0.8       # глубина гравировки

# Размер шрифта = TEXT_SCALE * диаметр: цифры должны влезать в головку
# (при 0.5 шрифт занимает половину диаметра и остаётся запас до края круга).
TEXT_SCALE = 0.5

# Точность триангуляции STL для измерительной поверхности головки:
# погрешность хорды ~0.002 мм (по умолчанию из cad_export было бы ~0.02 мм)
STL_TOLERANCE = 0.002
STL_ANGULAR_TOLERANCE = 0.05

DISPLAY_GAP = 40.0        # шаг раскладки семейства в окне просмотрщика, мм


@dataclass(frozen=True)
class GaugeSpec:
    """Размеры одного калибра, мм."""

    diameter: float        # номинал (что выгравировано на головке)
    head_radius: float     # радиус измерительной головки
    handle_width: float
    handle_length: float
    junction_radius: float
    hole_radius: float
    text: str              # гравируемая надпись
    text_size: float
    thickness: float
    engrave_depth: float

    @property
    def end_center_x(self) -> float:
        """X центра полукруглого конца ручки (он же центр отверстия)."""
        return self.handle_length - self.handle_width / 2

    @property
    def hole_wall(self) -> float:
        """Минимальная стенка вокруг отверстия, мм."""
        return self.handle_width / 2 - self.hole_radius

    @property
    def has_junction(self) -> bool:
        """Есть ли вогнутый стык ручки с головкой (у Ø15 головка = ширине ручки)."""
        return self.head_radius > self.handle_width / 2 + 1e-6

    @property
    def name(self) -> str:
        """Имя файлов детали без расширения."""
        return f"bore_gauge_{self.diameter:g}"


def gauge_spec(
    diameter: float,
    *,
    thickness: float = THICKNESS,
    fit_clearance: float = FIT_CLEARANCE,
) -> GaugeSpec:
    """Подготовить размеры калибра на номинал ``diameter``."""
    return GaugeSpec(
        diameter=diameter,
        head_radius=(diameter - fit_clearance) / 2,
        handle_width=HANDLE_WIDTH,
        handle_length=HANDLE_LENGTH,
        junction_radius=JUNCTION_RADIUS,
        hole_radius=HOLE_RADIUS,
        text=f"{diameter:g}",
        text_size=TEXT_SCALE * diameter,
        thickness=thickness,
        engrave_depth=ENGRAVE_DEPTH,
    )


def build_gauge(spec: GaugeSpec):
    """Собрать калибр по описанию ``spec`` и вернуть объект build123d."""
    with BuildPart() as part:
        # 1. Контур пластины: круглая головка + ручка (объединение в эскизе)
        with BuildSketch() as outline:
            Circle(spec.head_radius)
            Rectangle(
                spec.handle_length,
                spec.handle_width,
                align=(Align.MIN, Align.CENTER),
                mode=Mode.ADD,
            )
            # вогнутые скругления стыка ручки с головкой
            # (у Ø15 головка по диаметру равна ширине ручки — стык тангенсный,
            #  скругление вырождается в ноль, поэтому пропускаем)
            if spec.has_junction:
                fillet(
                    outline.vertices().filter_by(lambda v: 0 < v.X < spec.end_center_x),
                    radius=spec.junction_radius,
                )
            # полукруглый конец ручки
            fillet(
                outline.vertices().filter_by(lambda v: v.X > spec.end_center_x),
                radius=spec.handle_width / 2,
            )

        # 2. Вытянуть пластину на толщину
        extrude(amount=spec.thickness)

        # 3. Отверстие под шнурок в центре полукруглого конца
        with BuildSketch(Plane.XY.offset(-1.0)):
            with Locations((spec.end_center_x, 0)):
                Circle(spec.hole_radius)
        extrude(amount=spec.thickness + 2.0, mode=Mode.SUBTRACT)

        # 4. Гравировка номинала на лицевой стороне головки (по центру круга)
        with BuildSketch(Plane.XY.offset(spec.thickness)):
            Text(
                spec.text,
                font_size=spec.text_size,
                font_style=FontStyle.BOLD,
                align=(Align.CENTER, Align.CENTER),
            )
        extrude(amount=-spec.engrave_depth, mode=Mode.SUBTRACT)

    return part.part


def validate_gauge(shape, spec: GaugeSpec) -> dict:
    """Проверить ключевую геометрию калибра (при ошибке — исключение).

    Возвращает словарь с фактическими размерами для отчёта.
    """
    if len(shape.solids()) != 1:
        raise AssertionError(
            f"Ø{spec.diameter:g}: должно быть 1 тело, получено {len(shape.solids())}"
        )

    radii = sorted(
        {
            round(face.geom_adaptor().Cylinder().Radius(), 3)
            for face in shape.faces().filter_by(GeomType.CYLINDER)
        }
    )
    if round(spec.head_radius, 3) not in radii:
        raise AssertionError(
            f"Ø{spec.diameter:g}: нет цилиндрической головки R{spec.head_radius:.3f}, "
            f"найдены радиусы {radii}"
        )

    z_engrave = spec.thickness - spec.engrave_depth
    engraving = [
        face
        for face in shape.faces().filter_by(GeomType.PLANE)
        if abs(face.center().Z - z_engrave) < 1e-6
    ]
    if not engraving:
        raise AssertionError(f"Ø{spec.diameter:g}: гравировка не найдена (z={z_engrave:.3f})")

    text_radius = max(
        math.hypot(v.X, v.Y) for face in engraving for v in face.vertices()
    )
    if text_radius > spec.head_radius - 0.5:
        raise AssertionError(
            f"Ø{spec.diameter:g}: надпись не вписывается в головку "
            f"(R{text_radius:.2f} при радиусе головки {spec.head_radius:.2f})"
        )
    if spec.hole_wall < 0.8:
        raise AssertionError(
            f"Ø{spec.diameter:g}: стенка вокруг отверстия {spec.hole_wall:.2f} мм < 0.8 мм"
        )

    return {
        "radii": radii,
        "text_radius": text_radius,
        "volume": shape.volume,
        "size": shape.bounding_box().size,
    }


def series_diameters(
    start: float = SERIES_FROM,
    stop: float = SERIES_TO,
    step: float = SERIES_STEP,
) -> list[float]:
    """Список номиналов от ``start`` до ``stop`` включительно с шагом ``step``."""
    count = int((stop - start) / step + 1e-9) + 1
    return [round(start + index * step, 3) for index in range(count)]


def parse_diameters(args: list[str]) -> list[float]:
    """Разобрать аргументы запуска: ``30``, ``15 20 25``, ``15-30:2``."""
    if not args:
        return series_diameters()

    range_re = re.compile(
        r"^(\d+(?:[.,]\d+)?)\s*-\s*(\d+(?:[.,]\d+)?)(?::(\d+(?:[.,]\d+)?))?$"
    )
    diameters: list[float] = []
    for arg in args:
        match = range_re.match(arg)
        if match:
            start = float(match.group(1).replace(",", "."))
            stop = float(match.group(2).replace(",", "."))
            step = (
                float(match.group(3).replace(",", "."))
                if match.group(3)
                else SERIES_STEP
            )
            diameters.extend(series_diameters(start, stop, step))
        else:
            diameters.append(float(arg.replace(",", ".")))
    return diameters


def series_color(index: int, count: int) -> str:
    """Цвет раскладки: от жёлтого (малые диаметры) к оранжевому (большие)."""
    fraction = index / max(count - 1, 1)
    hue = (48 - 30 * fraction) / 360
    red, green, blue = colorsys.hsv_to_rgb(hue, 0.86, 0.91)
    return f"#{int(red * 255):02x}{int(green * 255):02x}{int(blue * 255):02x}"


if __name__ == "__main__":
    diameters = parse_diameters(sys.argv[1:])
    print("Серия: " + ", ".join(f"Ø{d:g}" for d in diameters))

    gauges = []
    names = []
    for diameter in diameters:
        spec = gauge_spec(diameter)
        gauge = build_gauge(spec)
        metrics = validate_gauge(gauge, spec)
        export_part(
            gauge,
            spec.name,
            stl_tolerance=STL_TOLERANCE,
            stl_angular_tolerance=STL_ANGULAR_TOLERANCE,
        )
        size = metrics["size"]
        print(
            f"  Ø{diameter:<4g} головка R{spec.head_radius:.3f} | "
            f"ручка {spec.handle_width:g} x {spec.handle_length:g} | "
            f"отверстие Ø{2 * spec.hole_radius:g} (стенка {spec.hole_wall:.2f}) | "
            f"гравировка R{metrics['text_radius']:.2f} | "
            f"габарит {size.X:.1f} x {size.Y:.1f} x {size.Z:.1f} | "
            f"{metrics['volume'] / 1000:.2f} cm3"
        )
        gauges.append(gauge)
        names.append(spec.name)

    print(f"Готово: {len(gauges)} калибр(ов) в {OUT_DIR}")

    # Живой просмотр: раскладываем семейство в ряд. Сдвиг — только для показа,
    # экспортированные файлы остаются в своих координатах.
    display = [Pos(0, index * DISPLAY_GAP, 0) * gauge for index, gauge in enumerate(gauges)]
    show(
        *display,
        names=names,
        colors=[series_color(index, len(gauges)) for index in range(len(gauges))],
    )
