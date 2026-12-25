"""Общий соединитель для отверстия Ø8 в ручке калибров — ось-винт и гайка-барашек.

Ручка у всей серии одинаковая: отверстие Ø8 (R4) и толщина пластины 2 мм.
Поэтому крепёж нужен один на все 16 калибров: ось, на которую калибры
надеваются веером (как щупы), и гайка-барашек, которая фиксирует пакет резьбой.

Размеры (мм):
    * гладкая часть оси: Ø(2·(4 − 0.3)) = Ø7.4 — зазор 0.3 мм по радиусу в отверстии Ø8;
    * длина гладкой части: стопа 16 × 2 = 32 мм + 0.5 мм — зазор по общей длине
      (пакет не зажимается намертво, калибры свободно проворачиваются на оси,
       а гайка упирается в уступ оси и не даёт пакету соскочить);
    * резьба М6×1 длиной 6 мм: наружная на оси, внутренняя в гайке
      (в гайке +0.2 мм по радиусу);
    * головка оси Ø14 × 3 с шестигранником 5 мм под ключ;
    * гайка-барашек Ø18 × 7 — колпачок: восемь выемок под пальцы, резьба глухая
      на 6 мм, сверху крышка 1 мм (торец оси целиком прячется в гайке).

Запуск: python gauge_connector.py              — разобранный вид (ось и гайка)
        python gauge_connector.py --assembly   — сборка: ось, 16 калибров, гайка
Результат: out/gauge_connector_pin.step|.stl и out/gauge_connector_nut.step|.stl
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass

from build123d import (
    Align,
    Cylinder,
    GeomType,
    Helix,
    Plane,
    Polygon,
    Pos,
    RegularPolygon,
    Rot,
    SweepFrame,
    Transition,
    Vector,
    extrude,
    sweep,
)
from ocp_vscode import ignore_camera_warnings, show

from bore_gauge import (
    HOLE_RADIUS,
    THICKNESS,
    build_gauge,
    gauge_spec,
    series_color,
    series_diameters,
)
from cad_export import OUT_DIR, export_part

# Не засорять консоль предупреждением про reset_camera=KEEP
ignore_camera_warnings()

# ── Зазоры, мм ──────────────────────────────────────────────────────────────
RADIAL_CLEARANCE = 0.3     # зазор по радиусу между осью и отверстием Ø8
LENGTH_CLEARANCE = 0.5     # зазор по общей длине стопы калибров
THREAD_CLEARANCE = 0.2     # радиальный зазор в резьбе (гайка чуть свободнее оси)

# ── Резьба (метрическая, профиль 60°) ───────────────────────────────────────
THREAD_DIAMETER = 6.0      # М6
THREAD_PITCH = 1.0         # шаг 1 мм
THREAD_LENGTH = 6.0        # длина резьбовой части оси (гайка — колпачок, резьба в ней глухая)
THREAD_DEPTH_FACTOR = 0.6134   # глубина профиля ISO: h = 0.6134 · шаг

# ── Головка оси, мм ─────────────────────────────────────────────────────────
HEAD_DIAMETER = 14.0
HEAD_HEIGHT = 3.0
SOCKET_AF = 5.0            # шестигранник «под ключ», мм
SOCKET_DEPTH = 1.8

# ── Гайка-барашек (колпачок), мм ─────────────────────────────────────────────
NUT_DIAMETER = 18.0
NUT_HEIGHT = 7.0
NUT_CAP_THICKNESS = 1.0    # глухая крышка над резьбой (колпачок)
NUT_GRIPS = 8              # количество выемок под пальцы
NUT_GRIP_RADIUS = 2.5
NUT_GRIP_DEPTH = 1.0

# ── Прочее ──────────────────────────────────────────────────────────────────
STACK_PLATES = len(series_diameters())   # на ось надевается вся серия — 16 калибров
STL_TOLERANCE = 0.005      # для резьбы нужен более мелкий шаг триангуляции
STL_ANGULAR_TOLERANCE = 0.1
DISPLAY_FAN = 60.0         # разворот веера калибров в окне просмотрщика, градусы
EXPLODED_GAP = 8.0         # зазор между осью и гайкой в разобранном виде, мм


@dataclass(frozen=True)
class ConnectorSpec:
    """Размеры соединителя, мм."""

    plates: int            # сколько калибров надето на ось
    hole_radius: float     # радиус отверстия в ручке
    thickness: float       # толщина пластины калибра
    radial_clearance: float
    length_clearance: float
    thread_diameter: float
    thread_pitch: float
    thread_length: float
    thread_clearance: float
    head_diameter: float
    head_height: float
    socket_af: float
    socket_depth: float
    nut_diameter: float
    nut_height: float
    nut_cap_thickness: float
    nut_grips: int
    nut_grip_radius: float
    nut_grip_depth: float

    @property
    def stack_length(self) -> float:
        """Толщина стопы калибров на оси, мм."""
        return self.plates * self.thickness

    @property
    def shank_radius(self) -> float:
        """Радиус гладкой части оси, мм (отверстие минус зазор по радиусу)."""
        return self.hole_radius - self.radial_clearance

    @property
    def shank_length(self) -> float:
        """Длина гладкой части оси: стопа плюс зазор по общей длине, мм."""
        return self.stack_length + self.length_clearance

    @property
    def thread_radius(self) -> float:
        """Наружный радиус резьбы оси, мм."""
        return self.thread_diameter / 2

    @property
    def thread_root_radius(self) -> float:
        """Радиус впадин резьбы оси, мм."""
        return self.thread_radius - THREAD_DEPTH_FACTOR * self.thread_pitch

    @property
    def socket_radius(self) -> float:
        """Радиус описанной окружности шестигранного гнезда, мм."""
        return self.socket_af / 2 / math.cos(math.radians(30))

    @property
    def total_length(self) -> float:
        """Полная длина оси от головки до торца резьбы, мм."""
        return self.head_height + self.shank_length + self.thread_length

    @property
    def nut_thread_depth(self) -> float:
        """Глубина глухой резьбы в гайке-колпачке, мм (высота минус крышка)."""
        return self.nut_height - self.nut_cap_thickness

    @property
    def pin_name(self) -> str:
        return "gauge_connector_pin"

    @property
    def nut_name(self) -> str:
        return "gauge_connector_nut"


def connector_spec(plates: int = STACK_PLATES) -> ConnectorSpec:
    """Подготовить размеры соединителя под ``plates`` калибров на оси."""
    return ConnectorSpec(
        plates=plates,
        hole_radius=HOLE_RADIUS,
        thickness=THICKNESS,
        radial_clearance=RADIAL_CLEARANCE,
        length_clearance=LENGTH_CLEARANCE,
        thread_diameter=THREAD_DIAMETER,
        thread_pitch=THREAD_PITCH,
        thread_length=THREAD_LENGTH,
        thread_clearance=THREAD_CLEARANCE,
        head_diameter=HEAD_DIAMETER,
        head_height=HEAD_HEIGHT,
        socket_af=SOCKET_AF,
        socket_depth=SOCKET_DEPTH,
        nut_diameter=NUT_DIAMETER,
        nut_height=NUT_HEIGHT,
        nut_cap_thickness=NUT_CAP_THICKNESS,
        nut_grips=NUT_GRIPS,
        nut_grip_radius=NUT_GRIP_RADIUS,
        nut_grip_depth=NUT_GRIP_DEPTH,
    )


def _thread_groove(r_min: float, r_max: float, pitch: float, length: float):
    """Тело-«метчик»: треугольник 60° вдоль винтовой линии (ось Z, z = 0…length).

    Профиль ведётся в системе Френе (``SweepFrame.FRENET``): только в ней он
    остаётся «радиальным» вдоль спирали. В режиме CORRECTED профиль уводит и
    резьба выходит глубже расчётной (проверено: 0.88 мм вместо 0.61 мм).

    Метчик делается ровно по длине резьбы и не выходит за торцы тела: если он
    торчит наружу, булево вычитание в Open CASCADE молча возвращает пустое тело.
    """
    r_mid = (r_min + r_max) / 2
    helix = Helix(pitch, length, r_mid, direction=(0, 0, 1))
    start, tangent = helix @ 0, helix % 0
    plane = Plane(
        origin=start,
        x_dir=Vector(start.X, start.Y, 0).normalized(),
        z_dir=tangent,
    )
    outer = r_max + 0.1                       # на 0.1 мм наружу, чтобы не касаться в ноль
    half_width = (outer - r_min) * math.tan(math.radians(30))
    profile = plane * Polygon(
        (r_min - r_mid, 0),
        (outer - r_mid, half_width),
        (outer - r_mid, -half_width),
        align=None,
    )
    return sweep(
        profile.faces()[0],
        path=helix,
        frame=SweepFrame.FRENET,
        transition=Transition.TRANSFORMED,
    )


def _threaded_blank(
    diameter: float,
    pitch: float,
    length: float,
    radial_clearance: float = 0.0,
):
    """Резьбовая часть по оси Z от 0 до ``length``, мм.

    Наружная резьба (ось) — с нулевым зазором, внутренняя (гайка) — та же
    резьба, сдвинутая наружу на ``radial_clearance``.
    """
    r_maj = diameter / 2 + radial_clearance
    r_min = r_maj - THREAD_DEPTH_FACTOR * pitch
    blank = Cylinder(
        r_maj,
        length,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    return blank - _thread_groove(r_min, r_maj, pitch, length)


def build_pin(spec: ConnectorSpec):
    """Ось-винт: головка Ø14 с шестигранником, гладкая часть Ø7.4 и резьба М6."""
    head = Pos(0, 0, -spec.head_height) * Cylinder(
        spec.head_diameter / 2,
        spec.head_height,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    shank = Cylinder(
        spec.shank_radius,
        spec.shank_length,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    socket = Pos(0, 0, -spec.head_height) * extrude(
        RegularPolygon(spec.socket_radius, 6),
        amount=spec.socket_depth,
    )
    # заготовка под резьбу — цилиндр Ø6, канавка режется в самом конце
    blank = Pos(0, 0, spec.shank_length) * Cylinder(
        spec.thread_radius,
        spec.thread_length,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    body = head + shank - socket + blank
    groove = Pos(0, 0, spec.shank_length) * _thread_groove(
        spec.thread_root_radius,
        spec.thread_radius,
        spec.thread_pitch,
        spec.thread_length,
    )
    return body - groove


def build_nut(spec: ConnectorSpec):
    """Гайка-барашек Ø18 × 7 — колпачок: 8 выемок под пальцы и глухая резьба М6.

    Резьба в гайке глухая: ``_threaded_blank`` вычитается только на глубину
    ``nut_thread_depth`` (высота минус крышка), поэтому сверху остаётся сплошная
    крышка-колпачок, а торец оси прячется внутри гайки.
    """
    radius = spec.nut_diameter / 2
    body = Cylinder(
        radius,
        spec.nut_height,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    # выемки под пальцы по кругу
    centre = radius + spec.nut_grip_radius - spec.nut_grip_depth
    for index in range(spec.nut_grips):
        angle = 2 * math.pi * index / spec.nut_grips
        body -= Pos(centre * math.cos(angle), centre * math.sin(angle)) * Cylinder(
            spec.nut_grip_radius,
            spec.nut_height,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
    return body - _threaded_blank(
        spec.thread_diameter,
        spec.thread_pitch,
        spec.nut_thread_depth,
        spec.thread_clearance,
    )


def _thread_radii(shape, z_min: float = 0.0, samples: int = 32) -> tuple[float, float]:
    """Минимальный и максимальный радиусы винтовой поверхности резьбы, мм.

    Меряем по кромкам винтовых граней: впадина и выступ резьбы — это как раз
    кромки. Триангуляция граней не подходит дважды: ``position_at`` на обрезанной
    B-сплайновой грани даёт точки вне контура, а ``face.tessellate()`` оставляет
    в детали частичную сетку, после чего ``export_stl()`` выгружает рваный STL
    (проверено: 4333 ребра кратности 1 вместо замкнутой сетки).

    ``z_min`` отсекает заходную часть у уступа оси: метчик там на 0.1 мм шире
    наружного радиуса резьбы и оставляет винтовую канавку в уступе
    (z ≈ 32.1…32.5), которая к самой резьбе уже не относится.
    """
    radii = []
    for face in shape.faces():
        if face.geom_type.name in ("PLANE", "CYLINDER", "TORUS", "CONE"):
            continue
        for edge in face.edges():
            for step in range(samples + 1):
                point = edge @ (step / samples)
                if point.Z >= z_min:
                    radii.append(math.hypot(point.X, point.Y))
    if not radii:
        raise AssertionError("резьба не найдена: нет винтовых поверхностей")
    return min(radii), max(radii)


def _cylinder_radii(shape) -> list[float]:
    """Радиусы всех цилиндрических поверхностей детали, мм."""
    return sorted(
        {round(face.radius, 3) for face in shape.faces().filter_by(GeomType.CYLINDER)}
    )


def validate_pin(shape, spec: ConnectorSpec) -> dict:
    """Проверить ось-винт (при ошибке — исключение)."""
    if len(shape.solids()) != 1:
        raise AssertionError(f"ось: должно быть 1 тело, получено {len(shape.solids())}")

    radii = _cylinder_radii(shape)
    for expected, what in (
        (spec.shank_radius, "гладкая часть"),
        (spec.head_diameter / 2, "головка"),
    ):
        if round(expected, 3) not in radii:
            raise AssertionError(f"ось: нет {what} R{expected:.3f}, найдены {radii}")

    root, crest = _thread_radii(shape, spec.shank_length + spec.thread_pitch)
    if abs(root - spec.thread_root_radius) > 0.02:
        raise AssertionError(
            f"ось: впадина резьбы R{root:.3f} вместо R{spec.thread_root_radius:.3f}"
        )
    if abs(crest - spec.thread_radius) > 0.02:
        raise AssertionError(
            f"ось: наружный радиус резьбы R{crest:.3f} вместо R{spec.thread_radius:.3f}"
        )

    size = shape.bounding_box().size
    if abs(size.Z - spec.total_length) > 1e-6:
        raise AssertionError(f"ось: длина {size.Z:.3f} вместо {spec.total_length:.3f}")

    return {
        "radii": radii,
        "thread": (root, crest),
        "volume": shape.volume,
        "size": size,
    }


def validate_nut(shape, spec: ConnectorSpec) -> dict:
    """Проверить гайку-барашек (при ошибке — исключение)."""
    if len(shape.solids()) != 1:
        raise AssertionError(f"гайка: должно быть 1 тело, получено {len(shape.solids())}")

    root, crest = _thread_radii(shape)
    if abs(root - spec.thread_root_radius - spec.thread_clearance) > 0.02:
        raise AssertionError(
            f"гайка: внутренний радиус резьбы R{root:.3f} вместо "
            f"R{spec.thread_root_radius + spec.thread_clearance:.3f}"
        )
    if abs(crest - spec.thread_radius - spec.thread_clearance) > 0.02:
        raise AssertionError(
            f"гайка: наружный радиус резьбы R{crest:.3f} вместо "
            f"R{spec.thread_radius + spec.thread_clearance:.3f}"
        )

    size = shape.bounding_box().size
    if abs(size.Z - spec.nut_height) > 1e-6:
        raise AssertionError(f"гайка: высота {size.Z:.3f} вместо {spec.nut_height:.3f}")

    # колпачок: под резьбой пусто (отверстие глухое), над резьбой сплошная крышка
    probe_radius = 1.0
    hole = Cylinder(
        probe_radius,
        spec.nut_thread_depth - 0.5,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    if (shape & hole).volume > 1e-6:
        raise AssertionError("гайка: отверстие сквозное — резьба должна быть глухой")
    cap = Pos(0, 0, spec.nut_thread_depth) * Cylinder(
        probe_radius,
        spec.nut_cap_thickness,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    cap_volume = math.pi * probe_radius**2 * spec.nut_cap_thickness
    if abs((shape & cap).volume - cap_volume) > 0.01:
        raise AssertionError(
            f"гайка: нет крышки колпачка {spec.nut_cap_thickness:g} мм на "
            f"z {spec.nut_thread_depth:g}…{spec.nut_height:g}"
        )

    return {
        "thread": (root, crest),
        "volume": shape.volume,
        "size": size,
        "cap_volume": (shape & cap).volume,
    }


def validate_fit(pin, nut, spec: ConnectorSpec) -> dict:
    """Проверить зазоры сборки: калибры на оси, гайка на резьбе."""
    if spec.thread_length > spec.nut_thread_depth:
        raise AssertionError(
            f"резьба оси {spec.thread_length:g} мм длиннее глухой резьбы гайки "
            f"{spec.nut_thread_depth:g} мм — торец оси упрётся в дно колпачка "
            "раньше, чем гайка сядет на уступ"
        )

    # зазор по радиусу: отверстие калибра (bore_gauge.HOLE_RADIUS) минус гладкая часть оси
    shank_radius = round(spec.shank_radius, 3)
    if shank_radius not in _cylinder_radii(pin):
        raise AssertionError(f"ось: нет гладкой части R{shank_radius:.3f}")
    radial = spec.hole_radius - shank_radius
    if abs(radial - spec.radial_clearance) > 1e-6:
        raise AssertionError(
            f"зазор по радиусу {radial:.3f} вместо {spec.radial_clearance:.3f}"
        )

    # зазор по длине: уступ оси (плоскость на z = shank_length) минус стопа калибров
    shoulder = [
        face
        for face in pin.faces().filter_by(GeomType.PLANE)
        if abs(face.center().Z - spec.shank_length) < 1e-6
    ]
    if not shoulder:
        raise AssertionError("ось: не найден уступ под пакет калибров")
    axial = spec.shank_length - spec.stack_length
    if abs(axial - spec.length_clearance) > 1e-6:
        raise AssertionError(
            f"зазор по длине {axial:.3f} вместо {spec.length_clearance:.3f}"
        )

    # зазор в резьбе: гайка шире оси на столько же и по впадине, и по выступу
    pin_root, pin_crest = _thread_radii(pin, spec.shank_length + spec.thread_pitch)
    nut_root, nut_crest = _thread_radii(nut)
    thread_clearance = min(nut_root - pin_root, nut_crest - pin_crest)
    if thread_clearance < 0.05:
        raise AssertionError(
            f"резьба гайки зажата: зазор {thread_clearance:.3f} мм — гайка не накрутится"
        )

    # гайка в фазе резьбы садится на уступ: торец оси упирается в дно колпачка,
    # но не пробивает крышку (иначе гайка не дойдёт до уступа и не зажмёт пакет)
    seated = Pos(0, 0, spec.shank_length) * nut
    seated_overlap = (pin & seated).volume
    if seated_overlap > 1e-6:
        raise AssertionError(
            f"гайка на уступе пересекает ось на {seated_overlap:.3f} мм3 — "
            "торец оси пробивает дно колпачка или сбита фаза резьбы"
        )

    return {
        "radial_clearance": radial,
        "length_clearance": axial,
        "thread_clearance": thread_clearance,
        "seated_overlap": seated_overlap,
    }


def _stacked_gauges(spec: ConnectorSpec):
    """Калибры серии, надетые веером на ось (только для показа в просмотрщике)."""
    diameters = series_diameters()
    count = len(diameters)
    stacked = []
    for index, diameter in enumerate(diameters):
        gauge_spec_ = gauge_spec(diameter)
        fan = -DISPLAY_FAN / 2 + DISPLAY_FAN * index / max(count - 1, 1)
        placement = (
            Pos(0, 0, index * spec.thickness)
            * Rot(0, 0, fan)
            * Pos(-gauge_spec_.end_center_x, 0, 0)
        )
        stacked.append(
            (f"bore_gauge_{diameter:g}", placement * build_gauge(gauge_spec_), index)
        )
    return stacked, count


if __name__ == "__main__":
    spec = connector_spec()
    pin = build_pin(spec)
    nut = build_nut(spec)
    pin_metrics = validate_pin(pin, spec)
    nut_metrics = validate_nut(nut, spec)
    fit = validate_fit(pin, nut, spec)

    export_part(
        pin,
        spec.pin_name,
        stl_tolerance=STL_TOLERANCE,
        stl_angular_tolerance=STL_ANGULAR_TOLERANCE,
    )
    export_part(
        nut,
        spec.nut_name,
        stl_tolerance=STL_TOLERANCE,
        stl_angular_tolerance=STL_ANGULAR_TOLERANCE,
    )

    print(
        f"Ось  : гладкая Ø{2 * spec.shank_radius:.2f} (зазор {spec.radial_clearance:g} "
        f"на радиус) x {spec.shank_length:.2f} (стопа {spec.plates}x{spec.thickness:g}="
        f"{spec.stack_length:g} + {spec.length_clearance:g}) | "
        f"резьба М{spec.thread_diameter:g}x{spec.thread_pitch:g} {spec.thread_length:g} мм, "
        f"впадина R{pin_metrics['thread'][0]:.3f} | длина {pin_metrics['size'].Z:.2f} | "
        f"{pin_metrics['volume'] / 1000:.2f} cm3"
    )
    print(
        f"Гайка: Ø{spec.nut_diameter:g} x {spec.nut_height:g}, колпачок (крышка "
        f"{spec.nut_cap_thickness:g}, резьба глухая {spec.nut_thread_depth:g}), "
        f"выемок {spec.nut_grips}, резьба М{spec.thread_diameter:g}x"
        f"{spec.thread_pitch:g} (зазор {spec.thread_clearance:g} на радиус) | R "
        f"{nut_metrics['thread'][0]:.3f}…{nut_metrics['thread'][1]:.3f} | "
        f"{nut_metrics['volume'] / 1000:.2f} cm3"
    )
    print(
        f"Зазоры: по радиусу {fit['radial_clearance']:.2f} мм (Ø8 → ось "
        f"Ø{2 * spec.shank_radius:.2f}), по длине {fit['length_clearance']:.2f} мм, "
        f"в резьбе {fit['thread_clearance']:.2f} мм"
    )
    print(f"Готово: соединитель в {OUT_DIR}")

    # Живой просмотр: по умолчанию разобранный вид, с --assembly — сборка с калибрами
    if "--assembly" in sys.argv:
        stacked, count = _stacked_gauges(spec)
        display = [pin]
        names = [spec.pin_name]
        colors = ["#9aa3ad"]
        for name, gauge, index in stacked:
            display.append(gauge)
            names.append(name)
            colors.append(series_color(index, count))
        # без поворота: поворот вокруг оси сбивает фазу винтовой резьбы
        display.append(Pos(0, 0, spec.shank_length) * nut)
        names.append(spec.nut_name)
        colors.append("#6b7480")
        show(*display, names=names, colors=colors)
    else:
        show(
            pin,
            Pos(0, 0, spec.shank_length + spec.thread_length + EXPLODED_GAP) * nut,
            names=[spec.pin_name, spec.nut_name],
            colors=["#9aa3ad", "#6b7480"],
        )
