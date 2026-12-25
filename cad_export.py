"""Общие хелперы проекта: экспорт деталей build123d в STEP и STL.

STEP — для обмена с другими CAD-системами и повторной загрузки,
STL — для 3D-печати / слайсеров.
"""

from __future__ import annotations

from pathlib import Path

from build123d import Shape, export_step, export_stl

#: Куда складывать файлы (папка создаётся автоматически)
OUT_DIR = Path(__file__).resolve().parent / "out"

#: Точность триангуляции STL: линейная (мм) и угловая (рад).
#: Меньше значение — глаже поверхность, но больше файл.
STL_TOLERANCE = 0.01
STL_ANGULAR_TOLERANCE = 0.2


def _embed_part_name(step_path: Path, name: str) -> None:
    """Вписать имя детали в STEP вместо служебных ``COMPOUND`` / ``Open CASCADE``.

    Open CASCADE пишет в файл обезличенные имена, и в других CAD (Fusion,
    SolidWorks, Компас) все детали выглядят как «COMPOUND». STEP — обычный
    текст, поэтому достаточно заменить эти поля. Имя должно быть ASCII: кириллица
    в STEP требует спецкодирования ``\\X2\\...\\X0\\``, иначе файл не откроется.
    """
    safe = name.encode("ascii", "ignore") or b"part"
    data = step_path.read_bytes()
    for old, new in (
        (b"FILE_NAME('Open CASCADE Shape Model'", b"FILE_NAME('" + safe + b"'"),
        (b"PRODUCT('COMPOUND','COMPOUND'", b"PRODUCT('" + safe + b"','" + safe + b"'"),
        (b"MANIFOLD_SOLID_BREP('',", b"MANIFOLD_SOLID_BREP('" + safe + b"',"),
    ):
        data = data.replace(old, new)
    step_path.write_bytes(data)


def export_part(
    shape: Shape,
    name: str,
    *,
    stl_tolerance: float = STL_TOLERANCE,
    stl_angular_tolerance: float = STL_ANGULAR_TOLERANCE,
) -> tuple[Path, Path]:
    """Сохранить деталь в ``out/<name>.step`` и ``out/<name>.stl``.

    Возвращает пути к созданным файлам ``(step_path, stl_path)``.
    """
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    step_path = OUT_DIR / f"{name}.step"
    stl_path = OUT_DIR / f"{name}.stl"

    if not export_step(shape, step_path):
        raise RuntimeError(f"Не удалось сохранить STEP: {step_path}")
    _embed_part_name(step_path, name)
    if not export_stl(
        shape,
        stl_path,
        tolerance=stl_tolerance,
        angular_tolerance=stl_angular_tolerance,
    ):
        raise RuntimeError(f"Не удалось сохранить STL: {stl_path}")

    print(f"STEP: {step_path}")
    print(f"STL : {stl_path}")
    return step_path, stl_path
