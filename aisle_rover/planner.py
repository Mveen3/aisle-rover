"""Text boundary to the C++ A* executable. Rows start at the bottom of the map."""

import subprocess
from pathlib import Path

Cell = tuple[int, int]


def executable() -> Path:
    local = Path(__file__).resolve().parents[1] / "build" / "astar"
    if local.is_file():
        return local
    try:
        from ament_index_python.packages import get_package_prefix
        installed = Path(get_package_prefix("aisle_rover")) / "lib/aisle_rover/astar"
        if installed.is_file():
            return installed
    except (ImportError, LookupError):
        pass
    raise FileNotFoundError("C++ planner missing. Run 'make' in the project directory.")


def plan(rows: list[str], start: Cell, goal: Cell) -> list[Cell]:
    header = f"{start[0]} {start[1]} {goal[0]} {goal[1]}"
    result = subprocess.run(
        [executable()], input="\n".join([header, *rows]) + "\n",
        capture_output=True, text=True, timeout=2, check=False,
    )
    if result.returncode == 1:
        return []
    if result.returncode != 0:
        raise RuntimeError(f"planner failed ({result.returncode}): {result.stderr.strip()}")
    path = []
    for line in result.stdout.splitlines():
        x, y = map(int, line.split())
        path.append((x, y))
    return path
