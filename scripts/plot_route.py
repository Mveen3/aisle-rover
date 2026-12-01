"""Generate the README figure from a detour run. Run as python -m scripts.plot_route."""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from aisle_rover.navigation import Mission
from aisle_rover.world import center


def main():
    mission = Mission("detour")
    original = mission.nav.plans[0]
    mission.run()
    world = mission.world
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.7), layout="constrained")
    fig.patch.set_facecolor("#fcfbf8")
    for ax, title in zip(axes, ["Initial plan", "Recorded drive after detection"]):
        ax.set_title(title, loc="left", fontweight="bold", fontsize=14, pad=10)
        ax.set_facecolor("#fcfbf8")
        ax.set_xlim(0, world.width)
        ax.set_ylim(0, world.height)
        ax.set_aspect("equal")
        ax.axis("off")
        for x in range(world.width):
            for y in range(world.height):
                color = "#586672" if (x, y) in world.shelves else "#ffffff"
                ax.add_patch(Rectangle((x, y), 1, 1, facecolor=color,
                                       edgecolor="#d8dcdb", linewidth=0.6))
    axes[0].plot(*zip(*(center(cell) for cell in original)), "--", color="#266b95", lw=3)
    axes[1].plot([p.x for p in mission.trail], [p.y for p in mission.trail],
                 color="#16725b", lw=3, solid_capstyle="round")
    for x, y in mission.nav.discoveries:
        axes[1].add_patch(Rectangle((x + 0.08, y + 0.08), 0.84, 0.84, color="#af481e"))
        axes[1].text(x + 0.5, y + 0.5, "B", color="white", weight="bold",
                     ha="center", va="center", fontsize=11)
    for ax in axes:
        for cell, label in [(world.start, "S"), (world.goal, "G")]:
            x, y = center(cell)
            ax.scatter(x, y, s=210, color="#182a3a", zorder=5)
            ax.text(x, y, label, color="white", ha="center", va="center",
                    weight="bold", fontsize=9, zorder=6)
    axes[0].text(0, -0.12, f"{len(original) - 1} m planned from start (S) to goal (G).",
                 transform=axes[0].transAxes, fontsize=10)
    axes[1].text(0, -0.12, f"Box (B) blocks the aisle. Rover traveled {world.distance:.2f} m.",
                 transform=axes[1].transAxes, fontsize=10)
    out = Path(__file__).resolve().parents[1] / "docs" / "route.png"
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=160, facecolor=fig.get_facecolor())
    plt.close(fig)


if __name__ == "__main__":
    main()
