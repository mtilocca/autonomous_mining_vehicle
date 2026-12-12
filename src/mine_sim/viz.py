"""Matplotlib plots (optional dependency: ``pip install mine-sim[viz]``)."""

from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np

from mine_sim.navigation import NavigationState
from mine_sim.planning import Path
from mine_sim.terrain import TerrainMap


def plot_navigation(
    terrain_map: TerrainMap,
    path: Path,
    states: list[NavigationState],
    title: str = "Navigation",
    show: bool = True,
    save_path: str | None = None,
):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
    ax1.imshow(terrain_map.terrain.T, cmap="terrain", origin="lower", alpha=0.7)
    if path:
        px, py = zip(*path, strict=True)
        ax1.plot(px, py, "b--", label="planned")
    if states:
        ax1.plot(*zip(*[s.position[:2] for s in states], strict=True), "g-", lw=2, label="true")
        ax1.plot(*zip(*[s.gps_position[:2] for s in states], strict=True), "r:", label="GPS")
    ax1.legend()
    ax1.set_title(title)
    ax1.set_xlabel("x [m]")
    ax1.set_ylabel("y [m]")
    if states:
        ax2.plot([s.time for s in states], np.abs([s.cross_track_error for s in states]))
    ax2.set_title("|cross-track error|")
    ax2.set_xlabel("t [s]")
    ax2.set_ylabel("m")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    if save_path:
        fig.savefig(save_path, dpi=120)
    if show:
        plt.show()
    return fig
