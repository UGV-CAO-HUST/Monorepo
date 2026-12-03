"""Render the finalized CSV with bounded-size paths, including for vector PDF."""
import csv
from itertools import islice
from pathlib import Path
import sys

from matplotlib import rc_context
from matplotlib.artist import Artist
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
import numpy as np

from .log_writer import GAP_NS


COLORS = ("#b42328", "#167344", "#245cb3")
PANELS = (("Accelerometer", "Linear acceleration (m/s²)"),
          ("Gyroscope", "Angular velocity (rad/s)"))


def chunks(path, size=4096):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = csv.reader(stream)
        next(rows)
        while batch := list(islice(rows, size)):
            yield np.array([(row[1], *row[4:]) for row in batch], dtype=float)


def limits(path):
    bounds = [[np.inf, -np.inf], [np.inf, -np.inf]]
    for batch in chunks(path):
        for panel, values in enumerate((batch[:, 1:4], batch[:, 4:7])):
            finite = values[np.isfinite(values)]
            if finite.size:
                bounds[panel][0] = min(bounds[panel][0], finite.min())
                bounds[panel][1] = max(bounds[panel][1], finite.max())
    return bounds


def paths(path):
    previous = None
    for batch in chunks(path):
        if previous is not None:
            batch = np.vstack((previous, batch))
        previous = batch[-1].copy()
        gaps = np.flatnonzero(np.rint(np.diff(batch[:, 0]) * 1e9) >= GAP_NS) + 1
        yield np.insert(batch, gaps, np.nan, axis=0) if gaps.size else batch


class Traces(Artist):
    """Read and draw one chunk at a time on each PNG/PDF render pass."""

    def __init__(self, path, panel):
        super().__init__()
        self.path = path
        self.first_channel = 1 + 3 * panel
        self.set_zorder(2)

    def draw(self, renderer):
        for batch in paths(self.path):
            for offset, color in enumerate(COLORS):
                line = Line2D(batch[:, 0], batch[:, self.first_channel + offset],
                              color=color, linewidth=0.8, marker=".", markersize=1.8)
                line.set_figure(self.figure)
                line.set_transform(self.axes.transData)
                line.set_clip_path(self.axes.patch)
                line.draw(renderer)


def make_figure(path, duration, start, bounds, panels):
    fig = Figure(figsize=(9, 6.8 if len(panels) == 2 else 4.4), layout="constrained")
    FigureCanvasAgg(fig)
    axes = fig.subplots(len(panels), 1, sharex=True, squeeze=False)[:, 0]
    fig.suptitle(f"IMU recording · {start}")
    for ax, panel in zip(axes, panels):
        title, unit = PANELS[panel]
        ax.set_title(title)
        ax.set_ylabel(unit)
        ax.grid(True, linewidth=0.5, alpha=0.35)
        ax.set_axisbelow(True)
        low, high = bounds[panel]
        if low <= high:
            ax.update_datalim([(0, low), (duration, high)])
            ax.margins(y=0.08)
            ax.autoscale_view(scalex=False)
            ax.add_artist(Traces(path, panel))
        else:
            ax.text(0.5, 0.5, "No finite measurements", transform=ax.transAxes, ha="center")
        ax.legend(handles=[Line2D([], [], color=c, label=a) for a, c in zip("XYZ", COLORS)],
                  loc="upper right", ncols=3)
    # A zero-duration session has one instant. Avoid Matplotlib's singular-axis expansion.
    axes[-1].set_xlim(0, duration if duration > 0 else 1e-9)
    if duration == 0:
        axes[-1].set_xticks([0])
    axes[-1].set_xlabel("Time (s)")
    return fig


def export(directory, duration_ns, start):
    path = directory / "imu_data.csv"
    bounds = limits(path)
    with rc_context({"path.simplify": False, "pdf.fonttype": 42}):
        for name, panels in (("accelerometer", (0,)), ("gyroscope", (1,)),
                             ("imu_combined", (0, 1))):
            fig = make_figure(path, duration_ns / 1e9, start, bounds, panels)
            for fmt in ("png", "pdf"):
                output = directory / f"{name}.{fmt}"
                temporary = output.with_suffix(".part")
                try:
                    fig.savefig(temporary, format=fmt, dpi=300)
                    temporary.replace(output)
                finally:
                    temporary.unlink(missing_ok=True)
            fig.clear()


if __name__ == "__main__":
    export(Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3])
