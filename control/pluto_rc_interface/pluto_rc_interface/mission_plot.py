"""Qt window for reviewing and saving a finished mission's trajectory plots."""

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg, NavigationToolbar2QT
from matplotlib.figure import Figure
from matplotlib.patches import Patch
from PyQt5.QtWidgets import QDialog, QTabBar, QVBoxLayout


_PHASE_STYLES = {
    "preflight": ("Preflight", "#64748b"),
    "takeoff": ("Takeoff", "#16a34a"),
    "settle": ("Hover / settle", "#0891b2"),
    "planning": ("Planning", "#4f46e5"),
    "transit": ("Transit", "#ca8a04"),
    "wave": ("Wave", "#a21caf"),
    "recovery": ("Recovery", "#ea580c"),
    "land": ("Landing", "#2563eb"),
    "touchdown": ("Touchdown", "#0f766e"),
    "disarm": ("Disarm", "#dc2626"),
}


def _plot_coordinates(samples):
    # Break the line across telemetry outages or gaps between commanded segments.
    coordinates = []
    for sample in samples:
        if coordinates and sample[0] - coordinates[-1][0] > 0.5:
            coordinates.append((float("nan"),) * 4)
        coordinates.append(sample)
    return tuple(zip(*coordinates))


class MissionPlotDialog(QDialog):
    def __init__(self, mission_number, recording, parent=None, *, tracking=None):
        super().__init__(parent)
        self.setWindowTitle(f"Mission {mission_number} — XYZ Trajectory")
        self.resize(1020, 740)
        self._mission_number = mission_number
        self._traces = recording.traces
        self._tracking = tracking or {}
        self._phase_regions = recording.phase_regions()

        self._drones = QTabBar()
        self._drones.setUsesScrollButtons(True)
        for drone_id in self._traces:
            tab = self._drones.addTab(f"pluto_{drone_id}")
            self._drones.setTabData(tab, drone_id)

        self._figure = Figure(figsize=(10, 7), layout="constrained")
        self._canvas = FigureCanvasQTAgg(self._figure)
        self._toolbar = NavigationToolbar2QT(self._canvas, self)
        for action in self._toolbar.actions():
            if action.text() == "Save":
                action.setText("Save Graph")
                action.setToolTip("Save Graph to Device")
        layout = QVBoxLayout(self)
        layout.addWidget(self._drones)
        layout.addWidget(self._toolbar)
        layout.addWidget(self._canvas)
        self._drones.currentChanged.connect(self._plot_drone)
        self.finished.connect(self._release_plot)
        self._plot_drone(self._drones.currentIndex())

    def _plot_drone(self, index):
        drone_id = self._drones.tabData(index)
        trace = self._traces.get(drone_id)
        if trace is None:
            return

        self._figure.clear()
        axes = self._figure.subplots(3, 1, sharex=True)
        tracking = self._tracking.get(f"pluto_{drone_id}")
        missing = []
        for samples, label, color, style, lags in (
            (trace.pose, "Achieved pose", "C0", "-", {}),
            (trace.target, "Commanded setpoint", "C1", "--", tracking["lag"] if tracking else {}),
        ):
            if not samples:
                missing.append(label.lower())
                continue
            t, *xyz = _plot_coordinates(samples)
            marker = "." if len(samples) == 1 or len(t) > len(samples) else None
            for axis, name, values in zip(axes, "xyz", xyz):
                axis.plot(t, values, label=label, color=color, linestyle=style, marker=marker, markersize=2)
                lag = lags.get(name)
                if lag is not None:
                    shift = lag["lag_s"]
                    note = " (search limit, unreliable)" if lag["at_search_limit"] else ""
                    axis.plot([sample_time + shift for sample_time in t], values, ":",
                              label=f"Setpoint delayed {shift:.2f} s{note}", color="C2")

        for index, axis in enumerate(axes):
            if axis.lines:
                legend = axis.legend(loc="best", fontsize="small")
                if index == 0 and self._phase_regions:
                    axis.add_artist(legend)
        self._shade_phases(axes)
        for axis, name in zip(axes, "XYZ"):
            axis.set_ylabel(f"{name} (m)")
            axis.grid(alpha=0.25)
        axes[-1].set_xlabel("Time since mission start (s)")
        title = f"Mission {self._mission_number} — pluto_{drone_id}"
        if missing:
            title += "\nNo samples received for " + " or ".join(missing)
        self._figure.suptitle(title)

        filename = f"mission_{self._mission_number:03d}_pluto_{drone_id}_xyz.png"
        self._canvas.get_default_filename = lambda: filename
        self._toolbar.update()
        self._canvas.draw_idle()

    def _shade_phases(self, axes):
        if not self._phase_regions:
            return

        keys = {}
        for phase, start, end in self._phase_regions:
            label, color = _PHASE_STYLES.get(phase, (phase.replace("_", " ").title(), "#64748b"))
            if phase not in keys:
                keys[phase] = Patch(label=label, facecolor=color, edgecolor=color, alpha=0.25)
            for axis in axes:
                axis.axvspan(start, end, color=color, alpha=0.14, linewidth=0, zorder=0)
                if start > 0:
                    axis.axvline(start, color=color, alpha=0.6, linewidth=0.8, zorder=1)

        axes[-1].set_xlim(0, self._phase_regions[-1][2])
        axes[0].legend(handles=list(keys.values()), loc="lower center",
                       bbox_to_anchor=(0.5, 1.02), ncol=min(5, len(keys)), fontsize="small")

    def _release_plot(self):
        self._traces = {}
        self._tracking = {}
        self._phase_regions = []
        self._figure.clear()
