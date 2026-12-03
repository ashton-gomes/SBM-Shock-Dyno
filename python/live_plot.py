"""Live dyno window shown while dynologger.py captures a test.

Four panels: force vs time, crank RPM vs time, force vs velocity for the
last few seconds, and a status panel (latest values, firmware messages and
the key list). Keys pressed while the window has focus go to the Teensy,
same as typing them in the terminal.

The capture loop owns the serial port and calls add_row/add_message/refresh.
refresh() redraws at most ~4 times a second with a capped point count. The
logger reads serial on a separate thread, so a slow redraw cannot drop data.
"""
from collections import deque
import math
import time


def _num(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


class LivePlot:
    def __init__(self, send_key, key_help, history_s=10.0, fv_window_s=3.0, fps=4.0, max_points=1200):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.send_key = send_key
        self.key_help = key_help
        self.history_s = history_s
        self.fv_window_s = fv_window_s
        self.period = 1.0 / fps
        self.max_points = max_points
        self.last_draw = 0.0
        self.columns = {}
        self.rows = deque(maxlen=20000)
        self.messages = deque(maxlen=8)
        self.state = "Waiting for test (press s)"
        self.sample_count = 0
        self.dirty = True

        plt.ion()
        self.fig, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
        self.fig.canvas.manager.set_window_title("Shock dyno - live")
        (self.ax_force, self.ax_fv), (self.ax_rpm, self.ax_text) = axes

        self.line_force, = self.ax_force.plot([], [], lw=.8, color="0.55", label="Force_lbf (cell)")
        self.line_corr, = self.ax_force.plot([], [], lw=1.0, color="tab:blue", label="Force_Corrected_lbf (axial)")
        self.ax_force.set(xlabel="Time (s)", ylabel="Force (lbf)", title="Force")
        self.ax_force.legend(loc="upper left", fontsize=8)
        self.ax_force.grid(alpha=.3)

        self.line_rpm, = self.ax_rpm.plot([], [], lw=1.0, color="tab:orange")
        self.ax_rpm.set(xlabel="Time (s)", ylabel="Motor RPM", title="Speed")
        self.ax_rpm.grid(alpha=.3)

        self.line_fv, = self.ax_fv.plot([], [], ".", ms=2.5, color="tab:blue")
        self.ax_fv.axhline(0, color="0.7", lw=.6)
        self.ax_fv.axvline(0, color="0.7", lw=.6)
        self.ax_fv.set(xlabel="Axial velocity (in/s), + = rebound", ylabel="Axial force (lbf)",
                       title=f"Force vs velocity (last {fv_window_s:g} s)")
        self.ax_fv.grid(alpha=.3)
        self.fv_note = self.ax_fv.text(.5, .5, "", transform=self.ax_fv.transAxes, ha="center",
                                       va="center", color="0.4", fontsize=9, wrap=True)

        self.ax_text.axis("off")
        self.status = self.ax_text.text(0, 1, "", va="top", ha="left", family="monospace",
                                        fontsize=8.5, transform=self.ax_text.transAxes)

        # Replace matplotlib's own shortcuts (s=save, f=fullscreen, ...) with ours.
        manager = self.fig.canvas.manager
        if getattr(manager, "key_press_handler_id", None) is not None:
            self.fig.canvas.mpl_disconnect(manager.key_press_handler_id)
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        plt.show(block=False)
        self.refresh(force=True)

    # ---- input from the capture loop ----
    def start_test(self, header):
        self.columns = {name: i for i, name in enumerate(header)}
        self.rows.clear()
        self.sample_count = 0
        self.state = "RECORDING"
        self.dirty = True

    def end_test(self, text="Test finished"):
        self.state = text
        self.dirty = True

    def add_row(self, fields):
        c = self.columns

        def get(name):
            return _num(fields[c[name]]) if name in c else math.nan

        t = get("Elapsed_ms") / 1000.0
        valid = get("Motion_Valid") == 1 and get("Axial_Force_Valid") == 1
        self.rows.append((t, get("Force_lbf"), get("Force_Corrected_lbf"), get("RPM"),
                          get("Axial_Velocity_in_s"), valid, get("VFD_Freq_Setting"),
                          get("Extension_From_Zero_in")))
        self.sample_count += 1
        self.dirty = True

    def add_message(self, line):
        self.messages.append(line[:70])
        self.dirty = True

    # ---- drawing ----
    @property
    def alive(self):
        return self.plt.fignum_exists(self.fig.number)

    def refresh(self, force=False):
        if not self.alive:
            return
        now = time.monotonic()
        if not force and now - self.last_draw < self.period:
            return
        self.last_draw = now
        if self.dirty:
            self._redraw()
            self.dirty = False
            self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def _redraw(self):
        rows = list(self.rows)
        if rows:
            t_end = rows[-1][0]
            recent = [r for r in rows if r[0] >= t_end - self.history_s]
        else:
            t_end, recent = 0.0, []
        recent = recent[::max(1, len(recent) // self.max_points)]   # keep redraws fast
        t = [r[0] for r in recent]
        self.line_force.set_data(t, [r[1] for r in recent])
        self.line_corr.set_data(t, [r[2] for r in recent])
        self.line_rpm.set_data(t, [r[3] for r in recent])
        for ax in (self.ax_force, self.ax_rpm):
            ax.relim()
            ax.autoscale_view()
            ax.set_xlim(max(0.0, t_end - self.history_s), max(t_end, 1.0))

        fv = [r for r in recent if r[0] >= t_end - self.fv_window_s and r[5]]
        self.line_fv.set_data([r[4] for r in fv], [r[2] for r in fv])
        if fv:
            self.fv_note.set_text("")
            self.ax_fv.relim()
            self.ax_fv.autoscale_view()
        elif recent:
            self.fv_note.set_text("Motion not valid yet:\nset geometry and physical zero (z),\n"
                                  "then the F-V loop appears here.")
        else:
            self.fv_note.set_text("No data yet")
        self._update_status(rows)

    def _update_status(self, rows):
        def fmt(v, spec):
            return format(v, spec) if not math.isnan(v) else "  --"

        lines = [f"State:   {self.state}", f"Samples: {self.sample_count}"]
        if rows:
            last = rows[-1]
            window = [r for r in rows if r[0] >= last[0] - 1.0]
            rate = (len(window) - 1) / (window[-1][0] - window[0][0]) if len(window) > 1 and window[-1][0] > window[0][0] else math.nan
            lines += [f"Time:    {last[0]:8.2f} s     Rate: {fmt(rate, '6.0f')} Hz",
                      f"Force:   {fmt(last[1], '8.2f')} lbf   Axial: {fmt(last[2], '8.2f')} lbf",
                      f"RPM:     {fmt(last[3], '8.1f')}       VFD:   {fmt(last[6], '6.1f')} Hz",
                      f"Vel:     {fmt(last[4], '8.2f')} in/s  Ext:   {fmt(last[7], '6.3f')} in"]
        lines += ["", "Firmware:"] + [f"  {m}" for m in self.messages]
        lines += ["", "Keys (click this window or use the terminal):"]
        half = (len(self.key_help) + 1) // 2
        left, right = self.key_help[:half], self.key_help[half:]
        for i in range(half):
            a = f"{left[i][0]:>5} {left[i][1]}"
            b = f"{right[i][0]:>5} {right[i][1]}" if i < len(right) else ""
            lines.append(f"{a:<32}{b}")
        self.status.set_text("\n".join(lines))

    def _on_key(self, event):
        key = event.key
        if key == "space":
            key = " "
        if key and len(key) == 1:
            self.send_key(key)

    def close(self):
        if self.alive:
            self.plt.close(self.fig)
