import math
import os
import sys
import time
import tkinter as tk
from pathlib import Path
from queue import Empty, SimpleQueue
from tkinter import ttk
from typing import TYPE_CHECKING, Protocol

from ..core.constants import (
    DRAW_AT_WORLD_POSITION, MAP_HEIGHT, MAP_WIDTH,
    MILLISECONDS_PER_SECOND, NANOSECONDS_PER_MILLISECOND,
)
from ..core.engine import FlightState, StepEvent
from ..utils.geometry import V, java_int
from ..utils.paths import sprite_path

if TYPE_CHECKING:
    from ..simulation.simulator import TkSimulator


def create_root():
    if sys.platform == "win32":
        # Windows virtual environments can miss the Tcl/Tk scripts in base Python.
        scripts = Path(sys.base_prefix) / "tcl"
        for variable, directory, startup_file in (
            ("TCL_LIBRARY", f"tcl{tk.TclVersion}", "init.tcl"),
            ("TK_LIBRARY", f"tk{tk.TkVersion}", "tk.tcl"),
        ):
            library = scripts / directory
            if (library / startup_file).is_file():
                os.environ.setdefault(variable, str(library))
    return tk.Tk()


class Drawable(Protocol):
    def draw(self, canvas, scaleX, scaleY, x, y): ...


class LanderDrawing:
    def __init__(self, master, lander):
        self.lander = lander
        image = tk.PhotoImage(master=master, file=str(sprite_path("lander.png")))
        self.craft_pixels = [
            (x, y) for y in range(image.height()) for x in range(image.width())
            if image.transparency_get(x, y) or image.get(x, y)[0] >= lander.settings.sprite_red_threshold
        ]

    def draw(self, canvas, scaleX, scaleY, x, y):
        lander = self.lander
        settings = lander.settings
        if x == DRAW_AT_WORLD_POSITION or y == DRAW_AT_WORLD_POSITION:
            position = lander.getPosition()
            x, y = position.getIntX(), position.getIntY()
        angle = math.radians(lander.getTheta() - settings.upright_angle)
        sin, cos = math.sin(angle), math.cos(angle)

        def transform(px, py):
            dx, dy = px * scaleX, py * scaleY
            return x + dx * cos - dy * sin, y + dx * sin + dy * cos

        for pixel_x, pixel_y in self.craft_pixels:
            px = pixel_x - (lander.getWidth() - 1) // 2
            py = pixel_y - (lander.getHeight() - 1) // 2
            corners = (transform(px, py), transform(px + 1, py),
                       transform(px + 1, py + 1), transform(px, py + 1))
            canvas.create_polygon(*(value for corner in corners for value in corner), fill="white")
        flame_length = int(settings.max_flame_length * lander.getThrottle() / settings.max_throttle)
        for start, end in settings.flame_strokes:
            canvas.create_line(*transform(start, settings.flame_origin_y),
                               *transform(end, settings.flame_origin_y + flame_length), fill="red")


class TerrainDrawing:
    DISTANCE_LABEL_OFFSET = 20
    DISTANCE_OVERLAY_LIMIT = 130

    def __init__(self, map_ref):
        self.map = map_ref
        self.collision = None

    def draw(self, canvas, scaleX, scaleY, x, y):
        measurements = {} if self.collision is None else self.collision.measurements
        for line_index, line in enumerate(self.map.getLines()):
            points = line.getPoints()
            for index, (first, second) in enumerate(zip(points, points[1:])):
                color = "blue" if first.getY() == second.getY() else "white"
                canvas.create_line(int(first.getIntX() * scaleX), int(first.getIntY() * scaleY),
                                   int(second.getIntX() * scaleX), int(second.getIntY() * scaleY),
                                   fill=color)
                if line.printDistances:
                    measurement = measurements.get((line_index, index))
                    if measurement is not None and measurement.distance < self.DISTANCE_OVERLAY_LIMIT:
                        craft_point, terrain_point = measurement.craft_point, measurement.terrain_point
                        midpoint = second.sub(first).getMiddlePoint().add(first)
                        label = midpoint.getVerticalUnitVector().mult(self.DISTANCE_LABEL_OFFSET).add(midpoint)
                        canvas.create_text(int(label.getX()), int(label.getY()), text=str(java_int(measurement.distance)),
                                           fill=color, anchor="sw")
                        canvas.create_line(craft_point.getIntX(), craft_point.getIntY(),
                                           terrain_point.getIntX(), terrain_point.getIntY(), fill="green")

        if self.collision is not None and self.collision.closest_segment is not None:
            first, second = self.collision.closest_segment
            canvas.create_line(first.getIntX(), first.getIntY(), second.getIntX(), second.getIntY(), fill="red")


class Display(tk.Canvas):
    DEFAULT_REFRESH_RATE = 60
    MIN_REDRAW_DELAY_MS = 1
    FPS_LABEL_POSITION = (10, 10)

    def __init__(self, master, width, height):
        super().__init__(master, background="black", highlightthickness=0)
        self.drawables = []
        self.setSize(width, height)
        self.BACKGROUND_COLOR = "black"
        self.preferred_refresh_rate = self.DEFAULT_REFRESH_RATE
        self.threadIsRunning = False
        self.scaleX = self.scaleY = 1
        self.drawFPS, self.drawInMiddle = True, False
        self.paused = False
        self.count = self.fps = 0

    def start(self):
        if self.threadIsRunning:
            return
        self.threadIsRunning = True
        self.paused = False
        self.sec_start = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.after(0, self.run)

    def setPaused(self, p):
        self.paused = p

    def stop(self):
        self.threadIsRunning = False

    def setPreferredRefreshRate(self, refresh_rate):
        self.preferred_refresh_rate = refresh_rate

    def getPreferredRefreshRate(self):
        return self.preferred_refresh_rate

    def addDrawable(self, d):
        self.drawables.append(d)

    def addDrawables(self, d):
        for t in d:
            self.addDrawable(t)

    def deleteDrawables(self):
        self.drawables = []

    def setSize(self, width, height):
        self.panel_width, self.panel_height = width, height
        self.configure(width=width, height=height)

    def setScale(self, x, y):
        self.scaleX, self.scaleY = x, y

    def setDrawFPS(self, b):
        self.drawFPS = b

    def setDrawInMiddle(self, b):
        self.drawInMiddle = b

    def paint(self):
        self.delete("all")
        self.configure(background=self.BACKGROUND_COLOR)
        for d in self.drawables:
            if self.drawInMiddle:
                d.draw(self, self.scaleX, self.scaleY, self.panel_width // 2, self.panel_height // 2)
            else:
                d.draw(self, self.scaleX, self.scaleY, DRAW_AT_WORLD_POSITION, DRAW_AT_WORLD_POSITION)
        if self.drawFPS:
            self.create_text(*self.FPS_LABEL_POSITION, text=f"fps={self.fps}", fill="red", anchor="sw")
        self.create_rectangle(0, 0, 1, 1, fill="yellow", outline="")
        self.create_rectangle(self.panel_width - 1, self.panel_height - 1,
                              self.panel_width, self.panel_height, fill="yellow", outline="")

    def run(self):
        if not self.threadIsRunning:
            return
        if self.paused:
            self.after(self.MIN_REDRAW_DELAY_MS, self.run)
            return
        now = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        if now - self.sec_start >= MILLISECONDS_PER_SECOND:
            self.fps = self.count
            self.count = 0
            self.sec_start = now
        remaining_frames = self.getPreferredRefreshRate() - self.count
        time_step = (MILLISECONDS_PER_SECOND - (now - self.sec_start)) // max(1, remaining_frames)
        self.paint()
        self.count += 1
        elapsed_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND - now
        self.after(max(self.MIN_REDRAW_DELAY_MS, time_step - elapsed_time), self.run)


class DisplayImage:
    RGB_MASK = 0xFFFFFF

    def __init__(self, p, master=None):
        self.im = [[java_int(value) for value in column] for column in p]
        self.f = tk.Toplevel(master) if master is not None else create_root()
        self.f.title("Path Planner")
        if master is not None:
            self.f.protocol("WM_DELETE_WINDOW", master.destroy)
        self.b = tk.PhotoImage(master=self.f, width=len(self.im), height=len(self.im[0]))
        tk.Label(self.f, image=self.b, width=MAP_WIDTH, height=MAP_HEIGHT).pack()
        self.drawImage()

    def drawImage(self):
        rows = []
        for j in range(len(self.im[0])):
            rows.append("{" + " ".join(f"#{column[j] & self.RGB_MASK:06x}" for column in self.im) + "}")
        self.b.put(" ".join(rows))

    def refresh(self):
        self.drawImage()


class Console(tk.Frame):
    FONT = ("Times New Roman", 14)

    def __init__(self, master, width, height):
        super().__init__(master, width=width, height=height)
        self.pack_propagate(False)
        tabs = ttk.Notebook(self)
        tabs.pack(fill="both", expand=True)
        self.console_text = self.addTab(tabs, "Console", "black")
        self.errors_text = self.addTab(tabs, "Errors", "red")

    def addTab(self, tabs, title, color):
        panel = tk.Frame(tabs)
        tabs.add(panel, text=title)
        scroll = ttk.Scrollbar(panel)
        scroll.pack(side="right", fill="y")
        text = tk.Text(panel, state="disabled", foreground=color,
                       font=self.FONT, yscrollcommand=scroll.set)
        text.pack(side="left", fill="both", expand=True)
        scroll.configure(command=text.yview)
        return text

    def addConsoleMessage(self, message):
        self.append(self.console_text, message)

    def addErrorMessage(self, message):
        self.append(self.errors_text, message)

    def append(self, text, message):
        text.configure(state="normal")
        text.insert("end", message)
        text.configure(state="disabled")
        text.see("end")
        self.update_idletasks()

    def addConsoleLine(self, message):
        self.addConsoleMessage("\n" + message)

    def addErrorLine(self, message):
        self.addErrorMessage("\n" + message)


class MyLabel(tk.Label):
    def __init__(self, master, text):
        super().__init__(master, text=text + ": __", anchor="w")
        self.label = text

    def setValue(self, v):
        self.configure(text=f"{self.label}: {v:.2f}")


class Info(tk.Frame):
    PREVIEW_SCALE = 2
    PREVIEW_REFRESH_RATE = 30
    HEADING_LEFT = 10
    HEADINGS = (("Controls", 11), ("Current status", 60), ("Velocity", 120))
    # Each row gives the field, display label, x, y, and width.
    # A missing x places the label in the right column.
    TELEMETRY_LAYOUT = (
        ("throttle", "Throttle", 20, 35, 120), ("angle", "Angle", 110, 35, 80),
        ("position_x", "X", 20, 75, 80), ("position_y", "Y", None, 75, 80),
        ("theta", "Angle", 20, 99, 80), ("fuel", "Fuel", None, 99, 100),
        ("velocity_x", "X", 20, 140, 80), ("velocity_y", "Y", None, 140, 80),
        ("speed", "D", 20, 160, 80), ("travel_angle", "A", None, 160, 80),
        ("acceleration_x", "AccX", 20, 180, 80), ("acceleration_y", "AccY", None, 180, 80),
        ("mass", "Mass", 20, 200, 120),
    )

    def __init__(self, master, width, height):
        super().__init__(master, width=width, height=height)
        self.width, self.height = width, height
        self.preview = None
        panel = tk.Frame(self)
        panel.place(x=0, y=height // 3, width=width, height=2 * height // 3)
        for attr, label, x, y, label_width in self.TELEMETRY_LAYOUT:
            item = MyLabel(panel, label)
            item.place(x=width // 2 if x is None else x, y=y, width=label_width)
            setattr(self, attr, item)
        for label, y in self.HEADINGS:
            tk.Label(panel, text=label, foreground="#404040").place(x=self.HEADING_LEFT, y=y)

    def getDisplay(self):
        return self.preview

    def setDrawable(self, d):
        if self.preview is not None:
            self.preview.destroy()
        self.preview = Display(self, self.width, self.height // 3)
        self.preview.setDrawFPS(False)
        self.preview.setScale(self.PREVIEW_SCALE, self.PREVIEW_SCALE)
        self.preview.setDrawInMiddle(True)
        self.preview.addDrawable(d)
        self.preview.setPreferredRefreshRate(self.PREVIEW_REFRESH_RATE)
        self.preview.BACKGROUND_COLOR = "gray"
        self.preview.place(x=0, y=0)

    def start(self):
        self.preview.start()

    def update_state(self, state: FlightState):
        position = V(*state.position)
        velocity = V(*state.velocity)
        self.throttle.setValue(state.throttle)
        self.angle.setValue(state.angle)
        self.position_x.setValue(position.getIntX())
        self.position_y.setValue(position.getIntY())
        self.theta.setValue(state.angle)
        self.velocity_x.setValue(velocity.getX())
        self.velocity_y.setValue(velocity.getY())
        self.speed.setValue(velocity.getDistance())
        self.travel_angle.setValue(velocity.getDegrees())
        self.acceleration_x.setValue(state.acceleration[0])
        self.acceleration_y.setValue(state.acceleration[1])
        self.fuel.setValue(state.fuel)
        self.mass.setValue(state.mass)


class Monitor:
    WINDOW_PADDING = 5
    INFO_WIDTH = 200
    CONSOLE_HEIGHT = 100
    TITLE = "Robo Lander Simulator"

    def __init__(self, root, lander, map_ref):
        self.root = root
        root.title(self.TITLE)
        root.resizable(False, False)
        content = tk.Frame(root, padx=self.WINDOW_PADDING, pady=self.WINDOW_PADDING)
        content.pack()
        panel = tk.Frame(content)
        panel.pack()
        self.display = Display(panel, MAP_WIDTH, MAP_HEIGHT)
        self.display.pack(side="left")
        self.info = Info(panel, self.INFO_WIDTH, MAP_HEIGHT)
        self.info.pack(side="left")
        self.console = Console(content, MAP_WIDTH + self.INFO_WIDTH, self.CONSOLE_HEIGHT)
        self.console.pack()
        self.setLander_Map(lander, map_ref)

    def refreshDrawables(self, lander, map_ref):
        lander_drawing = LanderDrawing(self.root, lander)
        self.display.deleteDrawables()
        self.display.addDrawable(lander_drawing)
        self.terrain_drawing = TerrainDrawing(map_ref)
        self.display.addDrawable(self.terrain_drawing)
        self.info.setDrawable(lander_drawing)

    def setLander_Map(self, lander, map_ref):
        self.refreshDrawables(lander, map_ref)
        self.display.start()
        self.info.start()

    def getDisplay(self):
        return self.display

    def updateInfo(self, state):
        self.info.update_state(state)

    def updateCollision(self, collision):
        self.terrain_drawing.collision = collision

    def printConsoleMessage(self, message):
        self.console.addConsoleLine(message)

    def printErrorMessage(self, message):
        self.console.addErrorLine(message)


class TkSimulationUI:
    """Translate Tk events into simulator commands and display returned flight data."""

    def __init__(self, simulator: "TkSimulator"):
        self.simulator = simulator
        self.root = create_root()
        self.monitor = Monitor(self.root, simulator.lander, simulator.map)
        self.monitor.updateInfo(simulator.engine.snapshot())
        self.monitor.updateCollision(simulator.engine.last_collision)
        self.pressed_keys = set()
        self.root.bind("<KeyPress>", self._key_pressed)
        self.root.bind("<KeyRelease>", self._key_released)
        self.root.focus_set()
        self.planner_window = None

    def run(self):
        self.root.title(Monitor.TITLE + "  PLANNING ROUTE")
        self.messages = SimpleQueue()
        self.planned = self.simulator.start_planning(self.messages.put)
        self.root.after(self.simulator.settings.planning_poll_ms, self._finish_planning)
        self.root.mainloop()

    def _finish_planning(self):
        done = self.planned.done()
        while True:
            try:
                self.monitor.printConsoleMessage(self.messages.get_nowait())
            except Empty:
                break
        if not done:
            self.root.after(self.simulator.settings.planning_poll_ms, self._finish_planning)
            return
        try:
            player = self.planned.result()
        except Exception as exc:
            self.root.title(Monitor.TITLE + "  ROUTE PLANNING FAILED")
            self.monitor.printConsoleMessage("Route planning failed. See Errors for details.")
            self.monitor.printErrorMessage(f"{type(exc).__name__}: {exc}")
            return

        player.report = self.monitor.printConsoleMessage
        minimap = player.path_planner.minimap
        if minimap is not None:
            self.planner_window = DisplayImage(minimap, self.root)
        self.root.title(Monitor.TITLE + "  PAUSED")
        self.monitor.printConsoleMessage("Press R to start the simulation.")
        self.root.after_idle(self.root.lift)
        self.root.after_idle(self.root.focus_set)
        try:
            self.simulator.prepare_flight(player)
        except (OSError, ValueError) as exc:
            self.monitor.printErrorMessage(f"Could not start timeline: {exc}")
            return
        self.root.after(0, self._tick)

    def _tick(self):
        result = self.simulator.step()
        if result is not None:
            self.monitor.updateInfo(result.state)
            self.monitor.updateCollision(self.simulator.engine.last_collision)
            for event in result.events:
                if event == StepEvent.LANDED:
                    self.monitor.printConsoleMessage("YOU LANDED SUCCESSFULLY")
                elif event == StepEvent.CRASHED:
                    self.monitor.printConsoleMessage("YOU CRASHED")
        settings = self.simulator.settings
        delay = settings.paused_step_delay_ms if self.simulator.paused else settings.running_step_delay_ms
        self.root.after(delay, self._tick)

    def _key_pressed(self, event):
        if self.simulator.player is None:
            return
        key = event.char.lower()
        if key in ("p", "r", "n"):
            self.pressed_keys.add(key)
        if "p" in self.pressed_keys and self.simulator.pause():
            self.root.title(Monitor.TITLE + "  PAUSED")
            self.monitor.printConsoleMessage("PAUSE")
        if "r" in self.pressed_keys and self.simulator.resume():
            self.monitor.printConsoleMessage("UNPAUSE")
            self.root.title(Monitor.TITLE)
        if "n" in self.pressed_keys and self.simulator.reset():
            self.monitor.updateCollision(self.simulator.engine.last_collision)
            self.root.title(Monitor.TITLE + "  PAUSED")

    def _key_released(self, event):
        self.pressed_keys.discard(event.char.lower())


def run_tk_simulation(simulator: "TkSimulator"):
    TkSimulationUI(simulator).run()

