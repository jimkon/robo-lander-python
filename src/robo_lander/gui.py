import os
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk
from typing import Protocol

from .misc import java_int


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
    def getWidth(self): ...
    def getHeight(self): ...


class Display(tk.Canvas):
    def __init__(self, master, width, height):
        super().__init__(master, background="black", highlightthickness=0)
        self.drawables = []
        self.setSize(width, height)
        self.BACKGROUND_COLOR = "black"
        self.preferred_refresh_rate = 60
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
        self.sec_start = time.monotonic_ns() // 1_000_000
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
                d.draw(self, self.scaleX, self.scaleY, -1, -1)
        if self.drawFPS:
            self.create_text(10, 10, text=f"fps={self.fps}", fill="red", anchor="sw")
        self.create_rectangle(0, 0, 1, 1, fill="yellow", outline="")
        self.create_rectangle(self.panel_width - 1, self.panel_height - 1,
                              self.panel_width, self.panel_height, fill="yellow", outline="")

    def run(self):
        if not self.threadIsRunning:
            return
        if self.paused:
            self.after(1, self.run)
            return
        now = time.monotonic_ns() // 1_000_000
        if now - self.sec_start >= 1000:
            self.fps = self.count
            self.count = 0
            self.sec_start = now
        remaining_frames = self.getPreferredRefreshRate() - self.count
        time_step = (1000 - (now - self.sec_start)) // max(1, remaining_frames)
        self.paint()
        self.count += 1
        elapsed_time = time.monotonic_ns() // 1_000_000 - now
        self.after(max(1, time_step - elapsed_time), self.run)


class DisplayImage:
    def __init__(self, p, master=None):
        self.im = [[java_int(value) for value in column] for column in p]
        self.f = tk.Toplevel(master) if master is not None else create_root()
        self.f.title("Path Planner")
        if master is not None:
            self.f.protocol("WM_DELETE_WINDOW", master.destroy)
        self.b = tk.PhotoImage(master=self.f, width=len(self.im), height=len(self.im[0]))
        tk.Label(self.f, image=self.b, width=700, height=500).pack()
        self.drawImage()

    def drawImage(self):
        rows = []
        for j in range(len(self.im[0])):
            rows.append("{" + " ".join(f"#{column[j] & 0xFFFFFF:06x}" for column in self.im) + "}")
        self.b.put(" ".join(rows))

    def refresh(self):
        self.drawImage()


class Console(tk.Frame):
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
                       font=("Times New Roman", 14), yscrollcommand=scroll.set)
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
    def __init__(self, master, width, height, lander):
        super().__init__(master, width=width, height=height)
        self.width, self.height = width, height
        self.lander = lander
        self.preview = None
        panel = tk.Frame(self)
        panel.place(x=0, y=height // 3, width=width, height=2 * height // 3)
        for attr, label, x, y, label_width in (
            ("throttle", "Throttle", 20, 35, 120), ("angle", "Angle", 110, 35, 80),
            ("position_x", "X", 20, 75, 80), ("position_y", "Y", width // 2, 75, 80),
            ("theta", "Angle", 20, 99, 80), ("fuel", "Fuel", width // 2, 99, 100),
            ("velocity_x", "X", 20, 140, 80), ("velocity_y", "Y", width // 2, 140, 80),
            ("speed", "D", 20, 160, 80), ("travel_angle", "A", width // 2, 160, 80),
            ("acceleration_x", "AccX", 20, 180, 80), ("acceleration_y", "AccY", width // 2, 180, 80),
            ("mass", "Mass", 20, 200, 120),
        ):
            item = MyLabel(panel, label)
            item.place(x=x, y=y, width=label_width)
            setattr(self, attr, item)
        for label, y in (("Controls", 11), ("Current status", 60), ("Velocity", 120)):
            tk.Label(panel, text=label, foreground="#404040").place(x=10, y=y)
        self.setDrawable(lander)

    def getDisplay(self):
        return self.preview

    def setDrawable(self, d):
        if self.preview is not None:
            self.preview.destroy()
        self.preview = Display(self, self.width, self.height // 3)
        self.preview.setDrawFPS(False)
        self.preview.setScale(2, 2)
        self.preview.setDrawInMiddle(True)
        self.preview.addDrawable(d)
        self.preview.setPreferredRefreshRate(30)
        self.preview.BACKGROUND_COLOR = "gray"
        self.preview.place(x=0, y=0)

    def start(self):
        self.preview.start()

    def update(self):
        self.setPilotOutput(self.lander.getThrottle(), self.lander.getTheta())
        self.setLanderStatus()

    def setPilotOutput(self, t, a):
        self.throttle.setValue(t)
        self.angle.setValue(a)

    def setLanderStatus(self):
        lander = self.lander
        self.position_x.setValue(lander.getPosition().getIntX())
        self.position_y.setValue(lander.getPosition().getIntY())
        self.theta.setValue(lander.getTheta())
        self.velocity_x.setValue(lander.getVelocity().getX())
        self.velocity_y.setValue(lander.getVelocity().getY())
        self.speed.setValue(lander.getVelocity().getDistance())
        self.travel_angle.setValue(lander.getVelocity().getDegrees())
        self.acceleration_x.setValue(lander.getAcceleration().getX())
        self.acceleration_y.setValue(lander.getAcceleration().getY())
        self.fuel.setValue(lander.getFuel())
        self.mass.setValue(lander.getMass())


class Monitor:
    TITLE = "Robo Lander Simulator"

    def __init__(self, root, lander, map_ref):
        self.root = root
        root.title(self.TITLE)
        root.resizable(False, False)
        content = tk.Frame(root, padx=5, pady=5)
        content.pack()
        panel = tk.Frame(content)
        panel.pack()
        self.display = Display(panel, 700, 500)
        self.display.pack(side="left")
        self.info = Info(panel, 200, 500, lander)
        self.info.pack(side="left")
        self.console = Console(content, 900, 100)
        self.console.pack()
        self.setLander_Map(lander, map_ref)

    def refreshDrawables(self, lander, map_ref):
        self.info.lander = lander
        self.display.deleteDrawables()
        self.info.getDisplay().deleteDrawables()
        self.display.addDrawable(lander)
        self.display.addDrawables(map_ref.getLines())
        self.display.addDrawable(map_ref)
        self.info.setDrawable(lander)

    def setLander_Map(self, lander, map_ref):
        self.refreshDrawables(lander, map_ref)
        self.display.start()
        self.info.start()

    def getDisplay(self):
        return self.display

    def updateInfo(self, throttle, angle):
        self.info.update()

    def printConsoleMessage(self, message):
        self.console.addConsoleLine(message)

    def printErrorMessage(self, message):
        self.console.addErrorLine(message)
