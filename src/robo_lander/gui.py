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
    def __init__(self, master, w, h):
        super().__init__(master, background="black", highlightthickness=0)
        self.drawables = []
        self.setSize(w, h)
        self.BACKGROUND_COLOR = "black"
        self.preferref_refresh_rate = 60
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

    def setPreferredRefreshRate(self, prr):
        self.preferref_refresh_rate = prr

    def getPreferredRefreshRate(self):
        return self.preferref_refresh_rate

    def addDrawable(self, d):
        self.drawables.append(d)

    def addDrawables(self, d):
        for t in d:
            self.addDrawable(t)

    def deleteDrawables(self):
        self.drawables = []

    def setSize(self, w, h):
        self.panel_width, self.panel_height = w, h
        self.configure(width=w, height=h)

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
        self.txtConsole = self.addTab(tabs, "Console", "black")
        self.txtErrors = self.addTab(tabs, "Errors", "red")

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

    def addConsoleMessage(self, s):
        self.append(self.txtConsole, s)

    def addErrorMessage(self, s):
        self.append(self.txtErrors, s)

    def append(self, text, s):
        text.configure(state="normal")
        text.insert("end", s)
        text.configure(state="disabled")
        text.see("end")
        self.update_idletasks()

    def addConsoleLine(self, s):
        self.addConsoleMessage("\n" + s)

    def addErrorLine(self, s):
        self.addErrorMessage("\n" + s)


class MyLabel(tk.Label):
    def __init__(self, master, text):
        super().__init__(master, text=text + ": __", anchor="w")
        self.label = text

    def setValue(self, v):
        self.configure(text=f"{self.label}: {v:.2f}")


class Info(tk.Frame):
    def __init__(self, master, w, h, lander):
        super().__init__(master, width=w, height=h)
        self.width, self.height = w, h
        self.lander_ref = lander
        self.disp = None
        panel = tk.Frame(self)
        panel.place(x=0, y=h // 3, width=w, height=2 * h // 3)
        for attr, label, x, y, width in (
            ("throttle", "Throttle", 20, 35, 120), ("angle", "Angle", 110, 35, 80),
            ("posx", "X", 20, 75, 80), ("posy", "Y", w // 2, 75, 80),
            ("theta", "Angle", 20, 99, 80), ("fuel", "Fuel", w // 2, 99, 100),
            ("vx", "X", 20, 140, 80), ("vy", "Y", w // 2, 140, 80),
            ("vd", "D", 20, 160, 80), ("va", "A", w // 2, 160, 80),
            ("ax", "AccX", 20, 180, 80), ("ay", "AccY", w // 2, 180, 80),
            ("mass", "Mass", 20, 200, 120),
        ):
            item = MyLabel(panel, label)
            item.place(x=x, y=y, width=width)
            setattr(self, attr, item)
        for label, y in (("Contols", 11), ("Current status", 60), ("Velocity", 120)):
            tk.Label(panel, text=label, foreground="#404040").place(x=10, y=y)
        self.setDrawable(lander)

    def getDisplay(self):
        return self.disp

    def setDrawable(self, d):
        if self.disp is not None:
            self.disp.destroy()
        self.disp = Display(self, self.width, self.height // 3)
        self.disp.setDrawFPS(False)
        self.disp.setScale(2, 2)
        self.disp.setDrawInMiddle(True)
        self.disp.addDrawable(d)
        self.disp.setPreferredRefreshRate(30)
        self.disp.BACKGROUND_COLOR = "gray"
        self.disp.place(x=0, y=0)

    def start(self):
        self.disp.start()

    def update(self):
        self.setPilotOutput(self.lander_ref.getThrottle(), self.lander_ref.getTheta())
        self.setLanderStatus()

    def setPilotOutput(self, t, a):
        self.throttle.setValue(t)
        self.angle.setValue(a)

    def setLanderStatus(self):
        lander = self.lander_ref
        self.posx.setValue(lander.getPos().getIntX())
        self.posy.setValue(lander.getPos().getIntY())
        self.theta.setValue(lander.getTheta())
        self.vx.setValue(lander.getVel().getX())
        self.vy.setValue(lander.getVel().getY())
        self.vd.setValue(lander.getVel().getDistance())
        self.va.setValue(lander.getVel().getDegrees())
        self.ax.setValue(lander.getAcc().getX())
        self.ay.setValue(lander.getAcc().getY())
        self.fuel.setValue(lander.getFuel())
        self.mass.setValue(lander.phy.getMass())


class Monitor:
    TITLE = "Robo Lander Simulator"

    def __init__(self, root, lander, m):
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
        self.setLander_Map(lander, m)

    def refreshDrawables(self, lander, m):
        self.info.lander_ref = lander
        self.display.deleteDrawables()
        self.info.getDisplay().deleteDrawables()
        self.display.addDrawable(lander)
        self.display.addDrawables(m.getLines())
        self.display.addDrawable(m)
        self.info.setDrawable(lander)

    def setLander_Map(self, lander, m):
        self.refreshDrawables(lander, m)
        self.display.start()
        self.info.start()

    def getDisplay(self):
        return self.display

    def updateInfo(self, thr, an):
        self.info.update()

    def printConsoleMessage(self, s):
        self.console.addConsoleLine(s)

    def printErrorMessage(self, s):
        self.console.addErrorLine(s)
