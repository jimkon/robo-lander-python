import traceback
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog

from ..core.constants import MAP_HEIGHT, MAP_WIDTH
from ..utils.geometry import Line, V
from ..utils.paths import MAPS_DIR
from ..maps.model import Map


class MapMaker(tk.Canvas):
    DEFAULT_SPAWN = (30, 30)
    DEFAULT_GRAVITY = (0, 10)
    HIDDEN_SPAWN_COORDINATE = -1
    SPAWN_MARKER_RADIUS = 3
    GRAVITY_LABEL_POSITION = (5, 10)
    CURSOR_LABEL_RIGHT_MARGIN = 50
    CURSOR_LABEL_TOP_MARGIN = 20
    CURSOR_LABEL_LEFT_OFFSET = -45
    CURSOR_LABEL_BELOW_OFFSET = 12
    LEFT_MOUSE_BUTTON = 1
    RIGHT_MOUSE_BUTTON = 3
    TITLE = "Map Maker (commands c, s, l, p, g, n)"

    def __init__(self, root):
        super().__init__(root, width=MAP_WIDTH, height=MAP_HEIGHT, background="black", highlightthickness=0)
        self.root = root
        self.folderLocation = str(MAPS_DIR) if MAPS_DIR.is_dir() else None
        self.x = self.y = 0
        self.points, self.lines = [], []
        self.start_x, self.start_y = self.DEFAULT_SPAWN
        self.gravity = V(*self.DEFAULT_GRAVITY)
        root.title(self.TITLE)
        root.resizable(False, False)
        self.pack()
        self.bind("<ButtonPress>", self.mousePressed)
        self.bind("<Motion>", self.mouseMoved)
        root.bind("<KeyPress>", self.keyTyped)
        self.focus_set()
        self.paint()

    def paint(self):
        self.delete("all")
        if len(self.points) == 1:
            x, y = self.points[0].getIntX(), self.points[0].getIntY()
            self.create_rectangle(x, y, x + 1, y + 1, outline="", fill="red")
        for line in self.lines:
            self.drawPoints(line.getPoints(), "blue", "white")
        self.drawPoints(self.points, "cyan", "#404040")
        if self.HIDDEN_SPAWN_COORDINATE not in (self.start_x, self.start_y):
            radius = self.SPAWN_MARKER_RADIUS
            self.create_oval(self.start_x - radius, self.start_y - radius,
                             self.start_x + radius, self.start_y + radius, outline="red")
        self.create_text(*self.GRAVITY_LABEL_POSITION, text=f"g={self.gravity.getIntX()},{-self.gravity.getIntY()}",
                         fill="red", anchor="sw")
        color = "#3f3f00"
        self.create_line(0, self.y, MAP_WIDTH, self.y, fill=color)
        self.create_line(self.x, 0, self.x, MAP_HEIGHT, fill=color)
        xOffset = self.CURSOR_LABEL_LEFT_OFFSET if self.x > MAP_WIDTH - self.CURSOR_LABEL_RIGHT_MARGIN else 2
        yOffset = self.CURSOR_LABEL_BELOW_OFFSET if self.y < self.CURSOR_LABEL_TOP_MARGIN else -2
        self.create_text(self.x + xOffset, self.y + yOffset, text=f"{self.x},{self.y}",
                         fill=color, anchor="sw")

    def drawPoints(self, points, horizontal, other):
        for i in range(len(points) - 1):
            p1, p2 = points[i], points[i + 1]
            y1, y2 = p1.getIntY(), p2.getIntY()
            self.create_line(p1.getIntX(), y1, p2.getIntX(), y2,
                             fill=horizontal if y1 == y2 else other)

    def mousePressed(self, event):
        self.focus_set()
        if event.num == self.LEFT_MOUSE_BUTTON:
            self.points.append(V(event.x, event.y))
        elif event.num == self.RIGHT_MOUSE_BUTTON:
            if self.points:
                self.points.pop()
        else:
            if len(self.points) > 1:
                self.lines.append(Line(self.points))
            else:
                messagebox.showerror("Error", "You cant add line with less than 2 points", parent=self)
            self.points = []
        self.paint()

    def mouseMoved(self, event):
        self.x, self.y = event.x, event.y
        self.paint()

    def keyTyped(self, event):
        key = event.char.lower()
        if key == "c":
            self.root.destroy()
        elif key == "s":
            path = filedialog.asksaveasfilename(parent=self, initialdir=self.folderLocation)
            if path:
                try:
                    if len(self.points) > 1:
                        self.lines.append(Line(self.points))
                    map_to_save = Map(self.lines, self.gravity, self.start_x, self.start_y)
                    map_to_save.save(path)
                    self.folderLocation = str(Path(path).parent)
                except OSError as exc:
                    messagebox.showerror("Error", f"An error has occured while saving to {path}\n{exc}",
                                         parent=self)
                    traceback.print_exc()
        elif key == "l":
            path = filedialog.askopenfilename(parent=self, initialdir=self.folderLocation)
            if path:
                try:
                    loaded_map = Map.load(path)
                    self.lines = loaded_map.getLines()
                    self.points = []
                    self.start_x, self.start_y = loaded_map.getStartingX(), loaded_map.getStartingY()
                    self.gravity = loaded_map.getGravity()
                    self.paint()
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    messagebox.showerror("Error", f"An error has occured while loading {path}\n{exc}",
                                         parent=self)
                    traceback.print_exc()
        elif key == "p":
            self.start_x, self.start_y = self.x, self.y
            self.paint()
        elif key == "g":
            while True:
                word = simpledialog.askstring("Gravity", "Enter 2 float numbers for Gx(space)Gy (m/s^2)",
                                              parent=self)
                if word is None:
                    break
                try:
                    components = word.split(" ")
                    self.gravity = V(float(components[0]), -float(components[1]))
                    self.paint()
                    break
                except (ValueError, IndexError):
                    messagebox.showerror("Error", "The string you enter is not a float number", parent=self)
        elif key == "n":
            self.start_x, self.start_y = self.DEFAULT_SPAWN
            self.gravity = V(*self.DEFAULT_GRAVITY)
            self.lines, self.points = [], []
            self.paint()

