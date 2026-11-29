import traceback
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog

from .misc import Line, V
from .paths import MAPS_DIR
from .simulator import Map


class MapMaker(tk.Canvas):
    TITLE = "Map Maker (commands c, s, l, p, g, n)"

    def __init__(self, root):
        super().__init__(root, width=700, height=500, background="black", highlightthickness=0)
        self.root = root
        self.folderLocation = str(MAPS_DIR) if MAPS_DIR.is_dir() else None
        self.x = self.y = 0
        self.points, self.lines = [], []
        self.sx, self.sy = 30, 30
        self.g = V(0, 10)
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
        if self.sx != -1 and self.sy != -1:
            self.create_oval(self.sx - 3, self.sy - 3, self.sx + 3, self.sy + 3, outline="red")
        self.create_text(5, 10, text=f"g={self.g.getIntX()},{-self.g.getIntY()}",
                         fill="red", anchor="sw")
        color = "#3f3f00"
        self.create_line(0, self.y, 700, self.y, fill=color)
        self.create_line(self.x, 0, self.x, 500, fill=color)
        xOffset = -45 if self.x > 650 else 2
        yOffset = 12 if self.y < 20 else -2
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
        if event.num == 1:
            self.points.append(V(event.x, event.y))
        elif event.num == 3:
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
                    m = Map(self.lines, self.g, self.sx, self.sy)
                    m.save(path)
                    self.folderLocation = str(Path(path).parent)
                except OSError as exc:
                    messagebox.showerror("Error", f"An error has occured while saving to {path}\n{exc}",
                                         parent=self)
                    traceback.print_exc()
        elif key == "l":
            path = filedialog.askopenfilename(parent=self, initialdir=self.folderLocation)
            if path:
                try:
                    m = Map.load(path)
                    self.lines = m.getLines()
                    self.points = []
                    self.sx, self.sy = m.getStarting_x(), m.getStarting_y()
                    self.g = m.getG()
                    self.paint()
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    messagebox.showerror("Error", f"An error has occured while loading {path}\n{exc}",
                                         parent=self)
                    traceback.print_exc()
        elif key == "p":
            self.sx, self.sy = self.x, self.y
            self.paint()
        elif key == "g":
            while True:
                word = simpledialog.askstring("Gravity", "Enter 2 float numbers for Gx(space)Gy (m/s^2)",
                                              parent=self)
                if word is None:
                    break
                try:
                    temp = word.split(" ")
                    self.g = V(float(temp[0]), -float(temp[1]))
                    self.paint()
                    break
                except (ValueError, IndexError):
                    messagebox.showerror("Error", "The string you enter is not a float number", parent=self)
        elif key == "n":
            self.sx, self.sy = 30, 30
            self.g = V(0, 10)
            self.lines, self.points = [], []
            self.paint()
