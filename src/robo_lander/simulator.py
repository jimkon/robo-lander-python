import time
from concurrent.futures import Future
from queue import Empty, SimpleQueue
from threading import Thread

from .constants import MILLISECONDS_PER_SECOND, NANOSECONDS_PER_MILLISECOND
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .settings import get_settings


_SIMULATOR_SETTINGS = get_settings()["simulator"]


class Player:
    def __init__(self, lander_ref, map_ref, monitor_ref):
        self.throttle, self.theta = 0, Lander.UPRIGHT_ANGLE
        self.lander, self.map, self.monitor = lander_ref, map_ref, monitor_ref

    def control(self, dt):
        raise NotImplementedError

    def getThrottle(self):
        return self.throttle

    def getTheta(self):
        return self.theta

    def printConsoleMessage(self, message):
        self.monitor.printConsoleMessage(message)

    def printErrorMessage(self, message):
        self.monitor.printErrorMessage(message)


class Simulator:
    INITIAL_FUEL = _SIMULATOR_SETTINGS["INITIAL_FUEL"]
    RESET_FUEL = _SIMULATOR_SETTINGS["RESET_FUEL"]
    KEY_TABLE_SIZE = 256
    PLANNING_POLL_MS = _SIMULATOR_SETTINGS["PLANNING_POLL_MS"]
    RUNNING_STEP_DELAY_MS = _SIMULATOR_SETTINGS["RUNNING_STEP_DELAY_MS"]
    PAUSED_STEP_DELAY_MS = _SIMULATOR_SETTINGS["PAUSED_STEP_DELAY_MS"]
    LANDING_ANGLE_TOLERANCE = _SIMULATOR_SETTINGS["LANDING_ANGLE_TOLERANCE"]
    LANDING_SPEED_LIMIT = _SIMULATOR_SETTINGS["LANDING_SPEED_LIMIT"]
    MANUAL_THROTTLE_REQUEST = 100

    def __init__(self, map_ref, root):
        from .gui import Monitor
        from .player import Pilot

        self.map = map_ref
        self.dt = 0
        self.paused = True
        self.keys = [False] * self.KEY_TABLE_SIZE
        self.lander = Lander(map_ref.getStartingX(), map_ref.getStartingY(), map_ref.getGravity().getY(),
                             self.INITIAL_FUEL, LanderPhysics(LanderPhysics.VEHICLE_MASS, V(0, 0), map_ref.getGravity()), root)
        map_ref.checkCollision(self.lander.getCollisionPoints())
        self.monitor = Monitor(root, self.lander, map_ref)
        root.bind("<KeyPress>", self.keyPressed)
        root.bind("<KeyRelease>", self.keyReleased)
        root.focus_set()
        self.monitor.updateInfo(self.lander.getThrottle(), self.lander.getTheta())
        self.player = None
        root.title(Monitor.TITLE + "  PLANNING ROUTE")
        messages = SimpleQueue()
        planned = Future()

        def plan_route():
            try:
                player = Pilot(self.lander, map_ref, self.monitor, messages.put)
            except Exception as exc:
                planned.set_exception(exc)
            else:
                planned.set_result(player)

        Thread(target=plan_route, daemon=True).start()
        root.after(self.PLANNING_POLL_MS, self.finishPlanning, messages, planned)

    def finishPlanning(self, messages, planned):
        done = planned.done()
        while True:
            try:
                message = messages.get_nowait()
            except Empty:
                break
            self.monitor.printConsoleMessage(message)
        root = self.monitor.root
        if not done:
            root.after(self.PLANNING_POLL_MS, self.finishPlanning, messages, planned)
            return
        try:
            self.player = planned.result()
        except Exception as exc:
            root.title(self.monitor.TITLE + "  ROUTE PLANNING FAILED")
            self.monitor.printConsoleMessage("Route planning failed. See Errors for details.")
            self.monitor.printErrorMessage(f"{type(exc).__name__}: {exc}")
            return
        self.plannerWindow = self.player.path_planner.showMap(root)
        root.title(self.monitor.TITLE + "  PAUSED")
        self.monitor.printConsoleMessage("Press R to start the simulation.")
        root.after_idle(root.lift)
        root.after_idle(root.focus_set)
        self.startSimulation()

    def startSimulation(self):
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.monitor.root.after(0, self.step)

    def step(self):
        now = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.dt = (now - self.last_step_time) / MILLISECONDS_PER_SECOND
        self.last_step_time = now
        if not self.paused:
            self.player.control(self.dt)
            self.lander.setThrottle(self.player.getThrottle(), self.dt)
            self.lander.setTheta(self.player.getTheta(), self.dt)
            self.lander.move(self.dt)
            self.monitor.updateInfo(self.lander.getThrottle(), self.lander.getTheta())
            if self.map.checkCollision(self.lander.getCollisionPoints()):
                if (abs(self.lander.getTheta() - Lander.UPRIGHT_ANGLE) < self.LANDING_ANGLE_TOLERANCE
                        and self.lander.getVelocity().getDistance() < self.LANDING_SPEED_LIMIT
                        and self.map.checkIfClosestLineIsHorizontal()):
                    self.monitor.printConsoleMessage("YOU LANDED SUCCESSFULLY")
                else:
                    self.monitor.printConsoleMessage("YOU CRASHED")
                self.paused = True
        self.monitor.root.after(self.PAUSED_STEP_DELAY_MS if self.paused else self.RUNNING_STEP_DELAY_MS,
                                self.step)

    def keyAction(self):
        if self.keys[ord("w")]:
            self.lander.setThrottle(self.MANUAL_THROTTLE_REQUEST, self.dt)
        elif self.keys[ord("s")]:
            self.lander.setThrottle(-self.MANUAL_THROTTLE_REQUEST, self.dt)
        else:
            self.lander.setThrottle(0, self.dt)
        if self.keys[ord("a")]:
            self.lander.setTheta(Lander.UPRIGHT_ANGLE - Lander.MAX_ABS_ANGLE, self.dt)
        elif self.keys[ord("d")]:
            self.lander.setTheta(Lander.UPRIGHT_ANGLE + Lander.MAX_ABS_ANGLE, self.dt)
        else:
            self.lander.setTheta(self.lander.getTheta(), self.dt)

    def keyPressed(self, event):
        if self.player is None:
            return
        key = event.char.lower()
        if len(key) == 1 and ord(key) < len(self.keys):
            self.keys[ord(key)] = True
        if self.keys[ord("p")] and not self.paused:
            self.monitor.root.title(self.monitor.TITLE + "  PAUSED")
            self.monitor.printConsoleMessage("PAUSE")
            self.paused = True
        if self.keys[ord("r")] and self.paused:
            self.monitor.printConsoleMessage("UNPAUSE")
            self.monitor.root.title(self.monitor.TITLE)
            self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
            self.paused = False
        if self.keys[ord("n")]:
            self.lander.setPosition(V(self.map.getStartingX(), self.map.getStartingY()))
            self.lander.setTheta(Lander.UPRIGHT_ANGLE, Lander.APPLY_IMMEDIATELY)
            self.lander.setFuel(self.RESET_FUEL)
            self.lander.setIdle()
            self.lander.setThrottle(0, Lander.APPLY_IMMEDIATELY)
            self.map.checkCollision(self.lander.getCollisionPoints())
            self.monitor.root.title(self.monitor.TITLE + "  PAUSED")
            self.paused = True

    def keyReleased(self, event):
        key = event.char.lower()
        if len(key) == 1 and ord(key) < len(self.keys):
            self.keys[ord(key)] = False
