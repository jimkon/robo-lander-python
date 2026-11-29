import time
from concurrent.futures import Future
from queue import Empty, SimpleQueue
from threading import Thread

from .constants import MILLISECONDS_PER_SECOND, NANOSECONDS_PER_MILLISECOND
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings


class Player:
    def __init__(self, lander_ref, map_ref, monitor_ref):
        self.throttle, self.theta = 0, lander_ref.settings.upright_angle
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
    KEY_TABLE_SIZE = 256
    MANUAL_THROTTLE_REQUEST = 100

    def __init__(self, map_ref, root, *, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None):
        from .gui import Monitor
        from .player import Pilot

        self.map = map_ref
        self.settings = settings if settings is not None else SimulatorSettings.from_toml()
        self.lander_settings = lander_settings if lander_settings is not None else LanderSettings.from_toml()
        physics_settings = physics_settings if physics_settings is not None else LanderPhysicsSettings.from_toml()
        self.dt = 0
        self.paused = True
        self.keys = [False] * self.KEY_TABLE_SIZE
        gravity = map_ref.getGravity()
        physics = LanderPhysics(physics_settings.vehicle_mass, V(0, 0), gravity, settings=physics_settings)
        self.lander = Lander(map_ref.getStartingX(), map_ref.getStartingY(), gravity.getY(),
                             self.settings.initial_fuel, physics, root, settings=self.lander_settings)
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
        root.after(self.settings.planning_poll_ms, self.finishPlanning, messages, planned)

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
            root.after(self.settings.planning_poll_ms, self.finishPlanning, messages, planned)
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
                if (abs(self.lander.getTheta() - self.lander_settings.upright_angle) < self.settings.landing_angle_tolerance
                        and self.lander.getVelocity().getDistance() < self.settings.landing_speed_limit
                        and self.map.checkIfClosestLineIsHorizontal()):
                    self.monitor.printConsoleMessage("YOU LANDED SUCCESSFULLY")
                else:
                    self.monitor.printConsoleMessage("YOU CRASHED")
                self.paused = True
        self.monitor.root.after(self.settings.paused_step_delay_ms if self.paused else self.settings.running_step_delay_ms,
                                self.step)

    def keyAction(self):
        if self.keys[ord("w")]:
            self.lander.setThrottle(self.MANUAL_THROTTLE_REQUEST, self.dt)
        elif self.keys[ord("s")]:
            self.lander.setThrottle(-self.MANUAL_THROTTLE_REQUEST, self.dt)
        else:
            self.lander.setThrottle(0, self.dt)
        if self.keys[ord("a")]:
            self.lander.setTheta(self.lander_settings.upright_angle - self.lander_settings.max_abs_angle, self.dt)
        elif self.keys[ord("d")]:
            self.lander.setTheta(self.lander_settings.upright_angle + self.lander_settings.max_abs_angle, self.dt)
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
            self.lander.setTheta(self.lander_settings.upright_angle, self.lander_settings.apply_immediately)
            self.lander.setFuel(self.settings.reset_fuel)
            self.lander.setIdle()
            self.lander.setThrottle(0, self.lander_settings.apply_immediately)
            self.map.checkCollision(self.lander.getCollisionPoints())
            self.monitor.root.title(self.monitor.TITLE + "  PAUSED")
            self.paused = True

    def keyReleased(self, event):
        key = event.char.lower()
        if len(key) == 1 and ord(key) < len(self.keys):
            self.keys[ord(key)] = False
