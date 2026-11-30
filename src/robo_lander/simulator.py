import time
from concurrent.futures import Future
from queue import Empty, SimpleQueue
from threading import Thread

from .collision import CollisionDetector
from .constants import MILLISECONDS_PER_SECOND, NANOSECONDS_PER_MILLISECOND
from .engine import Engine, StepEvent
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .sprites import load_collision_pixels
from .timeline import TimelineLogger


class Simulator:
    KEY_TABLE_SIZE = 256
    MANUAL_THROTTLE_REQUEST = 100

    def __init__(self, map_ref, root, *, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None, load_cached=True,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        from .gui import Monitor
        from .player import Pilot

        self.map = map_ref
        if timeline_logger is not None and output_path is not None:
            raise ValueError("Supply either a timeline logger or an output path")
        self.timeline_logger = (
            timeline_logger if timeline_logger is not None else TimelineLogger.for_map(map_ref.name, output_path)
        )
        self.simulation_time = 0
        self.settings = settings if settings is not None else SimulatorSettings.from_toml()
        self.lander_settings = lander_settings if lander_settings is not None else LanderSettings.from_toml()
        physics_settings = physics_settings if physics_settings is not None else LanderPhysicsSettings.from_toml()
        self.dt = 0
        self.paused = True
        self.keys = [False] * self.KEY_TABLE_SIZE
        gravity = map_ref.getGravity()
        physics = LanderPhysics(physics_settings.vehicle_mass, V(0, 0), gravity, settings=physics_settings)
        self.lander = Lander(
            map_ref.getStartingX(), map_ref.getStartingY(), gravity.getY(),
            self.settings.initial_fuel, physics,
            collision_pixels=load_collision_pixels(self.lander_settings),
            settings=self.lander_settings,
        )
        self.engine = Engine(map_ref, self.lander, settings=self.settings, collision_detector=collision_detector)
        self.monitor = Monitor(root, self.lander, map_ref)
        self.monitor.updateCollision(self.engine.refresh_collision())
        root.bind("<KeyPress>", self.keyPressed)
        root.bind("<KeyRelease>", self.keyReleased)
        root.bind("<Destroy>", self.closeTimeline, add="+")
        root.focus_set()
        self.monitor.updateInfo(self.lander.getThrottle(), self.lander.getTheta())
        self.player = None
        root.title(Monitor.TITLE + "  PLANNING ROUTE")
        messages = SimpleQueue()
        planned = Future()

        def plan_route():
            try:
                player = Pilot(map_ref, messages.put, lander_settings=self.lander_settings, load_cached=load_cached)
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
        self.player.report = self.monitor.printConsoleMessage
        minimap = self.player.path_planner.minimap
        self.plannerWindow = None
        if minimap is not None:
            from .gui import DisplayImage

            self.plannerWindow = DisplayImage(minimap, root)
        root.title(self.monitor.TITLE + "  PAUSED")
        self.monitor.printConsoleMessage("Press R to start the simulation.")
        root.after_idle(root.lift)
        root.after_idle(root.focus_set)
        self.startSimulation()

    def startSimulation(self):
        try:
            self.timeline_logger.start(self.engine.snapshot())
        except (OSError, ValueError) as exc:
            self.player = None
            self.monitor.printErrorMessage(f"Could not start timeline: {exc}")
            return
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.monitor.root.after(0, self.step)

    def closeTimeline(self, event):
        if event.widget is self.monitor.root:
            self.timeline_logger.close()

    def step(self):
        now = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.dt = (now - self.last_step_time) / MILLISECONDS_PER_SECOND
        self.last_step_time = now
        if not self.paused:
            action = self.player.control(self.engine.snapshot(), self.dt)
            result = self.engine.step(action, self.dt)
            self.simulation_time += self.dt
            self.timeline_logger.record(action, result, self.simulation_time)
            self.monitor.updateInfo(result.state.throttle, result.state.angle)
            self.monitor.updateCollision(self.engine.last_collision)
            for event in result.events:
                if event == StepEvent.LANDED:
                    self.monitor.printConsoleMessage("YOU LANDED SUCCESSFULLY")
                elif event == StepEvent.CRASHED:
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
            self.monitor.updateCollision(self.engine.refresh_collision())
            self.monitor.root.title(self.monitor.TITLE + "  PAUSED")
            self.paused = True

    def keyReleased(self, event):
        key = event.char.lower()
        if len(key) == 1 and ord(key) < len(self.keys):
            self.keys[ord(key)] = False
