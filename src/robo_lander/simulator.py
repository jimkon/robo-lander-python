import math
import time
from abc import ABC, abstractmethod
from concurrent.futures import Future
from queue import Empty, SimpleQueue
from threading import Thread

from .collision import CollisionDetector
from .constants import MILLISECONDS_PER_SECOND, NANOSECONDS_PER_MILLISECOND
from .engine import Engine, StepEvent, StepResult
from .landers import Lander
from .misc import V
from .physics import LanderPhysics
from .player import Pilot
from .settings import LanderPhysicsSettings, LanderSettings, SimulatorSettings
from .sprites import load_collision_pixels
from .timeline import TimelineLogger


DEFAULT_STEP_SECONDS = 0.01
DEFAULT_MAX_STEPS = 30_000


class BaseSimulator(ABC):
    """Shared flight and recording lifecycle for simulator runners."""

    def __init__(self, map_ref, *, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        if timeline_logger is not None and output_path is not None:
            raise ValueError("Supply either a timeline logger or an output path")
        self.map = map_ref
        self.timeline_logger = (
            timeline_logger if timeline_logger is not None else TimelineLogger.for_map(map_ref.name, output_path)
        )
        self.settings = settings if settings is not None else SimulatorSettings.from_toml()
        self.lander_settings = lander_settings if lander_settings is not None else LanderSettings.from_toml()
        physics_settings = physics_settings if physics_settings is not None else LanderPhysicsSettings.from_toml()
        gravity = map_ref.getGravity()
        physics = LanderPhysics(physics_settings.vehicle_mass, V(0, 0), gravity, settings=physics_settings)
        self.lander = Lander(
            map_ref.getStartingX(), map_ref.getStartingY(), gravity.getY(),
            self.settings.initial_fuel, physics,
            collision_pixels=load_collision_pixels(self.lander_settings),
            settings=self.lander_settings,
        )
        self.engine = Engine(map_ref, self.lander, settings=self.settings, collision_detector=collision_detector)
        self.player = None
        self.steps = 0
        self.simulation_time = 0.0
        self.last_result: StepResult | None = None
        self._recording_started = False
        self._closed = False

    def _start_recording(self):
        if not self._recording_started:
            self.timeline_logger.start(self.engine.snapshot())
            self._recording_started = True

    def step(self) -> StepResult | None:
        """Advance one flight step, or return None when the runner is paused."""
        if self._closed:
            raise RuntimeError("The simulation is closed")
        timing = self._next_step_timing()
        if timing is None:
            return None
        if self.player is None:
            raise RuntimeError("The player is still planning its route")
        dt, simulation_time = timing
        self._start_recording()
        action = self.player.control(self.engine.snapshot(), dt)
        result = self.engine.step(action, dt)
        self.timeline_logger.record(action, result, simulation_time)
        self.steps += 1
        self.simulation_time = simulation_time
        self.last_result = result
        return result

    @abstractmethod
    def _next_step_timing(self) -> tuple[float, float] | None:
        """Return the next delta and cumulative simulation time in seconds."""
        raise NotImplementedError

    @abstractmethod
    def run(self):
        """Run the simulation using this runner's scheduling strategy."""
        raise NotImplementedError

    def close(self):
        """Finalize the session's timeline."""
        if not self._closed:
            self._closed = True
            self.timeline_logger.close()


class HeadlessSimulator(BaseSimulator):
    """Advance a flight at a fixed time step without a window."""

    def __init__(self, map_ref, *, dt=DEFAULT_STEP_SECONDS, max_steps=DEFAULT_MAX_STEPS,
                 load_cached=True, report=print, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be a positive, finite number of seconds")
        if max_steps < 1:
            raise ValueError("max_steps must be at least 1")
        super().__init__(
            map_ref, settings=settings, lander_settings=lander_settings, physics_settings=physics_settings,
            collision_detector=collision_detector, timeline_logger=timeline_logger, output_path=output_path,
        )
        self.dt = dt
        self.max_steps = max_steps
        self.player = Pilot(map_ref, report, lander_settings=self.lander_settings, load_cached=load_cached)

    def _next_step_timing(self):
        return self.dt, (self.steps + 1) * self.dt

    def run(self):
        try:
            while self.steps < self.max_steps and not (self.last_result and self.last_result.events):
                self.step()
            if self.last_result and self.last_result.events:
                return self.last_result.events[0]
            return "step_limit"
        finally:
            self.close()


class TkSimulator(BaseSimulator):
    KEY_TABLE_SIZE = 256
    MANUAL_THROTTLE_REQUEST = 100

    def __init__(self, map_ref, root, *, settings: SimulatorSettings | None = None,
                 lander_settings: LanderSettings | None = None,
                 physics_settings: LanderPhysicsSettings | None = None, load_cached=True,
                 collision_detector: CollisionDetector | None = None,
                 timeline_logger: TimelineLogger | None = None, output_path=None):
        from .gui import Monitor

        super().__init__(
            map_ref, settings=settings, lander_settings=lander_settings, physics_settings=physics_settings,
            collision_detector=collision_detector, timeline_logger=timeline_logger, output_path=output_path,
        )
        self.dt = 0
        self.paused = True
        self.keys = [False] * self.KEY_TABLE_SIZE
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.monitor = Monitor(root, self.lander, map_ref)
        self.monitor.updateCollision(self.engine.refresh_collision())
        root.bind("<KeyPress>", self.keyPressed)
        root.bind("<KeyRelease>", self.keyReleased)
        root.bind("<Destroy>", self.closeTimeline, add="+")
        root.focus_set()
        self.monitor.updateInfo(self.lander.getThrottle(), self.lander.getTheta())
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
            self._start_recording()
        except (OSError, ValueError) as exc:
            self.player = None
            self.monitor.printErrorMessage(f"Could not start timeline: {exc}")
            return
        self.last_step_time = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.monitor.root.after(0, self._tick)

    def closeTimeline(self, event):
        if event.widget is self.monitor.root:
            self.close()

    def run(self):
        try:
            self.monitor.root.mainloop()
        finally:
            self.close()

    def _next_step_timing(self):
        now = time.monotonic_ns() // NANOSECONDS_PER_MILLISECOND
        self.dt = (now - self.last_step_time) / MILLISECONDS_PER_SECOND
        self.last_step_time = now
        if self.paused:
            return None
        return self.dt, self.simulation_time + self.dt

    def step(self):
        result = super().step()
        if result is not None:
            self.monitor.updateInfo(result.state.throttle, result.state.angle)
            self.monitor.updateCollision(self.engine.last_collision)
            for event in result.events:
                if event == StepEvent.LANDED:
                    self.monitor.printConsoleMessage("YOU LANDED SUCCESSFULLY")
                elif event == StepEvent.CRASHED:
                    self.monitor.printConsoleMessage("YOU CRASHED")
                self.paused = True
        return result

    def _tick(self):
        if self._closed:
            return
        self.step()
        delay = self.settings.paused_step_delay_ms if self.paused else self.settings.running_step_delay_ms
        self.monitor.root.after(delay, self._tick)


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
