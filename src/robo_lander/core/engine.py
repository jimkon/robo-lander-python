from dataclasses import dataclass
from enum import StrEnum

from .collision import BoxCollisionDetector, CollisionDetector, CollisionResult, HashMapCollisionDetector
from .landers import Lander
from ..maps.model import Map
from ..settings import SimulatorSettings


@dataclass(frozen=True, slots=True)
class FlightAction:
    """Requested throttle and thrust angle in degrees."""

    throttle: float
    angle: float


@dataclass(frozen=True, slots=True)
class TurnRateAction:
    """Requested throttle and turn rate in degrees per second."""

    throttle: float
    angle_rate: float


@dataclass(frozen=True, slots=True)
class FlightState:
    """One snapshot of the lander's position, motion, and applied controls."""

    position: tuple[float, float]
    velocity: tuple[float, float]
    acceleration: tuple[float, float]
    throttle: float
    angle: float
    fuel: float
    mass: float


class StepEvent(StrEnum):
    LANDED = "landed"
    CRASHED = "crashed"


@dataclass(frozen=True, slots=True)
class StepResult:
    """Flight state after the step and any events that occurred during it."""

    state: FlightState
    events: tuple[StepEvent, ...] = ()


class Engine:
    def __init__(
        self,
        map_ref: Map,
        lander: Lander,
        *,
        settings: SimulatorSettings | None = None,
        collision_detector: CollisionDetector | None = None,
    ):
        self.map = map_ref
        self.lander = lander
        self.settings = settings if settings is not None else SimulatorSettings.from_toml()
        self.collision_detector = collision_detector if collision_detector is not None else HashMapCollisionDetector(map_ref, lander)
        self.last_collision: CollisionResult | None = None

    def refresh_collision(self) -> CollisionResult:
        """Check the current pose without advancing physics."""
        collision_points = self.lander.compute_world_collision_points()
        self.last_collision = self.collision_detector.detect(self.map, collision_points)
        return self.last_collision

    def step(self, action: FlightAction | TurnRateAction, dt: float) -> StepResult:
        """Apply an action, advance by dt seconds, and classify any contact."""
        lander = self.lander
        lander.setThrottle(action.throttle)
        if isinstance(action, TurnRateAction):
            lander.setThetaRate(action.angle_rate)
        else:
            lander.setTheta(action.angle)
        lander.step(dt)

        events = ()
        collision = self.refresh_collision()
        if collision.contact:
            landed = (
                abs(lander.getTheta() - lander.settings.upright_angle)
                < self.settings.landing_angle_tolerance
                and lander.getVelocity().getDistance() < self.settings.landing_speed_limit
                and collision.is_horizontal
            )
            events = (StepEvent.LANDED if landed else StepEvent.CRASHED,)

        return StepResult(state=self.snapshot(), events=events)

    def snapshot(self) -> FlightState:
        """Capture the current state without advancing the simulation."""
        lander = self.lander
        position = lander.getPosition()
        velocity = lander.getVelocity()
        acceleration = lander.getAcceleration()
        return FlightState(
            position=(position.getX(), position.getY()),
            velocity=(velocity.getX(), velocity.getY()),
            acceleration=(acceleration.getX(), acceleration.getY()),
            throttle=lander.getThrottle(),
            angle=lander.getTheta(),
            fuel=lander.getFuel(),
            mass=lander.getMass(),
        )



