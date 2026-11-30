from robo_lander.utils.geometry import V, java_divide
from robo_lander.settings import LanderPhysicsSettings


class Physics:
    pass


class LanderPhysics(Physics):
    def __init__(self, initial_mass, initial_velocity, gravity, *,
                 settings: LanderPhysicsSettings | None = None):
        self.settings = settings if settings is not None else LanderPhysicsSettings.from_toml()
        self.vehicle_mass = self.settings.vehicle_mass
        self.fuel_mass = self.settings.fuel_mass
        self.fuel = 0
        self.mass = initial_mass
        self.velocity = initial_velocity
        self.gravity = gravity
        self.acceleration = V(0, 0)
        self.dt = 0

    def getAcceleration(self):
        return self.acceleration

    def getFuel(self):
        return self.fuel

    def setFuel(self, fuel):
        self.fuel = fuel

    def setFuelMass(self, fuel_mass):
        self.fuel_mass = fuel_mass

    def computeDisplacement(self, thrust, dt):
        if dt == 0:
            return V(0, 0)
        self.mass = self.vehicle_mass + self.fuel * self.fuel_mass
        self.acceleration = self.gravity.add(thrust.mult(java_divide(1, self.mass)))
        velocity_change = self.acceleration.mult(dt)
        self.velocity = self.velocity.add(velocity_change)
        fuel_consumption = thrust.getDistance() * dt
        self.fuel -= fuel_consumption
        return self.velocity.mult(dt)

    def getMass(self):
        return self.mass

    def setMass(self, mass):
        self.mass = mass

    def getVelocity(self):
        return self.velocity

    def setVelocity(self, velocity):
        self.velocity = velocity

