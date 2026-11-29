from robo_lander.misc import V, java_divide


class Physics:
    pass


class LanderPhysics(Physics):
    VEHICLE_MASS = 1
    fuel_mass = 0

    def __init__(self, initial_mass, initial_velocity, gravity):
        self.vehicle_mass = self.VEHICLE_MASS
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
        LanderPhysics.fuel_mass = fuel_mass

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
