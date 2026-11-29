from robo_lander.misc import V, java_divide


class Physics:
    pass


class LanderPhysics(Physics):
    fuelMass = 0

    def __init__(self, m, vel0, g):
        self.vehMass = 1
        self.fuel = 0
        self.mass = m
        self.vel = vel0
        self.g = g
        self.acc = V(0, 0)
        self.dt = 0

    def getAcc(self):
        return self.acc

    def getFuel(self):
        return self.fuel

    def setFuel(self, fuel):
        self.fuel = fuel

    def setFuelMass(self, d):
        LanderPhysics.fuelMass = d

    def computeDPos(self, throttleForce, dt):
        if dt == 0:
            return V(0, 0)
        self.mass = self.vehMass + self.fuel * self.fuelMass
        self.acc = self.g.add(throttleForce.mult(java_divide(1, self.mass)))
        dv = self.acc.mult(dt)
        self.vel = self.vel.add(dv)
        fuelconsumption = throttleForce.getDistance() * dt
        self.fuel -= fuelconsumption
        return self.vel.mult(dt)

    def getMass(self):
        return self.mass

    def setMass(self, mass):
        self.mass = mass

    def getVel(self):
        return self.vel

    def setVel(self, vel):
        self.vel = vel
