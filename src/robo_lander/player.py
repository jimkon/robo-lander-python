from .constants import MAP_HEIGHT, MAP_WIDTH
from .misc import V, java_divide
from .simulator import Player
from .settings import LanderSettings


class AverageDT:
    def __init__(self, n):
        self.maxSize = n
        self.storage = []

    def add(self, d):
        self.storage.append(d)
        if len(self.storage) > self.maxSize:
            del self.storage[0]

    def getAverage(self):
        total = 0
        for d in self.storage:
            total += d
        return java_divide(total, len(self.storage))


class PathPlanner:
    OBSTACLE = -65536  # Signed Java 0xffff0000.
    GOAL = 0
    PATH = 0x00FFFF00
    UNDEFINED = -1
    SAFETY_GAP = 0
    WIDTH, HEIGHT = MAP_WIDTH, MAP_HEIGHT
    DIAGONAL_STEP_COST = 1.414
    STEP_COSTS = (
        (DIAGONAL_STEP_COST, 1, DIAGONAL_STEP_COST),
        (1, 0, 1),
        (DIAGONAL_STEP_COST, 1, DIAGONAL_STEP_COST),
    )
    DISTANCE_FIELD_SCALE = 10
    WAYPOINT_COLOR = 0x0000FF00
    ROUTE_COLOR = 0x000FF0F0
    NEIGHBOR_COST_MARGIN = 101

    def __init__(self, map_ref, *, lander_settings: LanderSettings | None = None):
        self.map = map_ref
        self.lander_settings = lander_settings if lander_settings is not None else LanderSettings.from_toml()
        self.start_x, self.start_y = map_ref.getStartingX(), map_ref.getStartingY()
        base = map_ref.getLandingBase()
        if base is None:
            raise RuntimeError("Map has no Landing base")
        p1, p2 = base.getPoints()
        self.goal_x = int((p1.getIntX() + p2.getIntX()) / 2)
        self.goal_y = p1.getIntY()
        self.minimap = [[self.UNDEFINED] * self.HEIGHT for _ in range(self.WIDTH)]
        self.path = [V(self.start_x, self.start_y)]
        self.pathPoints = None

    def cell(self, x, y):
        if not (0 <= x < self.WIDTH and 0 <= y < self.HEIGHT):
            raise IndexError((x, y))
        return self.minimap[x][y]

    def computeDistanceField(self):
        x1, y1 = self.goal_x, self.goal_y - self.lander_settings.lander_height // 2 - self.SAFETY_GAP
        self.cell(x1, y1)
        self.minimap[x1][y1] = self.GOAL
        frontier, next_frontier = [], []
        while self.cell(x1, y1) == self.GOAL:
            frontier.append(V(x1, y1))
            x1 += 1
        x1 = self.goal_x - 1
        while self.cell(x1, y1) == self.GOAL:
            frontier.append(V(x1, y1))
            x1 -= 1
        while frontier:
            for p in frontier:
                x, y = p.getIntX(), p.getIntY()
                for i in range(-1, 2):
                    for j in range(-1, 2):
                        if i == 0 and j == 0:
                            continue
                        try:
                            neighbor = self.cell(x + i, y + j)
                        except IndexError:
                            continue
                        distance = self.minimap[x][y] + self.STEP_COSTS[i + 1][j + 1]
                        if neighbor == self.UNDEFINED or neighbor > distance:
                            self.minimap[x + i][y + j] = distance
                            next_frontier.append(V(x + i, y + j))
            frontier, next_frontier = next_frontier, []
        for j in range(self.HEIGHT):
            for i in range(self.WIDTH):
                if self.minimap[i][j] not in (self.OBSTACLE, self.UNDEFINED):
                    self.minimap[i][j] *= self.DISTANCE_FIELD_SCALE

    def getPathPoints(self):
        return self.pathPoints.copy()

    def optimizePath(self):
        self.pathPoints = [self.path[0]]
        current_index = 0
        while current_index != len(self.path) - 1:
            p0 = self.path[current_index]
            furthest_index = current_index + 1
            for i in range(current_index + 1, len(self.path)):
                p1 = self.path[i]
                segment_points = V.getLinePoints(p0, p1)
                blocked = False
                for p in segment_points:
                    if self.cell(p.getIntX(), p.getIntY()) == self.OBSTACLE:
                        blocked = True
                        break
                if not blocked:
                    furthest_index = i
            self.pathPoints.append(self.path[furthest_index])
            current_index = furthest_index
        for i in range(len(self.pathPoints) - 1):
            v, v2 = self.pathPoints[i], self.pathPoints[i + 1]
            x, y = v.getIntX(), v.getIntY()
            for px, py in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                self.cell(px, py)
                self.minimap[px][py] = self.WAYPOINT_COLOR
            segment_points = V.getLinePoints(v, v2)
            for t in segment_points:
                self.minimap[t.getIntX()][t.getIntY()] = self.ROUTE_COLOR

    def showMap(self, master=None):
        from .gui import DisplayImage

        return DisplayImage(self.minimap, master)

    def initMap(self):
        lines = self.map.getLines()
        half_w = self.lander_settings.lander_width // 2
        half_h = self.lander_settings.lander_height // 2
        for line in lines:
            points = line.getPoints()
            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                segment_points = V.getLinePoints(p1, p2)
                for t in segment_points:
                    for w in range(-half_w - self.SAFETY_GAP, half_w + self.SAFETY_GAP + 1):
                        for h in range(-half_h - self.SAFETY_GAP, half_h + self.SAFETY_GAP + 1):
                            offset = V(w, h)
                            if offset.getDistance() <= half_h + self.SAFETY_GAP:
                                x, y = t.getIntX() + w, t.getIntY() + h
                                if 0 <= x < self.WIDTH and 0 <= y < self.HEIGHT:
                                    self.minimap[x][y] = self.OBSTACLE
        for line in lines:
            points = line.getPoints()
            for i in range(len(points) - 1):
                p1, p2 = points[i], points[i + 1]
                segment_points = V.getLinePoints(p1, p2)
                for t in segment_points:
                    x, y = t.getIntX(), t.getIntY()
                    self.minimap[x][y] = -self.cell(x, y)
        land = self.map.getLandingBase()
        p1, p2 = land.getPoints()
        segment_points = V.getLinePoints(p1, p2)
        for t in segment_points:
            if not (segment_points[0].getIntX() + self.lander_settings.lander_width < t.getIntX()
                    < segment_points[-1].getIntX() - self.lander_settings.lander_width):
                continue
            for w in range(-half_w, half_w + 1):
                for h in range(-half_h - self.SAFETY_GAP, 1):
                    x, y = t.getIntX() + w, t.getIntY() + h
                    if 0 <= x < self.WIDTH and 0 <= y < self.HEIGHT:
                        self.minimap[x][y] = self.GOAL

    def computePath(self):
        x, y = self.start_x, self.start_y
        while self.cell(x, y) != self.GOAL:
            if self.minimap[x][y] in (self.OBSTACLE, self.UNDEFINED):
                raise RuntimeError("There is not enough space for lander to reach the base")
            neighbor_costs = []
            for px, py in ((x, y - 1), (x + 1, y), (x, y + 1), (x - 1, y)):
                try:
                    neighbor_costs.append(self.cell(px, py))
                except IndexError:
                    neighbor_costs.append(self.OBSTACLE)
            minimum = self.minimap[x][y] + self.NEIGHBOR_COST_MARGIN
            direction = -1
            for neighbor_index in range(4):
                if neighbor_costs[neighbor_index] == self.OBSTACLE:
                    continue
                if neighbor_costs[neighbor_index] < minimum:
                    minimum = neighbor_costs[neighbor_index]
                    direction = neighbor_index
            if direction == 0:
                y -= 1
            elif direction == 1:
                x += 1
            elif direction == 2:
                y += 1
            elif direction == 3:
                x -= 1
            if self.cell(x, y) == self.GOAL:
                return
            self.path.append(V(x, y))

    def drawPath(self):
        for v in self.path:
            self.minimap[v.getIntX()][v.getIntY()] = self.PATH


class Pilot(Player):
    MAX_SAFETY_GAP = 20
    STEP_TIME_WINDOW = 30
    DEFAULT_CRUISE_SPEED = 10
    APPROACH_SPEED = 10
    SLOW_CRUISE_SPEED = 5
    FINAL_APPROACH_DISTANCE = 100
    NARROW_GAP_THRESHOLD = 3
    WAYPOINT_REACH_DISTANCE = 6
    DEFAULT_SPEED_REQUEST = -1
    MAX_STEERING_ACCELERATION = 10
    TURN_ESTIMATE_ACCELERATION = 10
    DECELERATION_TIME_DIVISOR = 10
    DECELERATION_DISTANCE_ACCELERATION = 4
    TURN_DISTANCE_MULTIPLIER = 3
    LOW_SPEED_THRESHOLD = 2
    LOW_SPEED_ACCELERATION_LIMIT = 1
    VELOCITY_ALIGNMENT_TOLERANCE = 5
    THRUST_MATCH_TOLERANCE = 0.166
    THRUST_ADJUSTMENT = 0.1
    MAX_THRUST_SEARCH_ATTEMPTS = 100
    ACCELERATION_SEARCH_STEP = 1
    NEAR_ZERO_THRUST = 0.1
    FALLBACK_THRUST = 0.001
    DESCENT_THRUST_FRACTION = 0.5

    def __init__(self, lander_ref, map_ref, monitor_ref, report):
        super().__init__(lander_ref, map_ref, monitor_ref)
        self.lander_settings = lander_ref.settings
        self.moving_speed = self.DEFAULT_CRUISE_SPEED
        self.c = 0
        self.waypoint_index = 0
        report("Initializing pilot...")
        self.average_step_time = AverageDT(self.STEP_TIME_WINDOW)
        report("Initializing path planner...")
        report("Path planner: init map, finding max safety gap")
        while True:
            self.path_planner = PathPlanner(map_ref, lander_settings=self.lander_settings)
            report(
                f"Path planner: trying safety gap->{PathPlanner.SAFETY_GAP}    Please wait..."
            )
            self.path_planner.initMap()
            self.path_planner.computeDistanceField()
            try:
                self.path_planner.computePath()
                self.path_planner.drawPath()
                self.path_planner.optimizePath()
                PathPlanner.SAFETY_GAP += 1
            except (RuntimeError, IndexError):
                report(f"Path planner: safety gap->{PathPlanner.SAFETY_GAP}  failed ")
                break
            if PathPlanner.SAFETY_GAP > self.MAX_SAFETY_GAP:
                break
        PathPlanner.SAFETY_GAP -= 1
        self.path_planner = PathPlanner(map_ref, lander_settings=self.lander_settings)
        self.path_planner.initMap()
        report("Path planner: computing field")
        self.path_planner.computeDistanceField()
        report("Path planner: computing path")
        self.path_planner.computePath()
        self.path_planner.drawPath()
        report("Path planner: optimizing path")
        self.path_planner.optimizePath()
        self.waypoints = self.path_planner.getPathPoints()
        report(f"Path planner: Done !!! safety gap = {PathPlanner.SAFETY_GAP}")

    def control(self, elapsed_time):
        self.average_step_time.add(elapsed_time)
        dt = self.average_step_time.getAverage()
        if self.waypoint_index < len(self.waypoints):
            if self.lander.getPosition().getDistance(self.waypoints[-1]) < self.FINAL_APPROACH_DISTANCE:
                self.moving_speed = self.SLOW_CRUISE_SPEED
            point = self.waypoints[self.waypoint_index]
            target_velocity = V.createVFromPolar(self.APPROACH_SPEED, point.sub(self.lander.getPosition()).getDegrees())
            requested_thrust = self.moveToPoint(point, dt, target_velocity, self.SLOW_CRUISE_SPEED if PathPlanner.SAFETY_GAP < self.NARROW_GAP_THRESHOLD else self.moving_speed)
            if point.sub(self.lander.getPosition()).getDistance() < self.WAYPOINT_REACH_DISTANCE:
                self.waypoint_index += 1
                self.printConsoleMessage(f"{self.waypoint_index}/{len(self.waypoints)}")
                print(f"{self.waypoint_index}/{len(self.waypoints)}")
        else:
            requested_thrust = V.createVFromPolar(self.map.getGravity().getDistance() * self.DESCENT_THRUST_FRACTION, self.lander_settings.upright_angle)
        self.throttle = requested_thrust.getDistance()
        self.theta = requested_thrust.getDegrees()

    def moveToPoint(self, waypoint, dt, target_velocity, cruise_speed):
        if cruise_speed == self.DEFAULT_SPEED_REQUEST:
            cruise_speed = self.DEFAULT_CRUISE_SPEED
        target_thrust = self.getFinalState(V.createVFromPolar(self.TURN_ESTIMATE_ACCELERATION, -self.lander.getVelocity().getDegrees()))
        current_thrust = V.createVFromPolar(self.lander.getThrottle(), self.lander.getTheta())
        throttle_difference = target_thrust.getDistance() - current_thrust.getDistance()
        angle_difference = target_thrust.getDegrees() - current_thrust.getDegrees()
        turn_time = max(throttle_difference / self.lander_settings.max_throttle_adjust_rate,
                        angle_difference / self.lander_settings.max_angle_change_rate)
        turn_distance = self.lander.getVelocity().getDistance() * turn_time
        deceleration_time = self.lander.getVelocity().getDistance() / self.DECELERATION_TIME_DIVISOR
        deceleration_distance = 0.5 * self.DECELERATION_DISTANCE_ACCELERATION * deceleration_time * deceleration_time
        estimated_distance = turn_distance + deceleration_distance
        position_difference = waypoint.sub(self.lander.getPosition())
        if self.TURN_DISTANCE_MULTIPLIER * estimated_distance > position_difference.getDistance():
            if target_velocity is None and self.lander.getVelocity().getDistance() < self.LOW_SPEED_THRESHOLD:
                return self.moveTowards(V.createVFromPolar(position_difference.getDistance(), position_difference.getDegrees()), dt, self.LOW_SPEED_ACCELERATION_LIMIT)
            return self.moveTowards(V.createVFromPolar(target_velocity.getDistance(), target_velocity.getDegrees()), dt, self.MAX_STEERING_ACCELERATION)
        return self.moveTowards(V.createVFromPolar(cruise_speed, position_difference.getDegrees()), dt, self.MAX_STEERING_ACCELERATION)

    def moveTowards(self, target_velocity, dt, max_acceleration):
        velocity_error = target_velocity.sub(self.lander.getVelocity())
        if velocity_error.getDistance() > max_acceleration:
            return self.getNextState(V.createVFromPolar(max_acceleration, velocity_error.getDegrees()), dt)
        return self.getNextState(velocity_error, dt)

    def accTo(self, acceleration, dt):
        if abs(self.lander.getVelocity().getDegrees() - acceleration.getDegrees()) < self.VELOCITY_ALIGNMENT_TOLERANCE:
            next_thrust = self.getNextState(acceleration, dt)
            print(f"out1  {next_thrust}")
            return next_thrust
        print(f"current_thrust target_velocity {self.lander.getVelocity()}")
        velocity_correction = V.createVFromPolar(self.lander.getVelocity().getDistance(), acceleration.getDegrees())
        print(f"wanted target_velocity   {velocity_correction}")
        velocity_correction = velocity_correction.sub(self.lander.getVelocity())
        print(f"wanted-current_thrust   {velocity_correction}")
        next_thrust = self.getNextState(velocity_correction, dt)
        print(f"out2  {next_thrust}")
        return next_thrust

    def getNextState(self, acceleration, dt):
        target_thrust = self.getFinalState(acceleration)
        current_thrust = V.createVFromPolar(self.lander.getThrottle(), self.lander.getTheta())
        thrust_difference = target_thrust.sub(current_thrust)
        if current_thrust.getDistance(target_thrust) < self.THRUST_MATCH_TOLERANCE:
            return target_thrust
        return current_thrust.add(V.createVFromPolar(self.THRUST_ADJUSTMENT, thrust_difference.getDegrees()))

    def getFinalState(self, acceleration):
        thrust = None
        candidate_acceleration = acceleration.copy()
        attempt_count = 0
        while attempt_count < self.MAX_THRUST_SEARCH_ATTEMPTS:
            thrust = candidate_acceleration.sub(self.map.getGravity())
            thrust = thrust.mult(self.lander.getMass())
            if (candidate_acceleration.getDegrees() == acceleration.getDegrees()
                    and self.lander_settings.min_throttle <= thrust.getDistance() <= self.lander_settings.max_throttle
                    and thrust.getDegrees() <= self.lander_settings.upright_angle + self.lander_settings.max_abs_angle):
                break
            candidate_acceleration = V.createVFromPolar(candidate_acceleration.getDistance() - self.ACCELERATION_SEARCH_STEP, acceleration.getDegrees())
            attempt_count += 1
        if thrust.getDistance() < self.NEAR_ZERO_THRUST:
            return V.createVFromPolar(self.FALLBACK_THRUST, self.lander_settings.upright_angle)
        return thrust
