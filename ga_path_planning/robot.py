import math
import random


class Robot:
    def __init__(self, start_position, environment):
        self.position = start_position
        self.environment = environment
        self.path = []
        self.current_segment = 0
        self.speed = 2.0
        self.reached_goal = False
        self.distance_traveled = 0.0
        self.trail = []
        self.collision_detected = False
        self.wait_counter = 0
        self.avoidance_mode = False

        self.goal_threshold = 2.0
        self.waypoint_threshold = 1.5
        self.stuck_counter = 0
        self.max_stuck_steps = 50

    def set_path(self, path_points):
        self.path = path_points
        self.current_segment = 0
        self.reached_goal = False
        self.distance_traveled = 0.0
        self.trail = [self.position]
        self.collision_detected = False
        self.wait_counter = 0
        self.avoidance_mode = False
        self.stuck_counter = 0

    def is_collision_with_obstacles(self, new_position):
        BUFFER = 0.5
        for obstacle in self.environment.obstacles:
            if obstacle.contains_point(new_position[0], new_position[1]):
                return True

            check_points = [
                (new_position[0], new_position[1]),
                (new_position[0] + BUFFER, new_position[1]),
                (new_position[0] - BUFFER, new_position[1]),
                (new_position[0], new_position[1] + BUFFER),
                (new_position[0], new_position[1] - BUFFER),
            ]

            for point in check_points:
                if obstacle.contains_point(point[0], point[1]):
                    return True

        return False

    def find_avoidance_direction(self, obstacle):
        center_x = sum(v[0] for v in obstacle.vertices) / len(obstacle.vertices)
        center_y = sum(v[1] for v in obstacle.vertices) / len(obstacle.vertices)

        dx = self.position[0] - center_x
        dy = self.position[1] - center_y

        distance = math.sqrt(dx * dx + dy * dy)
        if distance == 0:
            return (1, 0)

        avoidance_distance = 8.0
        move_x = (dx / distance) * avoidance_distance
        move_y = (dy / distance) * avoidance_distance
        return (move_x, move_y)

    def attempt_recovery(self):
        print(f" Attempting recovery for stuck robot at {self.position}")

        directions = [
            (3, 0),
            (-3, 0),
            (0, 3),
            (0, -3),
            (2, 2),
            (-2, 2),
            (2, -2),
            (-2, -2),
            (4, 1),
            (1, 4),
            (-4, 1),
            (1, -4),
        ]

        for dx, dy in directions:
            new_x = self.position[0] + dx
            new_y = self.position[1] + dy

            new_x = max(0, min(new_x, self.environment.width))
            new_y = max(0, min(new_y, self.environment.height))

            if not self.is_collision_with_obstacles((new_x, new_y)):
                if self.environment.is_line_feasible(self.position, (new_x, new_y)):
                    self.position = (new_x, new_y)
                    self.avoidance_mode = False
                    self.wait_counter = 0
                    self.stuck_counter = 0
                    self.trail.append(self.position)
                    print(f" Recovery successful! Moved to {self.position}")
                    return True

        for _ in range(10):
            new_x = self.position[0] + random.uniform(-5, 5)
            new_y = self.position[1] + random.uniform(-5, 5)

            new_x = max(0, min(new_x, self.environment.width))
            new_y = max(0, min(new_y, self.environment.height))

            if not self.is_collision_with_obstacles((new_x, new_y)):
                self.position = (new_x, new_y)
                self.trail.append(self.position)
                print(f" Random recovery move to {self.position}")
                return True

        print(" Recovery failed! Robot remains stuck.")
        return False

    def move(self):
        if self.reached_goal:
            return True

        if len(self.trail) > 10:
            recent_positions = self.trail[-10:]
            if all(
                abs(p[0] - recent_positions[0][0]) < 0.1 and abs(p[1] - recent_positions[0][1]) < 0.1
                for p in recent_positions
            ):
                self.stuck_counter += 1
                if self.stuck_counter > self.max_stuck_steps:
                    print(f" Robot stuck at {self.position} for {self.stuck_counter} steps!")
                    if self.attempt_recovery():
                        self.stuck_counter = 0
                    else:
                        print(" Attempting direct path to goal...")
                        if self.environment.is_line_feasible(self.position, self.environment.goal):
                            self.path = [self.position, self.environment.goal]
                            self.current_segment = 0
            else:
                self.stuck_counter = 0

        if self.wait_counter > 0:
            self.wait_counter -= 1
            return False

        if self.is_collision_with_obstacles(self.position):
            self.collision_detected = True
            self.avoidance_mode = True
            self.wait_counter = 10
            print(f" COLLISION DETECTED! Robot at {self.position} is inside obstacle. Waiting...")
            return False

        if self.current_segment >= len(self.path) - 1:
            current_point = self.position
            goal_point = self.environment.goal

            if not self.environment.is_line_feasible(current_point, goal_point):
                self.avoidance_mode = True
                self.wait_counter = 5
                return False

            dx = goal_point[0] - current_point[0]
            dy = goal_point[1] - current_point[1]
            distance = math.sqrt(dx**2 + dy**2)

            if distance < self.goal_threshold:
                self.position = goal_point
                self.reached_goal = True
                self.trail.append(self.position)
                print(f" Goal reached! Final position: {self.position}")
                return True

            move_distance = min(self.speed, distance)
            ratio = move_distance / distance

            new_x = current_point[0] + dx * ratio
            new_y = current_point[1] + dy * ratio

            if not self.is_collision_with_obstacles((new_x, new_y)):
                self.position = (new_x, new_y)
                self.trail.append(self.position)
                self.distance_traveled += move_distance
                self.avoidance_mode = False
            else:
                self.avoidance_mode = True
                self.wait_counter = 5

            return False

        current_point = self.path[self.current_segment]
        next_point = self.path[self.current_segment + 1]

        dist_to_current = math.sqrt((self.position[0] - current_point[0]) ** 2 + (self.position[1] - current_point[1]) ** 2)

        if dist_to_current > self.waypoint_threshold:
            dx = current_point[0] - self.position[0]
            dy = current_point[1] - self.position[1]
            distance = math.sqrt(dx**2 + dy**2)

            move_distance = min(self.speed, distance)
            ratio = move_distance / distance

            new_x = self.position[0] + dx * ratio
            new_y = self.position[1] + dy * ratio

            if (not self.is_collision_with_obstacles((new_x, new_y)) and self.environment.is_line_feasible(self.position, (new_x, new_y))):
                self.position = (new_x, new_y)
                self.trail.append(self.position)
                self.distance_traveled += move_distance
                self.avoidance_mode = False
            else:
                nearest_obstacle = None
                min_distance = float("inf")

                for obstacle in self.environment.obstacles:
                    if obstacle.is_dynamic:
                        center_x = sum(v[0] for v in obstacle.vertices) / len(obstacle.vertices)
                        center_y = sum(v[1] for v in obstacle.vertices) / len(obstacle.vertices)
                        dist = math.sqrt((self.position[0] - center_x) ** 2 + (self.position[1] - center_y) ** 2)
                        if dist < min_distance:
                            min_distance = dist
                            nearest_obstacle = obstacle

                if nearest_obstacle:
                    avoid_dx, avoid_dy = self.find_avoidance_direction(nearest_obstacle)
                    new_x = self.position[0] + avoid_dx * 0.5
                    new_y = self.position[1] + avoid_dy * 0.5

                    new_x = max(0, min(new_x, self.environment.width))
                    new_y = max(0, min(new_y, self.environment.height))

                    if not self.is_collision_with_obstacles((new_x, new_y)):
                        self.position = (new_x, new_y)
                        self.trail.append(self.position)
                        self.distance_traveled += math.sqrt(avoid_dx**2 + avoid_dy**2) * 0.5
                        self.avoidance_mode = True
                        print(f"🔄 AVOIDING obstacle at position {self.position}")
        else:
            self.current_segment += 1
            print(f" Reached waypoint {self.current_segment-1}, moving to next")
        return False

