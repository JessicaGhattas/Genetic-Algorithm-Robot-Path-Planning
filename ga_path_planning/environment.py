import copy
import random

import matplotlib.pyplot as plt
import numpy as np


class Obstacle:
    def __init__(self, vertices, is_dynamic=False, velocity=None):
        """Initialize a new obstacle.

        Parameters:
        vertices: list of points (coordinates) representing obstacle corners
        is_dynamic: whether the obstacle is moving or static
        velocity: movement speed if obstacle is dynamic
        """
        self.vertices = vertices
        self.is_dynamic = is_dynamic
        self.velocity = velocity if velocity else (0, 0)
        self.original_vertices = copy.deepcopy(vertices)

    def contains_point(self, x, y):
        """Check if point (x, y) is inside the polygonal obstacle (ray casting)."""
        n = len(self.vertices)
        inside = False
        p1x, p1y = self.vertices[0]
        for i in range(n + 1):
            p2x, p2y = self.vertices[i % n]
            if y > min(p1y, p2y):
                if y <= max(p1y, p2y):
                    if x <= max(p1x, p2x):
                        if p1y != p2y:
                            xinters = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
                        if p1x == p2x or x <= xinters:
                            inside = not inside
            p1x, p1y = p2x, p2y
        return inside

    def update_position(self, width=100, height=100):
        """Update position of dynamic obstacle and handle boundary collision."""
        if not self.is_dynamic:
            return

        dx, dy = self.velocity
        for i in range(len(self.vertices)):
            self.vertices[i] = (self.vertices[i][0] + dx, self.vertices[i][1] + dy)

        min_x = min(v[0] for v in self.vertices)
        max_x = max(v[0] for v in self.vertices)
        min_y = min(v[1] for v in self.vertices)
        max_y = max(v[1] for v in self.vertices)

        if min_x < 0 or max_x > width:
            self.velocity = (-self.velocity[0], self.velocity[1])
            for i in range(len(self.vertices)):
                self.vertices[i] = (max(0, min(self.vertices[i][0], width)), self.vertices[i][1])
        if min_y < 0 or max_y > height:
            self.velocity = (self.velocity[0], -self.velocity[1])
            for i in range(len(self.vertices)):
                self.vertices[i] = (self.vertices[i][0], max(0, min(self.vertices[i][1], height)))


class Environment:
    def __init__(self, width=100, height=100):
        """Initialize a new robot environment."""
        self.width = width
        self.height = height
        self.obstacles = []
        self.dynamic_obstacles = []
        self.start = None
        self.goal = None
        self.time_step = 0

    def add_obstacle(self, obstacle):
        """Add an obstacle to the environment."""
        self.obstacles.append(obstacle)
        if obstacle.is_dynamic:
            self.dynamic_obstacles.append(obstacle)

    def add_random_obstacle(self, size=5, is_dynamic=False):
        """Add a random square obstacle to the environment."""
        max_attempts = 50
        for _ in range(max_attempts):
            x = random.randint(10, self.width - size - 10)
            y = random.randint(10, self.height - size - 10)

            vertices = [(x, y), (x + size, y), (x + size, y + size), (x, y + size)]
            temp_obstacle = Obstacle(vertices)

            obstacle_valid = True
            if self.start and temp_obstacle.contains_point(self.start[0], self.start[1]):
                obstacle_valid = False
            if self.goal and temp_obstacle.contains_point(self.goal[0], self.goal[1]):
                obstacle_valid = False

            if obstacle_valid:
                if is_dynamic:
                    velocity = (random.uniform(-0.8, 0.8), random.uniform(-0.8, 0.8))
                    obstacle = Obstacle(vertices, is_dynamic=True, velocity=velocity)
                else:
                    obstacle = Obstacle(vertices, is_dynamic=False)

                self.add_obstacle(obstacle)
                return obstacle

        return None

    def set_start_goal(self, start_x, start_y, goal_x, goal_y):
        self.start = (start_x, start_y)
        self.goal = (goal_x, goal_y)

    def is_point_feasible(self, x, y):
        if x < 0 or x > self.width or y < 0 or y > self.height:
            return False
        for obstacle in self.obstacles:
            if obstacle.contains_point(x, y):
                return False
        return True

    def is_line_feasible(self, point1, point2):
        for obstacle in self.obstacles:
            if self.does_line_intersect_polygon(point1, point2, obstacle.vertices):
                return False
        return True

    def does_line_intersect_polygon(self, point1, point2, vertices):
        n = len(vertices)
        for i in range(n):
            p1 = vertices[i]
            p2 = vertices[(i + 1) % n]
            if self.do_lines_intersect(point1, point2, p1, p2):
                return True
        return False

    def do_lines_intersect(self, p1, p2, q1, q2):
        def ccw(A, B, C):
            return (C[1] - A[1]) * (B[0] - A[0]) > (B[1] - A[1]) * (C[0] - A[0])

        return ccw(p1, q1, q2) != ccw(p2, q1, q2) and ccw(p1, p2, q1) != ccw(p1, p2, q2)

    def update_dynamic_obstacles(self):
        for obstacle in self.dynamic_obstacles:
            obstacle.update_position(width=self.width, height=self.height)
        self.time_step += 1

    def visualize(self, chromosomes=None, robot_position=None, trail=None, title="Robot Path Planning Environment"):
        plt.figure(figsize=(12, 10))

        for obstacle in self.obstacles:
            vertices = obstacle.vertices
            x_coords = [v[0] for v in vertices] + [vertices[0][0]]
            y_coords = [v[1] for v in vertices] + [vertices[0][1]]

            color = "orange" if obstacle.is_dynamic else "red"
            alpha = 0.5 if obstacle.is_dynamic else 0.7

            label = ""
            if obstacle.is_dynamic and self.dynamic_obstacles and obstacle == self.dynamic_obstacles[0]:
                label = "Dynamic Obstacles"
            elif not obstacle.is_dynamic and self.obstacles and obstacle == self.obstacles[0]:
                label = "Static Obstacles"

            plt.fill(x_coords, y_coords, color, alpha=alpha, label=label)

        if trail:
            trail_x = [p[0] for p in trail]
            trail_y = [p[1] for p in trail]
            plt.plot(trail_x, trail_y, "g--", linewidth=1, alpha=0.6, label="Robot Trail")

        if chromosomes:
            colors = plt.cm.viridis(np.linspace(0, 1, len(chromosomes)))
            for i, chrom in enumerate(chromosomes):
                if chrom.points:
                    x_coords = [p[0] for p in chrom.points]
                    y_coords = [p[1] for p in chrom.points]
                    color = colors[i] if len(chromosomes) > 1 else "blue"
                    linestyle = "-" if chrom.is_feasible else "--"
                    linewidth = 3 if chrom == max(chromosomes, key=lambda x: x.fitness) else 1.5
                    alpha = 1.0 if chrom == max(chromosomes, key=lambda x: x.fitness) else 0.6
                    plt.plot(
                        x_coords,
                        y_coords,
                        marker="o",
                        linestyle=linestyle,
                        color=color,
                        alpha=alpha,
                        linewidth=linewidth,
                        label=f"GA Path (Fit: {chrom.fitness:.4f})" if i == 0 else "",
                    )

        if robot_position:
            robot_x, robot_y = robot_position
            robot_circle = plt.Circle((robot_x, robot_y), 1.5, color="green", alpha=0.8, label="Robot")
            plt.gca().add_patch(robot_circle)
            plt.plot(robot_x, robot_y, "go", markersize=8, markeredgecolor="black")

        if self.start:
            plt.plot(self.start[0], self.start[1], "go", markersize=15, label="Start", markeredgecolor="black")
        if self.goal:
            plt.plot(self.goal[0], self.goal[1], "bo", markersize=15, label="Goal", markeredgecolor="black")

        plt.xlim(0, self.width)
        plt.ylim(0, self.height)
        plt.grid(True)
        plt.legend()
        plt.title(f"{title} - Time: {self.time_step}")
        plt.show()

