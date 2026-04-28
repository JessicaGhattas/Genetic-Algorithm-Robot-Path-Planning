import math

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


class MatplotlibAnimation:
    def __init__(self, env, robot, best_path):
        self.env = env
        self.robot = robot
        self.best_path = best_path
        self.fig = None
        self.ax = None
        self.animation = None

    def simulate_movement(self):
        print("\n Starting LIVE robot animation with Matplotlib...")
        self.robot.set_path(self.best_path.points)

        required_steps = self.calculate_required_steps()
        print(f" Estimated steps to reach goal: {required_steps}")

        self.fig, self.ax = plt.subplots(figsize=(12, 10))

        self.animation = FuncAnimation(
            self.fig,
            self.animate,
            frames=required_steps + 100,
            interval=100,
            repeat=False,
            blit=False,
        )

        print(" Animation started! Close the window to stop.")
        plt.show()

        if self.robot.reached_goal:
            print(" Robot reached goal!")
            print(f" Total distance traveled: {self.robot.distance_traveled:.2f}")
            print(f" Optimal path length: {self.best_path.total_distance:.2f}")
        else:
            print("Robot did not reach goal within animation frames")

        print(" Animation completed!")

    def animate(self, frame):
        self.ax.clear()

        for obstacle in self.env.obstacles:
            vertices = obstacle.vertices
            x_coords = [v[0] for v in vertices] + [vertices[0][0]]
            y_coords = [v[1] for v in vertices] + [vertices[0][1]]

            color = "orange" if obstacle.is_dynamic else "red"
            alpha = 0.6 if obstacle.is_dynamic else 0.7
            label = "Dynamic Obstacles" if obstacle.is_dynamic else "Static Obstacles"
            self.ax.fill(x_coords, y_coords, color, alpha=alpha, label=label)

            if obstacle.is_dynamic:
                center_x = sum(v[0] for v in vertices) / len(vertices)
                center_y = sum(v[1] for v in vertices) / len(vertices)
                dx, dy = obstacle.velocity
                if dx != 0 or dy != 0:
                    self.ax.arrow(
                        center_x,
                        center_y,
                        dx * 3,
                        dy * 3,
                        head_width=2,
                        head_length=1,
                        fc="yellow",
                        ec="yellow",
                        alpha=0.8,
                    )

        if self.best_path.points:
            x_coords = [p[0] for p in self.best_path.points]
            y_coords = [p[1] for p in self.best_path.points]
            self.ax.plot(x_coords, y_coords, "b-", linewidth=3, label="GA Optimized Path", alpha=0.8)
            self.ax.plot(x_coords, y_coords, "bo", markersize=6, alpha=0.7)

        if self.robot.trail:
            trail_x = [p[0] for p in self.robot.trail]
            trail_y = [p[1] for p in self.robot.trail]
            self.ax.plot(trail_x, trail_y, "g-", linewidth=2, alpha=0.8, label="Robot Trail")

        robot_color = "red" if self.robot.collision_detected else "lime"
        if self.robot.stuck_counter > 10:
            robot_color = "purple"

        robot_circle = plt.Circle(
            self.robot.position,
            2.5,
            color=robot_color,
            alpha=0.9,
            label="Robot",
            edgecolor="darkgreen",
            linewidth=2,
        )
        self.ax.add_patch(robot_circle)

        if len(self.robot.trail) > 1:
            prev_pos = self.robot.trail[-2]
            dx = self.robot.position[0] - prev_pos[0]
            dy = self.robot.position[1] - prev_pos[1]
            if dx != 0 or dy != 0:
                self.ax.arrow(
                    self.robot.position[0],
                    self.robot.position[1],
                    dx,
                    dy,
                    head_width=1.5,
                    head_length=2,
                    fc="darkgreen",
                    ec="darkgreen",
                    alpha=0.8,
                )

        self.ax.plot(
            self.env.start[0],
            self.env.start[1],
            "go",
            markersize=20,
            label="Start",
            markeredgecolor="black",
            markeredgewidth=2,
        )
        self.ax.plot(
            self.env.goal[0],
            self.env.goal[1],
            "ro",
            markersize=20,
            label="Goal",
            markeredgecolor="black",
            markeredgewidth=2,
        )

        if not self.robot.reached_goal:
            self.env.update_dynamic_obstacles()
            self.robot.move()

        status = "GOAL REACHED! " if self.robot.reached_goal else f"Moving... Frame: {frame}"
        if self.robot.collision_detected:
            status = "COLLISION! Waiting..." + status
        if self.robot.avoidance_mode:
            status = "AVOIDING Obstacle! " + status
        if self.robot.stuck_counter > 10:
            status = "STUCK! Recovering... " + status

        goal_distance = math.sqrt((self.robot.position[0] - self.env.goal[0]) ** 2 + (self.robot.position[1] - self.env.goal[1]) ** 2)

        self.ax.set_title(
            f"Enhanced GA Robot Path Planning - {status}\n"
            f"Distance Traveled: {self.robot.distance_traveled:.1f} | "
            f"Distance to Goal: {goal_distance:.1f} | "
            f"Time Step: {self.env.time_step}",
            fontsize=14,
            fontweight="bold",
        )

        self.ax.legend(loc="upper right", fontsize=10)
        self.ax.set_xlim(0, self.env.width)
        self.ax.set_ylim(0, self.env.height)
        self.ax.grid(True, alpha=0.3)
        self.ax.set_aspect("equal")

        self.ax.set_xlabel("X Position")
        self.ax.set_ylabel("Y Position")

        if frame % 20 == 0 and not self.robot.reached_goal:
            print(f"   Frame {frame}: Position {self.robot.position}, Distance to goal: {goal_distance:.1f}")

        return []

    def calculate_required_steps(self):
        if not self.best_path.points:
            return 200

        total_distance = 0
        for i in range(len(self.best_path.points) - 1):
            point1 = self.best_path.points[i]
            point2 = self.best_path.points[i + 1]
            total_distance += math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

        last_point = self.best_path.points[-1]
        goal_point = self.env.goal
        total_distance += math.sqrt((last_point[0] - goal_point[0]) ** 2 + (last_point[1] - goal_point[1]) ** 2)

        estimated_steps = int(total_distance / self.robot.speed) + 50
        return min(max(estimated_steps, 100), 400)

