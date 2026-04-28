import random  # Library for generating random numbers
import matplotlib.pyplot as plt  # Library for creating plots
import copy  # Library for deep copying objects
import math  # Library for mathematical operations
import time  # Library for time handling
import numpy as np  # Library for advanced mathematical operations
import matplotlib.patches as patches  # For adding shapes to plots
from matplotlib.animation import FuncAnimation  # For creating animations
import matplotlib  # Main plotting library


class Obstacle:
    def __init__(self, vertices, is_dynamic=False, velocity=None):
        """Initialize a new obstacle

        Parameters:
        vertices: list of points (coordinates) representing obstacle corners
        is_dynamic: whether the obstacle is moving or static
        velocity: movement speed if obstacle is dynamic
        """
        self.vertices = vertices  # Store list of points (corners) in object property
        self.is_dynamic = is_dynamic  # Store movement state (static or dynamic)
        self.velocity = velocity if velocity else (0, 0)  # If no velocity specified, use (0,0)
        self.original_vertices = copy.deepcopy(vertices)  # Backup copy of original coordinates

    def contains_point(self, x, y):
        """Check if point (x, y) is inside the polygonal obstacle

        Algorithm: Ray Casting algorithm to test if point is inside polygon
        """
        n = len(self.vertices)  # Calculate number of polygon corners
        inside = False  # Assume point is outside polygon
        p1x, p1y = self.vertices[0]  # Take first point of polygon
        for i in range(n + 1):  # Loop through all polygon edges + one extra for closure
            p2x, p2y = self.vertices[i % n]  # Take next point (i % n ensures return to first point)
            if y > min(p1y, p2y):  # Check if point is above the lower edge endpoint
                if y <= max(p1y, p2y):  # Check if point is below or at the upper edge endpoint
                    if x <= max(p1x, p2x):  # Check if point is left of or at the edge's maximum point
                        if p1y != p2y:  # Check if edge is not horizontal
                            xinters = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x  # Calculate horizontal ray intersection
                        if p1x == p2x or x <= xinters:  # If edge is vertical or point is left of intersection
                            inside = not inside  # Toggle inside state
            p1x, p1y = p2x, p2y  # Prepare for next edge (second point becomes first)
        return inside  # Return final result

    def update_position(self):
        """Update position of dynamic obstacle and handle boundary collision"""
        if not self.is_dynamic:  # If obstacle is not moving
            return  # Exit function immediately

        dx, dy = self.velocity  # Unpack movement speed into components
        for i in range(len(self.vertices)):  # Update all polygon points
            self.vertices[i] = (self.vertices[i][0] + dx, self.vertices[i][1] + dy)  # Add speed to coordinates

        # Boundary checking - bounce back if hitting boundaries
        min_x = min(v[0] for v in self.vertices)  # Find smallest X value
        max_x = max(v[0] for v in self.vertices)  # Find largest X value
        min_y = min(v[1] for v in self.vertices)  # Find smallest Y value
        max_y = max(v[1] for v in self.vertices)  # Find largest Y value

        if min_x < 0 or max_x > 100:  # Check for horizontal boundary collision
            self.velocity = (-self.velocity[0], self.velocity[1])  # Reverse horizontal movement direction
            # Move back to valid position
            for i in range(len(self.vertices)):
                # Return obstacle inside boundaries using max and min
                self.vertices[i] = (max(0, min(self.vertices[i][0], 100)), self.vertices[i][1])
        if min_y < 0 or max_y > 100:  # Check for vertical boundary collision
            self.velocity = (self.velocity[0], -self.velocity[1])  # Reverse vertical movement direction
            # Move back to valid position
            for i in range(len(self.vertices)):
                # Return obstacle inside boundaries
                self.vertices[i] = (self.vertices[i][0], max(0, min(self.vertices[i][1], 100)))


class Environment:
    def __init__(self, width=100, height=100):
        """Initialize a new robot environment"""
        self.width = width  # Store environment width
        self.height = height  # Store environment height
        self.obstacles = []  # Create empty list to store all obstacles
        self.dynamic_obstacles = []  # Create empty list for dynamic obstacles only
        self.start = None  # Initialize start point with None
        self.goal = None  # Initialize goal point with None
        self.time_step = 0  # Initialize time step counter to zero

    def add_obstacle(self, obstacle):
        """Add an obstacle to the environment"""
        self.obstacles.append(obstacle)  # Add obstacle to general list
        if obstacle.is_dynamic:  # If obstacle is dynamic
            self.dynamic_obstacles.append(obstacle)  # Also add to dynamic obstacles list

    def add_random_obstacle(self, size=5, is_dynamic=False):
        """Add a random obstacle to the environment"""
        max_attempts = 50  # Set maximum attempts to generate valid obstacle
        for attempt in range(max_attempts):  # Repeat up to 50 times to create valid obstacle
            # Generate random X and Y coordinates with margins
            x = random.randint(10, self.width - size - 10)
            y = random.randint(10, self.height - size - 10)

            # Define square corners (4 points)
            vertices = [
                (x, y), (x + size, y),
                (x + size, y + size), (x, y + size)
            ]

            obstacle_valid = True  # Assume obstacle is valid (initial value)
            temp_obstacle = Obstacle(vertices)  # Create temporary obstacle for testing

            # Check if obstacle covers start point
            if self.start and temp_obstacle.contains_point(self.start[0], self.start[1]):
                obstacle_valid = False  # Make obstacle invalid

            # Check if obstacle covers goal point
            if self.goal and temp_obstacle.contains_point(self.goal[0], self.goal[1]):
                obstacle_valid = False  # Make obstacle invalid

            if obstacle_valid:  # If obstacle is valid
                if is_dynamic:  # If obstacle is dynamic
                    # Generate random speed between -0.8 and 0.8
                    velocity = (random.uniform(-0.8, 0.8), random.uniform(-0.8, 0.8))
                    obstacle = Obstacle(vertices, is_dynamic=True, velocity=velocity)  # Create dynamic obstacle
                else:
                    obstacle = Obstacle(vertices, is_dynamic=False)  # Create static obstacle

                self.add_obstacle(obstacle)  # Add obstacle to environment
                return obstacle  # Return the created obstacle

        return None  # If all attempts fail, return None

    def set_start_goal(self, start_x, start_y, goal_x, goal_y):
        """Set start point and goal point"""
        self.start = (start_x, start_y)  # Store start point
        self.goal = (goal_x, goal_y)  # Store goal point

    def is_point_feasible(self, x, y):
        """Check if point is feasible (no collision with obstacles and within boundaries)"""
        if x < 0 or x > self.width or y < 0 or y > self.height:  # Check environment boundaries
            return False  # Point is outside boundaries

        for obstacle in self.obstacles:  # Iterate over all obstacles
            if obstacle.contains_point(x, y):  # If obstacle contains the point
                return False  # Point is not feasible

        return True  # Point is feasible

    def is_line_feasible(self, point1, point2):
        """Check if line between two points is feasible (does not intersect obstacles)"""
        for obstacle in self.obstacles:  # Iterate over all obstacles
            if self.does_line_intersect_polygon(point1, point2, obstacle.vertices):  # If line intersects obstacle
                return False  # Line is not feasible
        return True  # Line is feasible

    def does_line_intersect_polygon(self, point1, point2, vertices):
        """Check if line intersects polygon"""
        n = len(vertices)  # Calculate number of polygon corners
        for i in range(n):  # Iterate over all polygon edges
            p1 = vertices[i]  # Take first point of edge
            p2 = vertices[(i + 1) % n]  # Take second point of edge
            if self.do_lines_intersect(point1, point2, p1, p2):  # If line intersects this edge
                return True  # There is intersection
        return False  # No intersection

    def do_lines_intersect(self, p1, p2, q1, q2):
        """Check if two lines intersect using CCW algorithm"""
        def ccw(A, B, C):
            """Helper function determines orientation of three points (Counter Clock Wise)"""
            return (C[1]-A[1]) * (B[0]-A[0]) > (B[1]-A[1]) * (C[0]-A[0])

        # Condition: p1 and p2 on opposite sides of line (q1,q2) and q1 and q2 on opposite sides of line (p1,p2)
        return ccw(p1, q1, q2) != ccw(p2, q1, q2) and ccw(p1, p2, q1) != ccw(p1, p2, q2)

    def update_dynamic_obstacles(self):
        """Update positions of all dynamic obstacles"""
        for obstacle in self.dynamic_obstacles:  # Iterate over dynamic obstacles
            obstacle.update_position()  # Update obstacle position
        self.time_step += 1  # Increase time counter by 1

    def visualize(self, chromosomes=None, robot_position=None, trail=None, title='Robot Path Planning Environment'):
        """Draw environment with paths and robot"""
        plt.figure(figsize=(12, 10))  # Create new drawing window size 12×10 inches

        # Draw obstacles
        for obstacle in self.obstacles:
            vertices = obstacle.vertices  # Get obstacle corners
            x_coords = [v[0] for v in vertices] + [vertices[0][0]]  # Extract X coordinates and add first for closure
            y_coords = [v[1] for v in vertices] + [vertices[0][1]]  # Extract Y coordinates and add first for closure

            color = 'orange' if obstacle.is_dynamic else 'red'  # Dynamic obstacles orange, static red
            alpha = 0.5 if obstacle.is_dynamic else 0.7  # Different transparency for obstacle types

            label = ""  # Initialize label text
            # Set label only for first obstacle of each type
            if obstacle.is_dynamic and self.dynamic_obstacles and obstacle == self.dynamic_obstacles[0]:
                label = 'Dynamic Obstacles'
            elif not obstacle.is_dynamic and self.obstacles and obstacle == self.obstacles[0]:
                label = 'Static Obstacles'

            plt.fill(x_coords, y_coords, color, alpha=alpha, label=label)  # Draw filled polygon

        # Draw robot trail
        if trail:  # If trail data exists
            trail_x = [p[0] for p in trail]  # Extract X coordinates from robot trail
            trail_y = [p[1] for p in trail]  # Extract Y coordinates from robot trail
            plt.plot(trail_x, trail_y, 'g--', linewidth=1, alpha=0.6, label='Robot Trail')  # Draw green dashed line

        # Draw paths if available
        if chromosomes:  # If there are chromosomes to display
            colors = plt.cm.viridis(np.linspace(0, 1, len(chromosomes)))  # Generate gradient colors
            for i, chrom in enumerate(chromosomes):  # Iterate over chromosomes with index
                if chrom.points:  # If chromosome has points
                    x_coords = [p[0] for p in chrom.points]  # Extract X coordinates
                    y_coords = [p[1] for p in chrom.points]  # Extract Y coordinates
                    color = colors[i] if len(chromosomes) > 1 else 'blue'  # Use different colors if multiple paths
                    linestyle = '-' if chrom.is_feasible else '--'  # Solid line if path feasible, dashed if not feasible
                    # Determine line thickness based on fitness
                    linewidth = 3 if chrom == max(chromosomes, key=lambda x: x.fitness) else 1.5
                    # Determine transparency based on fitness
                    alpha = 1.0 if chrom == max(chromosomes, key=lambda x: x.fitness) else 0.6

                    # Draw the path
                    plt.plot(x_coords, y_coords, marker='o', linestyle=linestyle,
                             color=color, alpha=alpha, linewidth=linewidth,
                             label=f'GA Path (Fit: {chrom.fitness:.4f})' if i == 0 else "")  # Add label only for first path

        # Draw robot if available
        if robot_position:  # If there is robot position
            robot_x, robot_y = robot_position  # Unpack robot position
            # Create circle representing the robot
            robot_circle = plt.Circle((robot_x, robot_y), 1.5, color='green', alpha=0.8, label='Robot')
            plt.gca().add_patch(robot_circle)  # Add circle to drawing
            plt.plot(robot_x, robot_y, 'go', markersize=8, markeredgecolor='black')  # Draw center point of robot

        # Draw start and goal points
        if self.start:
            plt.plot(self.start[0], self.start[1], 'go', markersize=15, label='Start', markeredgecolor='black')
        if self.goal:
            plt.plot(self.goal[0], self.goal[1], 'bo', markersize=15, label='Goal', markeredgecolor='black')

        plt.xlim(0, self.width)  # Set X axis limits
        plt.ylim(0, self.height)  # Set Y axis limits
        plt.grid(True)  # Show coordinate grid
        plt.legend()  # Show legend (labels)
        plt.title(f'{title} - Time: {self.time_step}')  # Set drawing title
        plt.show()  # Display drawing window


class Chromosome:
    def __init__(self, points):
        """Initialize a new chromosome (path)"""
        self.points = points  # Store list of path points
        self.fitness = 0.0  # Initialize fitness value to zero (higher = better)
        self.total_distance = 0.0  # Will store total length of all path segments
        self.collision_length = 0.0  # Portion of path that passes through obstacles
        self.is_feasible = True  # Assume path is feasible (no obstacle collision)

    def calculate_distance(self, point1, point2):
        """Calculate Euclidean distance between two points"""
        return math.sqrt((point1[0] - point2[0])**2 + (point1[1] - point2[1])**2)  # Pythagorean theorem

    def calculate_fitness(self, env, penalty_factor=1000):
        """Calculate fitness value for path based on total distance and collision amount"""
        self.total_distance = 0.0  # Reset total distance
        self.collision_length = 0.0  # Reset collision length
        self.is_feasible = True  # Assume path is feasible

        for i in range(len(self.points) - 1):  # Iterate over all segments between points
            point1 = self.points[i]  # Take first point
            point2 = self.points[i + 1]  # Take second point

            segment_distance = self.calculate_distance(point1, point2)  # Calculate distance of this segment
            self.total_distance += segment_distance  # Add segment distance to total distance

            if not env.is_line_feasible(point1, point2):  # Check if this segment collides with obstacle
                self.collision_length += segment_distance  # Add segment distance to collision length
                self.is_feasible = False  # Change path state to "not feasible"

        # Calculate total cost: actual distance + (collision penalty × penalty factor)
        total_cost = self.total_distance + (self.collision_length * penalty_factor)
        self.fitness = 1.0 / total_cost if total_cost > 0 else 0.0  # Inverse relationship: fitness = 1 ÷ cost

        return self.fitness  # Return calculated fitness value


class Robot:
    def __init__(self, start_position, environment):
        """Initialize a new robot"""
        self.position = start_position  # Store robot start position
        self.environment = environment  # Store reference to environment where robot moves
        self.path = []  # Create empty list to store path the robot will follow
        self.current_segment = 0  # Initialize pointer to current path segment (starts at 0)
        self.speed = 2.0  # Set robot speed (2.0 units per step)
        self.reached_goal = False  # Initialize goal reached state to False (not reached yet)
        self.distance_traveled = 0.0  # Initialize traveled distance to zero
        self.trail = []  # Create empty list to store actual robot path
        self.collision_detected = False  # Initialize collision detection state to False (no collision detected)
        self.wait_counter = 0  # Initialize wait counter to zero (for temporary stops)
        self.avoidance_mode = False  # Initialize obstacle avoidance mode to False (not in avoidance mode)

        #  Add new variables for performance improvement
        self.goal_threshold = 2.0  # Distance threshold for reaching goal (instead of self.speed)
        self.waypoint_threshold = 1.5  # Distance threshold for waypoint (instead of self.speed)
        self.stuck_counter = 0  # Counter for stalling (to detect if robot is stuck)
        self.max_stuck_steps = 50  # Maximum stall steps before executing recovery

    def set_path(self, path_points):
        """Set new path for robot and reset all values"""
        self.path = path_points  # Set new path (list of points)
        self.current_segment = 0  # Reset pointer to beginning of path
        self.reached_goal = False  # Reset goal reached state
        self.distance_traveled = 0.0  # Reset traveled distance
        self.trail = [self.position]  # Start new trail with only current position
        self.collision_detected = False  # Reset collision detection state
        self.wait_counter = 0  # Reset wait counter
        self.avoidance_mode = False  # Reset obstacle avoidance mode

        #  Reset new variables
        self.stuck_counter = 0  # Reset stall counter

    def is_collision_with_obstacles(self, new_position):
        """Check if new position collides with any obstacle with safety distance"""
        BUFFER = 0.5  # Safety distance around robot

        for obstacle in self.environment.obstacles:  # Iterate over all obstacles in environment
            # Check the point itself
            if obstacle.contains_point(new_position[0], new_position[1]):
                return True  # There is collision

            #  Check with safety distance
            # Check points around new position
            check_points = [
                (new_position[0], new_position[1]),  # Center point
                (new_position[0] + BUFFER, new_position[1]),  # Right
                (new_position[0] - BUFFER, new_position[1]),  # Left
                (new_position[0], new_position[1] + BUFFER),  # Top
                (new_position[0], new_position[1] - BUFFER),  # Bottom
            ]

            for point in check_points:  # Check all safety points
                if obstacle.contains_point(point[0], point[1]):
                    return True  # There is collision at one of the safety points

        return False  # No collision

    def find_avoidance_direction(self, obstacle):
        """Find safe escape direction from obstacle"""
        # Calculate obstacle center
        center_x = sum(v[0] for v in obstacle.vertices) / len(obstacle.vertices)
        center_y = sum(v[1] for v in obstacle.vertices) / len(obstacle.vertices)

        # Vector from obstacle to robot
        dx = self.position[0] - center_x  # X difference between robot and obstacle center
        dy = self.position[1] - center_y  # Y difference between robot and obstacle center

        # Normalize and scale to avoidance distance
        distance = math.sqrt(dx*dx + dy*dy)  # Calculate distance between robot and obstacle center
        if distance == 0:  # If distance is zero (robot at obstacle center)
            return (1, 0)  # Default direction (right)

        avoidance_distance = 8.0  # Set required escape distance
        move_x = (dx / distance) * avoidance_distance  # Normalize direction vector and multiply by escape distance
        move_y = (dy / distance) * avoidance_distance

        return (move_x, move_y)  # Return escape vector

    def attempt_recovery(self):
        """Attempt to recover robot from stuck state"""
        print(f" Attempting recovery for stuck robot at {self.position}")

        # List of possible movement directions
        directions = [
            (3, 0), (-3, 0), (0, 3), (0, -3),  # Cardinal directions
            (2, 2), (-2, 2), (2, -2), (-2, -2),  # Diagonal directions
            (4, 1), (1, 4), (-4, 1), (1, -4)  # Additional directions
        ]

        for dx, dy in directions:  # Try all directions
            new_x = self.position[0] + dx  # Calculate new X
            new_y = self.position[1] + dy  # Calculate new Y

            # Check environment boundaries
            new_x = max(0, min(new_x, self.environment.width))  # Ensure X between 0 and environment width
            new_y = max(0, min(new_y, self.environment.height))  # Ensure Y between 0 and environment height

            # Check for no collision
            if not self.is_collision_with_obstacles((new_x, new_y)):
                # Check that path is safe
                if self.environment.is_line_feasible(self.position, (new_x, new_y)):
                    self.position = (new_x, new_y)  # Update robot position
                    self.avoidance_mode = False  # Exit avoidance mode
                    self.wait_counter = 0  # Reset wait counter
                    self.stuck_counter = 0  # Reset stall counter
                    self.trail.append(self.position)  # Add new position to trail
                    print(f" Recovery successful! Moved to {self.position}")
                    return True  # Recovery successful

        # If all organized attempts fail, try random movement
        for _ in range(10):  # 10 random attempts
            new_x = self.position[0] + random.uniform(-5, 5)  # Random X movement
            new_y = self.position[1] + random.uniform(-5, 5)  # Random Y movement

            # Check boundaries
            new_x = max(0, min(new_x, self.environment.width))
            new_y = max(0, min(new_y, self.environment.height))

            if not self.is_collision_with_obstacles((new_x, new_y)):  # If position is safe
                self.position = (new_x, new_y)  # Update position
                self.trail.append(self.position)  # Add to trail
                print(f" Random recovery move to {self.position}")
                return True  # Random recovery successful

        print(" Recovery failed! Robot remains stuck.")  # All recovery attempts failed
        return False  # Recovery failed

    def move(self):
        """Move robot one step"""
        if self.reached_goal:  # If robot has reached goal
            return True  # Return True (do not move)

        #  Check for stalling
        if len(self.trail) > 10:  # If there are at least 10 positions in trail
            recent_positions = self.trail[-10:]  # Take last 10 positions
            # Check if robot has been in same position for 10 consecutive steps
            if all(abs(p[0] - recent_positions[0][0]) < 0.1 and
                    abs(p[1] - recent_positions[0][1]) < 0.1
                    for p in recent_positions):
                self.stuck_counter += 1  # Increase stall counter
                if self.stuck_counter > self.max_stuck_steps:  # If counter exceeds maximum
                    print(f" Robot stuck at {self.position} for {self.stuck_counter} steps!")
                    if self.attempt_recovery():  # Attempt recovery
                        self.stuck_counter = 0  # Reset counter if recovery successful
                    else:
                        # If recovery fails, try going directly to goal
                        print(" Attempting direct path to goal...")
                        if self.environment.is_line_feasible(self.position, self.environment.goal):
                            self.path = [self.position, self.environment.goal]  # Direct path to goal
                            self.current_segment = 0  # Reset pointer
            else:
                self.stuck_counter = 0  # Reset counter if robot moved

        # If in avoidance mode, wait for a few frames
        if self.wait_counter > 0:  # If wait counter > 0
            self.wait_counter -= 1  # Decrease counter by 1
            return False  # Return False (do not move in this step)

        # Check if current position is in collision
        if self.is_collision_with_obstacles(self.position):  # If current position collides with obstacle
            self.collision_detected = True  # Record collision detection
            self.avoidance_mode = True  # Switch to avoidance mode
            self.wait_counter = 10  # Wait 10 steps
            print(f" COLLISION DETECTED! Robot at {self.position} is inside obstacle. Waiting...")
            return False  # Do not move in this step

        if self.current_segment >= len(self.path) - 1:  # If robot has finished all path segments
            # Moving to final goal
            current_point = self.position  # Take current robot position
            goal_point = self.environment.goal  # Take goal position from environment

            # Check if direct path to goal is safe
            if not self.environment.is_line_feasible(current_point, goal_point):  # If direct line to goal is not safe
                self.avoidance_mode = True  # Switch to avoidance mode
                self.wait_counter = 5  # Wait 5 steps
                return False  # Do not move in this step

            dx = goal_point[0] - current_point[0]  # Calculate X difference between goal and current position
            dy = goal_point[1] - current_point[1]  # Calculate Y difference between goal and current position
            distance = math.sqrt(dx**2 + dy**2)  # Calculate distance to goal

            #  Replace goal reaching condition
            if distance < self.goal_threshold:  # If distance is less than goal reaching threshold
                self.position = goal_point  # Place robot directly on goal
                self.reached_goal = True  # Record goal reached
                self.trail.append(self.position)  # Add goal to traveled trail
                print(f" Goal reached! Final position: {self.position}")
                return True  # Goal reached

            move_distance = min(self.speed, distance)  # Determine movement distance (whichever is smaller)
            ratio = move_distance / distance  # Calculate movement ratio

            new_x = current_point[0] + dx * ratio  # Calculate new X coordinate
            new_y = current_point[1] + dy * ratio  # Calculate new Y coordinate

            # Check if new position is safe
            if not self.is_collision_with_obstacles((new_x, new_y)):  # If new position is safe
                self.position = (new_x, new_y)  # Update robot position
                self.trail.append(self.position)  # Add new position to traveled trail
                self.distance_traveled += move_distance  # Add movement distance to total distance
                self.avoidance_mode = False  # Exit avoidance mode
            else:
                self.avoidance_mode = True  # Enter avoidance mode
                self.wait_counter = 5  # Wait 5 steps

            return False  # Goal not reached yet

        # Normal movement between path points
        current_point = self.path[self.current_segment]  # Take current point from path
        next_point = self.path[self.current_segment + 1]  # Take next point from path

        # Calculate distance between robot and current path point
        dist_to_current = math.sqrt((self.position[0]-current_point[0])**2 +
                                   (self.position[1]-current_point[1])**2)

        #  Modify waypoint transition condition
        if dist_to_current > self.waypoint_threshold:  # If distance is greater than waypoint threshold
            # Move towards current waypoint
            dx = current_point[0] - self.position[0]  # Calculate X difference between current point and robot
            dy = current_point[1] - self.position[1]  # Calculate Y difference between current point and robot
            distance = math.sqrt(dx**2 + dy**2)  # Calculate total distance

            move_distance = min(self.speed, distance)  # Determine movement distance
            ratio = move_distance / distance  # Calculate movement ratio

            new_x = self.position[0] + dx * ratio  # Calculate new X
            new_y = self.position[1] + dy * ratio  # Calculate new Y

            # Check if new position is safe and path is feasible
            if (not self.is_collision_with_obstacles((new_x, new_y)) and
                 self.environment.is_line_feasible(self.position, (new_x, new_y))):  # If new position is safe and line is feasible
                self.position = (new_x, new_y)  # Update position
                self.trail.append(self.position)  # Add to traveled trail
                self.distance_traveled += move_distance  # Add distance
                self.avoidance_mode = False  # Exit avoidance mode

            else:
                # Find nearest obstacle and avoid it
                nearest_obstacle = None  # Initialize variable for nearest obstacle
                min_distance = float('inf')  # Initial infinite value for distance

                for obstacle in self.environment.obstacles:  # Iterate over all obstacles
                    if obstacle.is_dynamic:  # Only dynamic obstacles
                        # Calculate obstacle center
                        center_x = sum(v[0] for v in obstacle.vertices) / len(obstacle.vertices)
                        center_y = sum(v[1] for v in obstacle.vertices) / len(obstacle.vertices)
                        # Calculate distance between robot and obstacle center
                        dist = math.sqrt((self.position[0]-center_x)**2 + (self.position[1]-center_y)**2)
                        if dist < min_distance:  # If this obstacle is closer
                            min_distance = dist  # Update closest distance
                            nearest_obstacle = obstacle  # Update closest obstacle

                if nearest_obstacle:  # If a nearby obstacle was found
                    avoid_dx, avoid_dy = self.find_avoidance_direction(nearest_obstacle)  # Calculate escape direction
                    new_x = self.position[0] + avoid_dx * 0.5  # Calculate new position towards escape (half distance)
                    new_y = self.position[1] + avoid_dy * 0.5

                    # Ensure new position is within bounds and safe
                    new_x = max(0, min(new_x, self.environment.width))  # Ensure new X is within bounds
                    new_y = max(0, min(new_y, self.environment.height))  # Ensure new Y is within bounds

                    if not self.is_collision_with_obstacles((new_x, new_y)):  # If new position is safe
                        self.position = (new_x, new_y)  # Update robot position
                        self.trail.append(self.position)  # Add to traveled trail
                        # Add traveled distance (half escape distance)
                        self.distance_traveled += math.sqrt(avoid_dx**2 + avoid_dy**2) * 0.5
                        self.avoidance_mode = True  # Enter avoidance mode
                        print(f"🔄 AVOIDING obstacle at position {self.position}")
        else:
            self.current_segment += 1  # Move to next point in path
            print(f" Reached waypoint {self.current_segment-1}, moving to next")
        return False  # Goal not reached yet


class DynamicGeneticAlgorithm:
    def __init__(self, env, population_size=40, crossover_prob=0.75, mutation_prob=0.3,
                   elitism_count=2, tournament_size=3, memory_size=10, random_immigrants_ratio=0.2):
        """Initialize dynamic genetic algorithm

        Parameters:
        env: simulation environment
        population_size: population size (number of paths)
        crossover_prob: crossover probability (75%)
        mutation_prob: mutation probability (30%)
        elitism_count: number of elite (best paths that go directly to next generation)
        tournament_size: tournament size (for parent selection)
        memory_size: memory size (to store previous best solutions)
        random_immigrants_ratio: random immigrants ratio (20%)
        """
        self.env = env  # Environment
        self.population_size = population_size  # Population size
        self.crossover_prob = crossover_prob  # Crossover probability
        self.mutation_prob = mutation_prob  # Mutation probability
        self.elitism_count = elitism_count  # Number of elite
        self.tournament_size = tournament_size  # Tournament size
        self.memory_size = memory_size  # Memory size
        self.random_immigrants_ratio = random_immigrants_ratio  # Immigrants ratio

        self.population = []  # Current population (list of chromosomes)
        self.memory = []  # Memory of previous solutions
        self.generation = 0  # Number of generations
        self.best_fitness_history = []  # History of best fitness
        self.average_fitness_history = []  # History of average fitness
        self.environment_changes = 0  # Number of environment changes

    def initialize_population(self):
        """Create initial population of random paths"""
        self.population = []  # Reset population

        # Create half of population randomly
        for _ in range(self.population_size // 2):  # Number of iterations = half population size
            num_points = random.randint(3, 7)  # Random number of points between 3 and 7
            self.population.append(self.generate_random_chromosome(num_points))  # Add random chromosome

        # Complete population with crossover
        for _ in range(self.population_size - len(self.population)):  # Until population size is complete
            if len(self.population) >= 2:  # If there are at least two chromosomes
                parent1, parent2 = random.sample(self.population, 2)  # Select two random parents
                child = self.one_point_crossover(parent1, parent2)[0]  # Crossover to produce child
                self.population.append(child)  # Add child to population
            else:
                num_points = random.randint(3, 7)  # Random number of points
                self.population.append(self.generate_random_chromosome(num_points))  # Add random chromosome

        self.evaluate_population()  # Evaluate fitness of all paths in population

    def generate_random_point(self):
        """Generate a random safe point (no obstacle collision)"""
        while True:  # Infinite loop until safe point found
            x = random.randint(0, self.env.width)  # Generate random X coordinate between 0 and environment width
            y = random.randint(0, self.env.height)  # Generate random Y coordinate between 0 and environment height
            if self.env.is_point_feasible(x, y):  # If point is safe
                return (x, y)  # Return coordinates

    def generate_random_chromosome(self, num_points=5):
        """Generate a random chromosome (path)"""
        points = [self.env.start]  # Start path with start point
        for _ in range(num_points):  # Add specified number of random points
            points.append(self.generate_random_point())  # Add random safe point
        points.append(self.env.goal)  # End path with goal point
        return Chromosome(points)  # Create chromosome object and return

    def evaluate_population(self):
        """Calculate fitness of all chromosomes in population"""
        for chrom in self.population:  # Iterate over all chromosomes in population
            chrom.calculate_fitness(self.env)  # Calculate fitness for each chromosome

    def update_memory(self):
        """Update memory of previous good solutions"""
        sorted_pop = sorted(self.population, key=lambda x: x.fitness, reverse=True)  # Sort population descending by fitness

        for chrom in sorted_pop[:self.elitism_count]:  # Iterate over best chromosomes (elite)
            if len(self.memory) < self.memory_size:  # If memory is not full
                self.memory.append(copy.deepcopy(chrom))  # Add copy of chromosome
            else:
                worst_in_memory = min(self.memory, key=lambda x: x.fitness)  # Find worst solution in memory
                if chrom.fitness > worst_in_memory.fitness:  # If new solution is better
                    self.memory.remove(worst_in_memory)  # Remove worst
                    self.memory.append(copy.deepcopy(chrom))  # Add new

        self.memory.sort(key=lambda x: x.fitness, reverse=True)  # Sort memory descending
        self.memory = self.memory[:self.memory_size]  # Keep only best memory_size solutions

    def apply_memory_with_random_immigrants(self):
        """Apply MRI technique (Memory + Random Immigrants) when environment changes"""
        new_population = []  # Create empty new population

        memory_count = min(len(self.memory), self.population_size // 3)  # Calculate number of solutions from memory
        for i in range(memory_count):  # Iterate over best solutions in memory
            memory_chrom = copy.deepcopy(self.memory[i])  # Copy chromosome from memory
            memory_chrom.points[0] = self.env.start  # Update start point
            memory_chrom.points[-1] = self.env.goal  # Update goal point
            memory_chrom.calculate_fitness(self.env)  # Re-evaluate in new environment
            new_population.append(memory_chrom)  # Add to new population

        immigrant_count = int(self.population_size * self.random_immigrants_ratio)  # Calculate number of random immigrants
        for _ in range(immigrant_count):  # Add immigrants
            new_population.append(self.generate_random_chromosome(random.randint(3, 7)))  # Add random chromosome

        remaining_count = self.population_size - len(new_population)  # Calculate remaining count to complete population
        if remaining_count > 0:  # If there is remaining space
            sorted_current = sorted(self.population, key=lambda x: x.fitness, reverse=True)  # Sort current population
            for i in range(min(remaining_count, len(sorted_current))):  # Add best current solutions
                adapted_chrom = copy.deepcopy(sorted_current[i])  # Copy chromosome
                adapted_chrom.points[0] = self.env.start  # Update start
                adapted_chrom.points[-1] = self.env.goal  # Update goal
                adapted_chrom.calculate_fitness(self.env)  # Re-evaluate
                new_population.append(adapted_chrom)  # Add to new population

        self.population = new_population  # Set new population
        self.environment_changes += 1  # Increase environment change counter
        print(f"Environment change detected! Applied MRI technique. Change #{self.environment_changes}")

    def detect_environment_change(self):
        """Detect if environment has changed (obstacle added, goal changed, etc.)"""
        if not self.population:  # If population is empty
            return False  # No change

        best_chrom = max(self.population, key=lambda x: x.fitness)  # Find best chromosome in population
        current_fitness = best_chrom.calculate_fitness(self.env)  # Recalculate its fitness in current environment

        # If path is not feasible or its new fitness is less than 50% of its old fitness
        if not best_chrom.is_feasible or current_fitness < best_chrom.fitness * 0.5:
            return True  # There is a change in environment

        return False  # No change

    def elitist_selection(self):
        """Select best chromosomes directly (elite)"""
        sorted_pop = sorted(self.population, key=lambda x: x.fitness, reverse=True)  # Sort population descending
        return sorted_pop[:self.elitism_count]  # Return first elitism_count chromosomes (best)

    def tournament_selection(self):
        """Select a parent using tournament selection"""
        tournament = random.sample(self.population, self.tournament_size)  # Randomly select tournament_size chromosomes
        return max(tournament, key=lambda x: x.fitness)  # Return chromosome with highest fitness

    def one_point_crossover(self, parent1, parent2):
        """Single point crossover (traditional)"""
        if len(parent1.points) < 3 or len(parent2.points) < 3:  # If either parent is too short
            return parent1, parent2  # Return parents as is

        crossover_point1 = random.randint(1, len(parent1.points) - 2)  # Select random crossover point for parent 1
        crossover_point2 = random.randint(1, len(parent2.points) - 2)  # Select random crossover point for parent 2

        child1_points = parent1.points[:crossover_point1] + parent2.points[crossover_point2:]  # Create child 1
        child2_points = parent2.points[:crossover_point2] + parent1.points[crossover_point1:]  # Create child 2

        child1_points[0] = self.env.start  # Ensure correct start for child 1
        child1_points[-1] = self.env.goal  # Ensure correct goal for child 1
        child2_points[0] = self.env.start  # Ensure correct start for child 2
        child2_points[-1] = self.env.goal  # Ensure correct goal for child 2

        return Chromosome(child1_points), Chromosome(child2_points)  # Return both children

    def intelligent_crossover(self, parent1, parent2):
        """Intelligent crossover that selects best points from both parents"""
        child_points = [self.env.start]  # Start path with start point
        current_point = self.env.start  # Current point (starts at start)

        max_iterations = 20  # Maximum attempts (to prevent infinite loop)
        iteration = 0  # Attempt counter

        while current_point != self.env.goal and iteration < max_iterations:  # Repeat until reaching goal or attempts exhausted
            iteration += 1  # Increase attempt counter

            idx1 = self.find_point_index(parent1.points, current_point)  # Find index of current point in parent 1
            idx2 = self.find_point_index(parent2.points, current_point)  # Find index of current point in parent 2

            if idx1 == -1 and idx2 == -1:  # If point not found in either parent
                break  # Stop

            next_points = []  # List of possible next points
            if idx1 != -1 and idx1 + 1 < len(parent1.points):  # If there is a next point in parent 1
                next_points.append(parent1.points[idx1 + 1])  # Add next point from parent 1
            if idx2 != -1 and idx2 + 1 < len(parent2.points):  # If there is a next point in parent 2
                next_points.append(parent2.points[idx2 + 1])  # Add next point from parent 2

            if not next_points:  # If no next points
                break  # Stop

            best_point = None  # Initialize best point
            best_score = float('inf')  # Best score (starts at infinity)

            for point in next_points:  # Evaluate all possible next points
                is_feasible = self.env.is_line_feasible(current_point, point)  # Is line feasible?
                distance_to_goal = self.calculate_distance(point, self.env.goal)  # Distance to goal

                score = distance_to_goal  # Score = distance to goal
                if not is_feasible:  # If line is infeasible
                    score += 1000  # Add large penalty

                if score < best_score:  # If this point is better
                    best_score = score  # Update best score
                    best_point = point  # Update best point

            if best_point is None and next_points:  # If no point selected
                best_point = next_points[0]  # Take first point

            child_points.append(best_point)  # Add best point to new path
            current_point = best_point  # Update current point

        if child_points[-1] != self.env.goal:  # If last point is not the goal
            child_points.append(self.env.goal)  # Add goal point

        return Chromosome(child_points)  # Return new chromosome

    def find_point_index(self, points, target_point):
        """Find index of a point in a list"""
        for i, point in enumerate(points):  # Iterate over points with index
            if point == target_point:  # If point found
                return i  # Return index
        return -1  # If point not found

    def calculate_distance(self, point1, point2):
        """Calculate distance between two points (Pythagorean theorem)"""
        return math.sqrt((point1[0] - point2[0])**2 + (point1[1] - point2[1])**2)

    def mutate(self, chromosome):
        """Apply mutation to a chromosome"""
        mutated = copy.deepcopy(chromosome)  # Copy chromosome

        if random.random() < self.mutation_prob:  # If random number is less than mutation probability (30%)
            mutation_type = random.choice(['add', 'delete', 'change', 'shorten', 'correct'])  # Choose random mutation type

            if mutation_type == 'add' and len(mutated.points) < 15:  # If type is "add" and there is space
                self.add_node_mutation(mutated)  # Apply add node mutation
            elif mutation_type == 'delete' and len(mutated.points) > 3:  # If type is "delete" and enough points
                self.delete_node_mutation(mutated)  # Apply delete node mutation
            elif mutation_type == 'change':  # If type is "change"
                self.change_node_mutation(mutated)  # Apply change node mutation
            elif mutation_type == 'shorten' and len(mutated.points) > 3:  # If type is "shorten" and enough points
                self.shorten_path_mutation(mutated)  # Apply shorten path mutation
            elif mutation_type == 'correct':  # If type is "correct"
                self.correct_path_mutation(mutated)  # Apply correct path mutation

        mutated.calculate_fitness(self.env)  # Recalculate fitness after mutation
        return mutated  # Return mutated chromosome

    def add_node_mutation(self, chromosome):
        """Add node mutation"""
        if len(chromosome.points) >= 2:  # If there are at least two points
            idx = random.randint(1, len(chromosome.points) - 1)  # Select random insertion position
            new_point = self.generate_random_point()  # Generate random point
            chromosome.points.insert(idx, new_point)  # Insert new point

    def delete_node_mutation(self, chromosome):
        """Delete node mutation"""
        if len(chromosome.points) > 3:  # If there are more than 3 points
            idx = random.randint(1, len(chromosome.points) - 2)  # Select random deletion position
            chromosome.points.pop(idx)  # Delete point

    def change_node_mutation(self, chromosome):
        """Change node mutation"""
        if len(chromosome.points) > 2:  # If there are more than 2 points
            idx = random.randint(1, len(chromosome.points) - 2)  # Select random change position
            new_point = self.generate_random_point()  # Generate random point
            chromosome.points[idx] = new_point  # Replace old point with new

    def shorten_path_mutation(self, chromosome):
        """Shorten path mutation by removing unnecessary points"""
        if len(chromosome.points) <= 3:  # If path is too short
            return  # Do nothing

        points_to_remove = []  # List of points to delete
        for i in range(1, len(chromosome.points) - 2):  # Iterate over internal points
            point_before = chromosome.points[i-1]  # Previous point
            point_after = chromosome.points[i+1]  # Next point

            if self.env.is_line_feasible(point_before, point_after):  # If line between previous and next is feasible
                points_to_remove.append(i)  # Add index to deletion list

        for idx in sorted(points_to_remove, reverse=True):  # Delete points from last to first
            if len(chromosome.points) > 3:  # If there are more than 3 points
                chromosome.points.pop(idx)  # Delete point

    def correct_path_mutation(self, chromosome):
        """Correct path mutation by adding intermediate points at collisions"""
        if chromosome.is_feasible:  # If path is already feasible
            return  # Do nothing

        new_points = [self.env.start]  # Start new path with start point

        for i in range(len(chromosome.points) - 1):  # Iterate over path segments
            current_point = chromosome.points[i]  # Current point
            next_point = chromosome.points[i + 1]  # Next point

            if not self.env.is_line_feasible(current_point, next_point):  # If segment is not feasible
                mid_point = self.find_feasible_midpoint(current_point, next_point)  # Find safe intermediate point
                if mid_point:  # If intermediate point found
                    new_points.append(mid_point)  # Add intermediate point
            new_points.append(next_point)  # Add next point

        unique_points = []  # List for unique points
        for point in new_points:  # Iterate over all points
            if point not in unique_points:  # If point is not already in list
                unique_points.append(point)  # Add it

        chromosome.points = unique_points  # Update chromosome points

    def find_feasible_midpoint(self, point1, point2):
        """Find a safe midpoint between two points"""
        mid_x = (point1[0] + point2[0]) // 2  # Calculate X midpoint
        mid_y = (point1[1] + point2[1]) // 2  # Calculate Y midpoint

        if self.env.is_point_feasible(mid_x, mid_y):  # If midpoint is safe
            return (mid_x, mid_y)  # Return it

        for _ in range(10):  # 10 attempts to find nearby safe point
            offset_x = random.randint(-10, 10)  # Random X offset
            offset_y = random.randint(-10, 10)  # Random Y offset
            new_x = mid_x + offset_x  # Calculate new X
            new_y = mid_y + offset_y  # Calculate new Y

            if self.env.is_point_feasible(new_x, new_y):  # If new point is safe
                return (new_x, new_y)  # Return it

        return None  # If all attempts fail

    def run_generation(self):
        """Execute one generation of genetic algorithm"""
        if self.detect_environment_change():  # Detect environment changes
            self.apply_memory_with_random_immigrants()  # Apply MRI technique

        new_population = []  # Create empty new population

        elites = self.elitist_selection()  # Select elite
        new_population.extend(elites)  # Add them to new population

        while len(new_population) < self.population_size:  # Until population size is complete
            parent1 = self.tournament_selection()  # Select parent 1
            parent2 = self.tournament_selection()  # Select parent 2

            if random.random() < self.crossover_prob:  # 75% probability for crossover
                child = self.intelligent_crossover(parent1, parent2)  # Intelligent crossover
                new_population.append(child)  # Add child to new population
            else:
                if len(new_population) < self.population_size:  # If there is space
                    new_population.append(copy.deepcopy(parent1))  # Add copy of parent

        for i in range(len(new_population)):  # Iterate over new population
            if i >= self.elitism_count:  # If not elite
                new_population[i] = self.mutate(new_population[i])  # Apply mutation

        self.population = new_population  # Update population
        self.evaluate_population()  # Evaluate new population

        self.update_memory()  # Update memory

        self.generation += 1  # Increase generation counter

        self.record_statistics()  # Record statistics

    def record_statistics(self):
        """Record statistics for current generation"""
        fitnesses = [chrom.fitness for chrom in self.population]  # Extract fitness values
        self.best_fitness_history.append(max(fitnesses) if fitnesses else 0)  # Add best fitness to history
        self.average_fitness_history.append(sum(fitnesses) / len(fitnesses) if fitnesses else 0)  # Add average fitness

    def evolve(self, generations=100, dynamic_events=None):
        """Run genetic algorithm for specified number of generations"""
        print(f"Starting dynamic evolution for {generations} generations...")  # Start message

        if dynamic_events is None:  # If no dynamic events provided
            dynamic_events = []  # Empty list

        event_index = 0  # Event index

        for gen in range(generations):  # Iterate over generations
            if event_index < len(dynamic_events) and gen >= dynamic_events[event_index]['generation']:  # If there is an event in this generation
                event = dynamic_events[event_index]  # Take current event
                self.trigger_dynamic_event(event)  # Execute event
                event_index += 1  # Increase event index

            self.env.update_dynamic_obstacles()  # Update dynamic obstacles

            self.run_generation()  # Execute one generation

            if gen % 10 == 0:  # Every 10 generations
                stats = self.get_statistics()  # Get statistics
                print(f"Generation {gen}: Best fitness = {stats['best_fitness']:.6f}, "
                      f"Best distance = {stats['best_distance']:.2f}")

        print("Dynamic evolution completed!")  # Completion message

    def trigger_dynamic_event(self, event):
        """Execute a dynamic event (add obstacle, change goal)"""
        event_type = event['type']  # Event type

        if event_type == 'add_obstacle':  # If event is add obstacle
            self.env.add_random_obstacle(size=event.get('size', 5),  # Add random obstacle
                                       is_dynamic=event.get('dynamic', False))
            print(f"Dynamic event: Added new obstacle at generation {self.generation}")  # Message

        elif event_type == 'change_goal':  # If event is change goal
            if event.get('new_goal'):  # If there is a new goal
                new_goal = event['new_goal']  # Take new goal
                self.env.goal = new_goal  # Update goal
                print(f"Dynamic event: Goal changed to {self.env.goal} at generation {self.generation}")  # Message

    def get_best_chromosome(self):
        """Get best chromosome in population"""
        if not self.population:  # If population is empty
            return None  # Return None
        return max(self.population, key=lambda x: x.fitness)  # Return chromosome with highest fitness

    def get_statistics(self):
        """Collect statistics of current population"""
        if not self.population:  # If population is empty
            return {}  # Return empty dictionary

        fitnesses = [chrom.fitness for chrom in self.population]  # Fitness values
        distances = [chrom.total_distance for chrom in self.population]  # Distances
        feasible_count = sum(1 for chrom in self.population if chrom.is_feasible)  # Number of feasible paths

        return {
            'best_fitness': max(fitnesses),  # Best fitness
            'worst_fitness': min(fitnesses),  # Worst fitness
            'average_fitness': sum(fitnesses) / len(fitnesses),  # Average fitness
            'best_distance': min(distances),  # Best distance (shortest)
            'worst_distance': max(distances),  # Worst distance (longest)
            'average_distance': sum(distances) / len(distances),  # Average distance
            'feasible_ratio': feasible_count / len(self.population),  # Ratio of feasible paths
            'generation': self.generation,  # Generation number
            'environment_changes': self.environment_changes,  # Number of environment changes
            'memory_size': len(self.memory)  # Memory size
        }


class MatplotlibAnimation:
    def __init__(self, env, robot, best_path):
        """Initialize Matplotlib animation"""
        self.env = env  # Environment
        self.robot = robot  # Robot
        self.best_path = best_path  # Best path
        self.fig = None  # Initialize figure variable
        self.ax = None  # Initialize axes variable
        self.animation = None  # Initialize animation variable

    def simulate_movement(self):
        """Start and run visual robot simulation"""
        print("\n Starting LIVE robot animation with Matplotlib...")  # Start message
        self.robot.set_path(self.best_path.points)  # Set best path for robot

        required_steps = self.calculate_required_steps()  # Calculate required steps
        print(f" Estimated steps to reach goal: {required_steps}")  # Print number of steps

        self.fig, self.ax = plt.subplots(figsize=(12, 10))  # Create new drawing window

        self.animation = FuncAnimation(  # Create animation
            self.fig,
            self.animate,  # Drawing function for each frame
            frames=required_steps + 100,  # Number of frames (steps + 100 reserve)
            interval=100,  # Interval between frames (100 milliseconds)
            repeat=False,  # No repetition
            blit=False  # Don't use blit technique (for complex graphics)
        )

        print(" Animation started! Close the window to stop.")  # Message
        plt.show()  # Display window

        if self.robot.reached_goal:  # If robot reached goal
            print(f" Robot reached goal!")  # Message
            print(f" Total distance traveled: {self.robot.distance_traveled:.2f}")  # Distance traveled
            print(f" Optimal path length: {self.best_path.total_distance:.2f}")  # Optimal path length
        else:
            print(f"Robot did not reach goal within animation frames")  # Message

        print(" Animation completed!")  # Completion message

    def animate(self, frame):
        """Draw a single frame of the animation"""
        self.ax.clear()  # Clear previous drawing from axes

        for obstacle in self.env.obstacles:  # Draw obstacles
            vertices = obstacle.vertices  # Obstacle coordinates
            x_coords = [v[0] for v in vertices] + [vertices[0][0]]  # X coordinates with polygon closure
            y_coords = [v[1] for v in vertices] + [vertices[0][1]]  # Y coordinates with polygon closure

            color = 'orange' if obstacle.is_dynamic else 'red'  # Dynamic obstacles orange
            alpha = 0.6 if obstacle.is_dynamic else 0.7  # Transparency
            label = "Dynamic Obstacles" if obstacle.is_dynamic else "Static Obstacles"  # Label
            self.ax.fill(x_coords, y_coords, color, alpha=alpha, label=label)  # Draw filled polygon

            # Add velocity indicator for dynamic obstacles
            if obstacle.is_dynamic:  # If obstacle is dynamic
                center_x = sum(v[0] for v in vertices) / len(vertices)  # X center
                center_y = sum(v[1] for v in vertices) / len(vertices)  # Y center
                dx, dy = obstacle.velocity  # Speed
                if dx != 0 or dy != 0:  # If moving
                    # Draw arrow showing movement direction
                    self.ax.arrow(center_x, center_y, dx*3, dy*3, head_width=2,
                                 head_length=1, fc='yellow', ec='yellow', alpha=0.8)

        if self.best_path.points:  # If there is an optimal path
            x_coords = [p[0] for p in self.best_path.points]  # X coordinates of path
            y_coords = [p[1] for p in self.best_path.points]  # Y coordinates of path
            self.ax.plot(x_coords, y_coords, 'b-', linewidth=3, label='GA Optimized Path', alpha=0.8)  # Draw path
            self.ax.plot(x_coords, y_coords, 'bo', markersize=6, alpha=0.7)  # Draw path points

        if self.robot.trail:  # If there is robot trail
            trail_x = [p[0] for p in self.robot.trail]  # X coordinates of trail
            trail_y = [p[1] for p in self.robot.trail]  # Y coordinates of trail
            self.ax.plot(trail_x, trail_y, 'g-', linewidth=2, alpha=0.8, label='Robot Trail')  # Draw robot trail

        # ⭐⭐ Improved robot color to indicate stall state ⭐⭐
        robot_color = 'red' if self.robot.collision_detected else 'lime'  # Red if collision, green if safe
        if self.robot.stuck_counter > 10:  # If robot is stuck
            robot_color = 'purple'  # Purple color to indicate stall

        robot_circle = plt.Circle(self.robot.position, 2.5, color=robot_color, alpha=0.9,  # Draw robot as circle
                                label='Robot', edgecolor='darkgreen', linewidth=2)
        self.ax.add_patch(robot_circle)  # Add circle to drawing

        if len(self.robot.trail) > 1:  # If there is a previous position
            prev_pos = self.robot.trail[-2]  # Previous position
            dx = self.robot.position[0] - prev_pos[0]  # X difference
            dy = self.robot.position[1] - prev_pos[1]  # Y difference
            if dx != 0 or dy != 0:  # If moved
                # Draw arrow showing robot movement direction
                self.ax.arrow(self.robot.position[0], self.robot.position[1],
                             dx, dy, head_width=1.5, head_length=2,
                             fc='darkgreen', ec='darkgreen', alpha=0.8)

        self.ax.plot(self.env.start[0], self.env.start[1], 'go', markersize=20,  # Draw start point
                    label='Start', markeredgecolor='black', markeredgewidth=2)
        self.ax.plot(self.env.goal[0], self.env.goal[1], 'ro', markersize=20,  # Draw goal point
                    label='Goal', markeredgecolor='black', markeredgewidth=2)

        if not self.robot.reached_goal:  # If robot hasn't reached goal yet
            self.env.update_dynamic_obstacles()  # Update dynamic obstacle positions
            self.robot.move()  # Move robot one step

        status = "GOAL REACHED! " if self.robot.reached_goal else f"Moving... Frame: {frame}"  # Robot status
        if self.robot.collision_detected:  # If collision detected
            status = "COLLISION! Waiting..." + status  # Update status
        if self.robot.avoidance_mode:  # If in avoidance mode
            status = "AVOIDING Obstacle! " + status  # Update status
        if self.robot.stuck_counter > 10:  # If robot is stuck
            status = "STUCK! Recovering... " + status  # Update status

        goal_distance = math.sqrt((self.robot.position[0]-self.env.goal[0])**2 +  # Calculate distance to goal
                                (self.robot.position[1]-self.env.goal[1])**2)

        self.ax.set_title(f'Enhanced GA Robot Path Planning - {status}\n'  # Set title
                         f'Distance Traveled: {self.robot.distance_traveled:.1f} | '
                         f'Distance to Goal: {goal_distance:.1f} | '
                         f'Time Step: {self.env.time_step}',
                         fontsize=14, fontweight='bold')

        self.ax.legend(loc='upper right', fontsize=10)  # Add legend
        self.ax.set_xlim(0, self.env.width)  # Set X axis limits
        self.ax.set_ylim(0, self.env.height)  # Set Y axis limits
        self.ax.grid(True, alpha=0.3)  # Show grid
        self.ax.set_aspect('equal')  # Make axes equal in scale

        self.ax.set_xlabel('X Position')  # Label X axis
        self.ax.set_ylabel('Y Position')  # Label Y axis

        if frame % 20 == 0 and not self.robot.reached_goal:  # Every 20 frames
            print(f"   Frame {frame}: Position {self.robot.position}, Distance to goal: {goal_distance:.1f}")  # Print information

        return []  # Return empty list (required for FuncAnimation)

    def calculate_required_steps(self):
        """Calculate number of steps required to reach goal"""
        if not self.best_path.points:  # If there is no path
            return 200  # Return 200 frames default

        total_distance = 0  # Initialize total distance
        for i in range(len(self.best_path.points) - 1):  # Calculate optimal path distance
            point1 = self.best_path.points[i]  # First point
            point2 = self.best_path.points[i + 1]  # Second point
            total_distance += math.sqrt((point1[0]-point2[0])**2 + (point1[1]-point2[1])**2)  # Add distance

        last_point = self.best_path.points[-1]  # Last point in path
        goal_point = self.env.goal  # Goal point
        total_distance += math.sqrt((last_point[0]-goal_point[0])**2 + (last_point[1]-goal_point[1])**2)  # Add distance to goal

        estimated_steps = int(total_distance / self.robot.speed) + 50  # Calculate steps + 50 reserve
        return min(max(estimated_steps, 100), 400)  # Minimum 100 and maximum 400


def test_enhanced_ga():
    """Main function to test enhanced genetic algorithm"""
    print("=" * 70)  # Separator line
    print("Enhanced Genetic Algorithm for Mobile Robot Path Planning")  # Title
    print("As described in: 'Enhanced GA for Mobile Robot Path Planning in Static and Dynamic Environment'")  # Reference
    print("=" * 70)  # Separator line

    print("\nSelect Environment Type:")  # Environment type selection
    print("1. Static Environment ")  # Option 1: Static environment
    print("2. Dynamic Environment ")  # Option 2: Dynamic environment
    choice = input("Enter your choice (1 or 2): ").strip()  # Read user choice

    if choice == "1":  # If static environment selected
        print("\n" + "="*50)  # Separator line
        print("STATIC ENVIRONMENT TEST")  # Title
        print("="*50)  # Separator line

        env = Environment(100, 100)  # Create 100×100 environment

        # Add static obstacles
        env.add_obstacle(Obstacle([(30, 20), (50, 20), (50, 40), (30, 40)]))  # Obstacle 1
        env.add_obstacle(Obstacle([(60, 10), (80, 10), (80, 30), (60, 30)]))  # Obstacle 2
        env.add_obstacle(Obstacle([(0, 80), (20, 80), (20, 100), (0, 100)]))  # Obstacle 3
        env.add_obstacle(Obstacle([(60, 60), (80, 60), (80, 80), (60, 80)]))  # Obstacle 4

        env.set_start_goal(5, 5, 95, 95)  # Set start (5,5) and goal (95,95)

        dga = DynamicGeneticAlgorithm(  # Create dynamic genetic algorithm
            env=env,  # Environment
            population_size=40,  # Population size 40
            crossover_prob=0.75,  # Crossover probability 75%
            mutation_prob=0.3,  # Mutation probability 30%
            elitism_count=2,  # Number of elite 2
            tournament_size=3,  # Tournament size 3
            memory_size=10,  # Memory size 10
            random_immigrants_ratio=0.2  # Immigrants ratio 20%
        )

        print("Initial static environment:")  # Message
        env.visualize(title='Static Environment - Initial State')  # Display initial environment

        print("\n Running GA optimization for static environment...")  # Message
        dga.initialize_population()  # Initialize population
        dga.evolve(generations=100)  # Run 100 generations

        best_chrom = dga.get_best_chromosome()  # Get best path
        print(f"\n✅ Static Environment Results:")  # Results message
        print(f"   • Best distance: {best_chrom.total_distance:.2f}")  # Best distance
        print(f"   • Path feasible: {best_chrom.is_feasible}")  # Is path feasible?
        print(f"   • Generations: {dga.generation}")  # Number of generations

        robot = Robot(env.start, env)  # Create robot
        animation = MatplotlibAnimation(env, robot, best_chrom)  # Create animation

        env.visualize([best_chrom], title='Static Environment - GA Optimized Path')  # Display optimal path

        input("\nPress Enter to start LIVE robot animation...")  # Wait for user
        animation.simulate_movement()  # Start visual simulation

    else:  # If dynamic environment selected
        print("\n" + "="*50)  # Separator line
        print("DYNAMIC ENVIRONMENT TEST")  # Title
        print("="*50)  # Separator line

        env = Environment(100, 100)  # Create 100×100 environment

        # Mix of static and dynamic obstacles
        env.add_obstacle(Obstacle([(20, 20), (40, 20), (40, 40), (20, 40)]))  # Static obstacle 1
        env.add_obstacle(Obstacle([(60, 10), (80, 10), (80, 30), (60, 30)]))  # Static obstacle 2

        # Dynamic obstacles with low speeds for easier avoidance
        env.add_obstacle(Obstacle([(30, 60), (50, 60), (50, 80), (30, 80)],  # Dynamic obstacle 1
                                 is_dynamic=True, velocity=(0.3, 0.2)))

        env.add_obstacle(Obstacle([(70, 70), (85, 70), (85, 85), (70, 85)],  # Dynamic obstacle 2
                                 is_dynamic=True, velocity=(0.2, -0.3)))

        env.set_start_goal(5, 5, 95, 95)  # Set start (5,5) and goal (95,95)

        dga = DynamicGeneticAlgorithm(  # Create dynamic genetic algorithm
            env=env,  # Environment
            population_size=40,  # Population size 40
            crossover_prob=0.75,  # Crossover probability 75%
            mutation_prob=0.3,  # Mutation probability 30%
            elitism_count=2,  # Number of elite 2
            tournament_size=3,  # Tournament size 3
            memory_size=10,  # Memory size 10
            random_immigrants_ratio=0.2  # Immigrants ratio 20%
        )

        # Dynamic events that occur during execution
        dynamic_events = [
            {'generation': 25, 'type': 'add_obstacle', 'size': 6, 'dynamic': False},  # Generation 25: add static obstacle
            {'generation': 50, 'type': 'add_obstacle', 'size': 8, 'dynamic': True},   # Generation 50: add dynamic obstacle
            {'generation': 75, 'type': 'change_goal', 'new_goal': (90, 60)}           # Generation 75: change goal
        ]

        print("Initial dynamic environment:")  # Message
        env.visualize(title='Dynamic Environment - Initial State')  # Display initial environment

        print("\n Running GA optimization for dynamic environment...")  # Message
        dga.initialize_population()  # Initialize population
        dga.evolve(generations=100, dynamic_events=dynamic_events)  # Run 100 generations with dynamic events

        best_chrom = dga.get_best_chromosome()  # Get best path
        print(f"\n✅ Dynamic Environment Results:")  # Results message
        print(f"   • Best distance: {best_chrom.total_distance:.2f}")  # Best distance
        print(f"   • Path feasible: {best_chrom.is_feasible}")  # Is path feasible?
        print(f"   • Environment changes handled: {dga.environment_changes}")  # Number of environment changes handled
        print(f"   • Generations: {dga.generation}")  # Number of generations

        robot = Robot(env.start, env)  # Create robot
        animation = MatplotlibAnimation(env, robot, best_chrom)  # Create animation

        env.visualize([best_chrom], title='Dynamic Environment - GA Optimized Path')  # Display optimal path

        input("\nPress Enter to start LIVE robot animation...")  # Wait for user
        animation.simulate_movement()  # Start visual simulation

    print("\n" + "="*70)  # Separator line
    print("Simulation completed! Thank you for using Enhanced GA Path Planner!")  # Completion message
    print("="*70)  # Separator line


if __name__ == "__main__":
    """Main entry point of the program"""
    test_enhanced_ga()  # Run enhanced genetic algorithm test