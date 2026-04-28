import copy
import math
import random


class Chromosome:
    def __init__(self, points):
        """Initialize a new chromosome (path)."""
        self.points = points
        self.fitness = 0.0
        self.total_distance = 0.0
        self.collision_length = 0.0
        self.is_feasible = True

    def calculate_distance(self, point1, point2):
        return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

    def calculate_fitness(self, env, penalty_factor=1000):
        self.total_distance = 0.0
        self.collision_length = 0.0
        self.is_feasible = True

        for i in range(len(self.points) - 1):
            point1 = self.points[i]
            point2 = self.points[i + 1]

            segment_distance = self.calculate_distance(point1, point2)
            self.total_distance += segment_distance

            if not env.is_line_feasible(point1, point2):
                self.collision_length += segment_distance
                self.is_feasible = False

        total_cost = self.total_distance + (self.collision_length * penalty_factor)
        self.fitness = 1.0 / total_cost if total_cost > 0 else 0.0
        return self.fitness


class DynamicGeneticAlgorithm:
    def __init__(
        self,
        env,
        population_size=40,
        crossover_prob=0.75,
        mutation_prob=0.3,
        elitism_count=2,
        tournament_size=3,
        memory_size=10,
        random_immigrants_ratio=0.2,
    ):
        self.env = env
        self.population_size = population_size
        self.crossover_prob = crossover_prob
        self.mutation_prob = mutation_prob
        self.elitism_count = elitism_count
        self.tournament_size = tournament_size
        self.memory_size = memory_size
        self.random_immigrants_ratio = random_immigrants_ratio

        self.population = []
        self.memory = []
        self.generation = 0
        self.best_fitness_history = []
        self.average_fitness_history = []
        self.environment_changes = 0

    def initialize_population(self):
        self.population = []

        for _ in range(self.population_size // 2):
            num_points = random.randint(3, 7)
            self.population.append(self.generate_random_chromosome(num_points))

        for _ in range(self.population_size - len(self.population)):
            if len(self.population) >= 2:
                parent1, parent2 = random.sample(self.population, 2)
                child = self.one_point_crossover(parent1, parent2)[0]
                self.population.append(child)
            else:
                num_points = random.randint(3, 7)
                self.population.append(self.generate_random_chromosome(num_points))

        self.evaluate_population()

    def generate_random_point(self):
        while True:
            x = random.randint(0, self.env.width)
            y = random.randint(0, self.env.height)
            if self.env.is_point_feasible(x, y):
                return (x, y)

    def generate_random_chromosome(self, num_points=5):
        points = [self.env.start]
        for _ in range(num_points):
            points.append(self.generate_random_point())
        points.append(self.env.goal)
        return Chromosome(points)

    def evaluate_population(self):
        for chrom in self.population:
            chrom.calculate_fitness(self.env)

    def update_memory(self):
        sorted_pop = sorted(self.population, key=lambda x: x.fitness, reverse=True)
        for chrom in sorted_pop[: self.elitism_count]:
            if len(self.memory) < self.memory_size:
                self.memory.append(copy.deepcopy(chrom))
            else:
                worst_in_memory = min(self.memory, key=lambda x: x.fitness)
                if chrom.fitness > worst_in_memory.fitness:
                    self.memory.remove(worst_in_memory)
                    self.memory.append(copy.deepcopy(chrom))

        self.memory.sort(key=lambda x: x.fitness, reverse=True)
        self.memory = self.memory[: self.memory_size]

    def apply_memory_with_random_immigrants(self):
        new_population = []

        memory_count = min(len(self.memory), self.population_size // 3)
        for i in range(memory_count):
            memory_chrom = copy.deepcopy(self.memory[i])
            memory_chrom.points[0] = self.env.start
            memory_chrom.points[-1] = self.env.goal
            memory_chrom.calculate_fitness(self.env)
            new_population.append(memory_chrom)

        immigrant_count = int(self.population_size * self.random_immigrants_ratio)
        for _ in range(immigrant_count):
            new_population.append(self.generate_random_chromosome(random.randint(3, 7)))

        remaining_count = self.population_size - len(new_population)
        if remaining_count > 0:
            sorted_current = sorted(self.population, key=lambda x: x.fitness, reverse=True)
            for i in range(min(remaining_count, len(sorted_current))):
                adapted_chrom = copy.deepcopy(sorted_current[i])
                adapted_chrom.points[0] = self.env.start
                adapted_chrom.points[-1] = self.env.goal
                adapted_chrom.calculate_fitness(self.env)
                new_population.append(adapted_chrom)

        self.population = new_population
        self.environment_changes += 1
        print(f"Environment change detected! Applied MRI technique. Change #{self.environment_changes}")

    def detect_environment_change(self):
        if not self.population:
            return False

        best_chrom = max(self.population, key=lambda x: x.fitness)
        current_fitness = best_chrom.calculate_fitness(self.env)

        if not best_chrom.is_feasible or current_fitness < best_chrom.fitness * 0.5:
            return True

        return False

    def elitist_selection(self):
        sorted_pop = sorted(self.population, key=lambda x: x.fitness, reverse=True)
        return sorted_pop[: self.elitism_count]

    def tournament_selection(self):
        tournament = random.sample(self.population, self.tournament_size)
        return max(tournament, key=lambda x: x.fitness)

    def one_point_crossover(self, parent1, parent2):
        if len(parent1.points) < 3 or len(parent2.points) < 3:
            return parent1, parent2

        crossover_point1 = random.randint(1, len(parent1.points) - 2)
        crossover_point2 = random.randint(1, len(parent2.points) - 2)

        child1_points = parent1.points[:crossover_point1] + parent2.points[crossover_point2:]
        child2_points = parent2.points[:crossover_point2] + parent1.points[crossover_point1:]

        child1_points[0] = self.env.start
        child1_points[-1] = self.env.goal
        child2_points[0] = self.env.start
        child2_points[-1] = self.env.goal

        return Chromosome(child1_points), Chromosome(child2_points)

    def intelligent_crossover(self, parent1, parent2):
        child_points = [self.env.start]
        current_point = self.env.start

        max_iterations = 20
        iteration = 0

        while current_point != self.env.goal and iteration < max_iterations:
            iteration += 1

            idx1 = self.find_point_index(parent1.points, current_point)
            idx2 = self.find_point_index(parent2.points, current_point)

            if idx1 == -1 and idx2 == -1:
                break

            next_points = []
            if idx1 != -1 and idx1 + 1 < len(parent1.points):
                next_points.append(parent1.points[idx1 + 1])
            if idx2 != -1 and idx2 + 1 < len(parent2.points):
                next_points.append(parent2.points[idx2 + 1])

            if not next_points:
                break

            best_point = None
            best_score = float("inf")

            for point in next_points:
                is_feasible = self.env.is_line_feasible(current_point, point)
                distance_to_goal = self.calculate_distance(point, self.env.goal)

                score = distance_to_goal
                if not is_feasible:
                    score += 1000

                if score < best_score:
                    best_score = score
                    best_point = point

            if best_point is None and next_points:
                best_point = next_points[0]

            child_points.append(best_point)
            current_point = best_point

        if child_points[-1] != self.env.goal:
            child_points.append(self.env.goal)

        return Chromosome(child_points)

    def find_point_index(self, points, target_point):
        for i, point in enumerate(points):
            if point == target_point:
                return i
        return -1

    def calculate_distance(self, point1, point2):
        return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

    def mutate(self, chromosome):
        mutated = copy.deepcopy(chromosome)

        if random.random() < self.mutation_prob:
            mutation_type = random.choice(["add", "delete", "change", "shorten", "correct"])

            if mutation_type == "add" and len(mutated.points) < 15:
                self.add_node_mutation(mutated)
            elif mutation_type == "delete" and len(mutated.points) > 3:
                self.delete_node_mutation(mutated)
            elif mutation_type == "change":
                self.change_node_mutation(mutated)
            elif mutation_type == "shorten" and len(mutated.points) > 3:
                self.shorten_path_mutation(mutated)
            elif mutation_type == "correct":
                self.correct_path_mutation(mutated)

        mutated.calculate_fitness(self.env)
        return mutated

    def add_node_mutation(self, chromosome):
        if len(chromosome.points) >= 2:
            idx = random.randint(1, len(chromosome.points) - 1)
            new_point = self.generate_random_point()
            chromosome.points.insert(idx, new_point)

    def delete_node_mutation(self, chromosome):
        if len(chromosome.points) > 3:
            idx = random.randint(1, len(chromosome.points) - 2)
            chromosome.points.pop(idx)

    def change_node_mutation(self, chromosome):
        if len(chromosome.points) > 2:
            idx = random.randint(1, len(chromosome.points) - 2)
            new_point = self.generate_random_point()
            chromosome.points[idx] = new_point

    def shorten_path_mutation(self, chromosome):
        if len(chromosome.points) <= 3:
            return

        points_to_remove = []
        for i in range(1, len(chromosome.points) - 2):
            point_before = chromosome.points[i - 1]
            point_after = chromosome.points[i + 1]

            if self.env.is_line_feasible(point_before, point_after):
                points_to_remove.append(i)

        for idx in sorted(points_to_remove, reverse=True):
            if len(chromosome.points) > 3:
                chromosome.points.pop(idx)

    def correct_path_mutation(self, chromosome):
        if chromosome.is_feasible:
            return

        new_points = [self.env.start]
        for i in range(len(chromosome.points) - 1):
            current_point = chromosome.points[i]
            next_point = chromosome.points[i + 1]
            if not self.env.is_line_feasible(current_point, next_point):
                mid_point = self.find_feasible_midpoint(current_point, next_point)
                if mid_point:
                    new_points.append(mid_point)
            new_points.append(next_point)

        unique_points = []
        for point in new_points:
            if point not in unique_points:
                unique_points.append(point)

        chromosome.points = unique_points

    def find_feasible_midpoint(self, point1, point2):
        mid_x = (point1[0] + point2[0]) // 2
        mid_y = (point1[1] + point2[1]) // 2

        if self.env.is_point_feasible(mid_x, mid_y):
            return (mid_x, mid_y)

        for _ in range(10):
            offset_x = random.randint(-10, 10)
            offset_y = random.randint(-10, 10)
            new_x = mid_x + offset_x
            new_y = mid_y + offset_y
            if self.env.is_point_feasible(new_x, new_y):
                return (new_x, new_y)

        return None

    def run_generation(self):
        if self.detect_environment_change():
            self.apply_memory_with_random_immigrants()

        new_population = []

        elites = self.elitist_selection()
        new_population.extend(elites)

        while len(new_population) < self.population_size:
            parent1 = self.tournament_selection()
            parent2 = self.tournament_selection()

            if random.random() < self.crossover_prob:
                child = self.intelligent_crossover(parent1, parent2)
                new_population.append(child)
            else:
                if len(new_population) < self.population_size:
                    new_population.append(copy.deepcopy(parent1))

        for i in range(len(new_population)):
            if i >= self.elitism_count:
                new_population[i] = self.mutate(new_population[i])

        self.population = new_population
        self.evaluate_population()
        self.update_memory()
        self.generation += 1
        self.record_statistics()

    def record_statistics(self):
        fitnesses = [chrom.fitness for chrom in self.population]
        self.best_fitness_history.append(max(fitnesses) if fitnesses else 0)
        self.average_fitness_history.append(sum(fitnesses) / len(fitnesses) if fitnesses else 0)

    def evolve(self, generations=100, dynamic_events=None):
        print(f"Starting dynamic evolution for {generations} generations...")

        if dynamic_events is None:
            dynamic_events = []

        event_index = 0
        for gen in range(generations):
            if event_index < len(dynamic_events) and gen >= dynamic_events[event_index]["generation"]:
                event = dynamic_events[event_index]
                self.trigger_dynamic_event(event)
                event_index += 1

            self.env.update_dynamic_obstacles()
            self.run_generation()

            if gen % 10 == 0:
                stats = self.get_statistics()
                print(
                    f"Generation {gen}: Best fitness = {stats['best_fitness']:.6f}, "
                    f"Best distance = {stats['best_distance']:.2f}"
                )

        print("Dynamic evolution completed!")

    def trigger_dynamic_event(self, event):
        event_type = event["type"]

        if event_type == "add_obstacle":
            self.env.add_random_obstacle(size=event.get("size", 5), is_dynamic=event.get("dynamic", False))
            print(f"Dynamic event: Added new obstacle at generation {self.generation}")
        elif event_type == "change_goal":
            if event.get("new_goal"):
                self.env.goal = event["new_goal"]
                print(f"Dynamic event: Goal changed to {self.env.goal} at generation {self.generation}")

    def get_best_chromosome(self):
        if not self.population:
            return None
        return max(self.population, key=lambda x: x.fitness)

    def get_statistics(self):
        if not self.population:
            return {}

        fitnesses = [chrom.fitness for chrom in self.population]
        distances = [chrom.total_distance for chrom in self.population]
        feasible_count = sum(1 for chrom in self.population if chrom.is_feasible)

        return {
            "best_fitness": max(fitnesses),
            "worst_fitness": min(fitnesses),
            "average_fitness": sum(fitnesses) / len(fitnesses),
            "best_distance": min(distances),
            "worst_distance": max(distances),
            "average_distance": sum(distances) / len(distances),
            "feasible_ratio": feasible_count / len(self.population),
            "generation": self.generation,
            "environment_changes": self.environment_changes,
            "memory_size": len(self.memory),
        }

