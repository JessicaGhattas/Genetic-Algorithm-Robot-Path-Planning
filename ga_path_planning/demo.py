import numpy as np
import random

from .animation import MatplotlibAnimation
from .environment import Environment, Obstacle
from .ga import DynamicGeneticAlgorithm
from .robot import Robot


def test_enhanced_ga(environment_type=None, seed=None, prompt_for_animation=True):
    """Run the enhanced GA demo.

    environment_type: "static" | "dynamic" | None (interactive)
    seed: int | None (sets random + numpy seed for reproducible runs)
    prompt_for_animation: if False, skip the "Press Enter" pause.
    """
    if seed is not None:
        random.seed(seed)
        np.random.seed(seed)

    print("=" * 70)
    print("Enhanced Genetic Algorithm for Mobile Robot Path Planning")
    print("As described in: 'Enhanced GA for Mobile Robot Path Planning in Static and Dynamic Environment'")
    print("=" * 70)

    if environment_type is None:
        print("\nSelect Environment Type:")
        print("1. Static Environment ")
        print("2. Dynamic Environment ")
        choice = input("Enter your choice (1 or 2): ").strip()
        environment_type = "static" if choice == "1" else "dynamic"

    if environment_type == "static":
        print("\n" + "=" * 50)
        print("STATIC ENVIRONMENT TEST")
        print("=" * 50)

        env = Environment(100, 100)

        env.add_obstacle(Obstacle([(30, 20), (50, 20), (50, 40), (30, 40)]))
        env.add_obstacle(Obstacle([(60, 10), (80, 10), (80, 30), (60, 30)]))
        env.add_obstacle(Obstacle([(0, 80), (20, 80), (20, 100), (0, 100)]))
        env.add_obstacle(Obstacle([(60, 60), (80, 60), (80, 80), (60, 80)]))

        env.set_start_goal(5, 5, 95, 95)

        dga = DynamicGeneticAlgorithm(
            env=env,
            population_size=40,
            crossover_prob=0.75,
            mutation_prob=0.3,
            elitism_count=2,
            tournament_size=3,
            memory_size=10,
            random_immigrants_ratio=0.2,
        )

        print("Initial static environment:")
        env.visualize(title="Static Environment - Initial State")

        print("\n Running GA optimization for static environment...")
        dga.initialize_population()
        dga.evolve(generations=100)

        best_chrom = dga.get_best_chromosome()
        print("\n✅ Static Environment Results:")
        print(f"   • Best distance: {best_chrom.total_distance:.2f}")
        print(f"   • Path feasible: {best_chrom.is_feasible}")
        print(f"   • Generations: {dga.generation}")

        robot = Robot(env.start, env)
        animation = MatplotlibAnimation(env, robot, best_chrom)

        env.visualize([best_chrom], title="Static Environment - GA Optimized Path")

        if prompt_for_animation:
            input("\nPress Enter to start LIVE robot animation...")
        animation.simulate_movement()

    else:
        print("\n" + "=" * 50)
        print("DYNAMIC ENVIRONMENT TEST")
        print("=" * 50)

        env = Environment(100, 100)

        env.add_obstacle(Obstacle([(20, 20), (40, 20), (40, 40), (20, 40)]))
        env.add_obstacle(Obstacle([(60, 10), (80, 10), (80, 30), (60, 30)]))

        env.add_obstacle(Obstacle([(30, 60), (50, 60), (50, 80), (30, 80)], is_dynamic=True, velocity=(0.3, 0.2)))
        env.add_obstacle(Obstacle([(70, 70), (85, 70), (85, 85), (70, 85)], is_dynamic=True, velocity=(0.2, -0.3)))

        env.set_start_goal(5, 5, 95, 95)

        dga = DynamicGeneticAlgorithm(
            env=env,
            population_size=40,
            crossover_prob=0.75,
            mutation_prob=0.3,
            elitism_count=2,
            tournament_size=3,
            memory_size=10,
            random_immigrants_ratio=0.2,
        )

        dynamic_events = [
            {"generation": 25, "type": "add_obstacle", "size": 6, "dynamic": False},
            {"generation": 50, "type": "add_obstacle", "size": 8, "dynamic": True},
            {"generation": 75, "type": "change_goal", "new_goal": (90, 60)},
        ]

        print("Initial dynamic environment:")
        env.visualize(title="Dynamic Environment - Initial State")

        print("\n Running GA optimization for dynamic environment...")
        dga.initialize_population()
        dga.evolve(generations=100, dynamic_events=dynamic_events)

        best_chrom = dga.get_best_chromosome()
        print("\n✅ Dynamic Environment Results:")
        print(f"   • Best distance: {best_chrom.total_distance:.2f}")
        print(f"   • Path feasible: {best_chrom.is_feasible}")
        print(f"   • Environment changes handled: {dga.environment_changes}")
        print(f"   • Generations: {dga.generation}")

        robot = Robot(env.start, env)
        animation = MatplotlibAnimation(env, robot, best_chrom)

        env.visualize([best_chrom], title="Dynamic Environment - GA Optimized Path")

        if prompt_for_animation:
            input("\nPress Enter to start LIVE robot animation...")
        animation.simulate_movement()

    print("\n" + "=" * 70)
    print("Simulation completed! Thank you for using Enhanced GA Path Planner!")
    print("=" * 70)

