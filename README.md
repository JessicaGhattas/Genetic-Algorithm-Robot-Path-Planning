# Genetic Algorithm Robot Path Planning

Python project that uses a **Genetic Algorithm** to plan a robot path from a **start** to a **goal** while avoiding **static and dynamic obstacles**, with visualization/animation via Matplotlib.

## Project structure

- `main.py`: entry point (CLI) that runs the demo
- `ga_path_planning/`: implementation package
  - `ga_path_planning/environment.py`: environment + obstacles (collision checks, visualization, dynamic obstacle updates)
  - `ga_path_planning/ga.py`: genetic algorithm implementation (`Chromosome`, `DynamicGeneticAlgorithm`)
  - `ga_path_planning/robot.py`: robot movement / obstacle avoidance / recovery logic
  - `ga_path_planning/animation.py`: Matplotlib live animation (`MatplotlibAnimation`)
  - `ga_path_planning/demo.py`: demo runner (`test_enhanced_ga`) for static/dynamic environments
  - `ga_path_planning/cli.py`: CLI argument parsing and `main()` used by `main.py`

## Requirements

- Python 3.10+ recommended
- Packages used include:
  - `numpy`
  - `matplotlib`

## Setup (local)

From the project folder:

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate
# macOS/Linux: source .venv/bin/activate

pip install numpy matplotlib
```

## Run

```bash
python main.py
```

Run without interactive prompt:

```bash
python main.py --env static --seed 1
python main.py --env dynamic --seed 1
```

Skip the “Press Enter …” pause before the live animation:

```bash
python main.py --env static --seed 1 --no-prompt
```

If you don’t see plots/animation, ensure you’re using a Python environment with a GUI-capable Matplotlib backend (or run from a local desktop session, not headless).

