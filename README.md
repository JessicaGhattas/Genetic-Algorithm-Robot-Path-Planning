# Genetic Algorithm Robot Path Planning

Python project that uses a **Genetic Algorithm** to plan a robot path from a **start** to a **goal** while avoiding **static and dynamic obstacles**, with visualization/animation via Matplotlib.

## Project structure

- `main.py`: main simulation + genetic algorithm + visualization/animation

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

If you don’t see plots/animation, ensure you’re using a Python environment with a GUI-capable Matplotlib backend (or run from a local desktop session, not headless).

