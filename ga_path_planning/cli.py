import argparse

def _parse_args():
    parser = argparse.ArgumentParser(description="Enhanced GA Robot Path Planning demo")
    parser.add_argument("--env", choices=["static", "dynamic"], help="Run without interactive prompt")
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducible runs")
    parser.add_argument("--no-prompt", action="store_true", help="Skip 'Press Enter' before animation")
    return parser.parse_args()


def main():
    args = _parse_args()
    # Import here so `--help` works even if optional deps aren't installed yet.
    from .demo import test_enhanced_ga

    test_enhanced_ga(
        environment_type=args.env,
        seed=args.seed,
        prompt_for_animation=not args.no_prompt,
    )

