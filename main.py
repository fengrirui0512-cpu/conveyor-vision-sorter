"""Run the complete OFFLINE animation. This entrypoint never connects devices."""

from sorting.animation import interactive


if __name__ == "__main__":
    interactive(seed=7, count=12, speed=70)
