"""Train or evaluate the point-reaching DQN policy."""

import sys
from datetime import datetime
from pathlib import Path
from time import perf_counter

from robo_lander.solutions.dqn import main


# Edit these arguments and debug this file with no script parameters.
COMMAND = "train"  # "train" or "play"
PROJECT = Path(__file__).resolve().parents[2]
RUN_NAME = datetime.now().strftime("dqn-point-%Y%m%d-%H%M%S-%f")

TRAIN_ARGS = [
    "train",
    str(PROJECT / "tmp/RL/train" / RUN_NAME),
    "--episodes", "1000",
    "--max-steps", "200",
    "--seed", "42",
]

PLAY_ARGS = [
    "play",
    str(PROJECT / "tmp/RL/play" / "dqn-point-random-42" / "policy"),
    "--episodes", "10",
    "--max-steps", "200",
    "--seed", "43",
]


if __name__ == "__main__":
    started = perf_counter()
    main(sys.argv[1:] or {"train": TRAIN_ARGS, "play": PLAY_ARGS}[COMMAND])
    print(f"Elapsed time: {perf_counter() - started:.2f} seconds")
