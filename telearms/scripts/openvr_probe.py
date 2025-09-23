from __future__ import annotations

import time

from telearms.quest import QuestTeleoperator


def main() -> None:
    teleop = QuestTeleoperator()
    teleop.connect()
    print("Quest teleoperator connected. Sampling controller poses…")
    try:
        for _ in range(10):
            state = teleop.poll()
            print(
                f"t={state.timestamp:.3f}s | "
                f"left=({state.left.translation}), right=({state.right.translation})"
            )
            time.sleep(0.1)
    finally:
        teleop.disconnect()


if __name__ == "__main__":
    main()
