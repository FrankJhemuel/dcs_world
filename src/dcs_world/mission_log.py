"""Mission Control's log, kept apart from its menu.

Mission Control writes its messages to logs/mission_control.log, so the menu
has its terminal to itself. `uv run mission_control_logs` shows the log live in
another terminal. It can be started and stopped at any time. With --clear it
empties the log instead, also while Mission Control is running.
"""

import argparse
import logging
import os
import sys
import time
from collections import deque
from logging.handlers import RotatingFileHandler
from pathlib import Path
from typing import Iterator

from dcs_world.config.config_loader import ConfigLoader


LOG_FILE = ConfigLoader.PROJECT_ROOT_DIR / "logs" / "mission_control.log"
LOG_COMMAND = "uv run mission_control_logs"

MAX_BYTES = 5_000_000
OLD_FILES = 3

HISTORY = 50            # lines shown when the viewer starts
POLL_PERIOD = 0.2       # s

CLEAR_SCREEN = "\033[2J\033[3J\033[H"   # with the scrollback
CLEARED = "[Log] Cleared.\n"


def setup_logging(path: Path = LOG_FILE) -> Path:
    """Send everything logged by dcs_world to the file, not the terminal."""

    path.parent.mkdir(parents=True, exist_ok=True)

    handler = RotatingFileHandler(
        path, maxBytes=MAX_BYTES, backupCount=OLD_FILES, encoding="utf-8"
    )
    handler.setFormatter(
        logging.Formatter("%(asctime)s %(levelname)-7s %(message)s", "%H:%M:%S")
    )

    logger = logging.getLogger("dcs_world")
    logger.setLevel(logging.INFO)
    logger.propagate = False
    logger.addHandler(handler)

    logger.info(f"========== Session {time.strftime('%Y-%m-%d %H:%M')} ==========")

    return path


def clear_logs(path: Path = LOG_FILE) -> None:
    """Empty the log and delete the old ones.

    The file itself is kept: Mission Control may have it open, and goes on
    writing at its (new) end.
    """

    if path.exists():
        os.truncate(path, 0)

    for n in range(1, OLD_FILES + 1):
        path.with_name(f"{path.name}.{n}").unlink(missing_ok=True)


def _replaced(file, path: Path) -> bool:
    """Whether the path is a new file by now (rotated)."""

    try:
        return not os.path.samestat(os.fstat(file.fileno()), path.stat())
    except FileNotFoundError:
        return False    # in the middle of a rotation, or deleted


def follow(path: Path, history: int = HISTORY) -> Iterator[str]:
    """Yield the last lines of the file, then new text as it is written.

    Yields "" while there is nothing new, and CLEARED when it was emptied.
    """

    while not path.exists():
        yield ""

    file = open(path, encoding="utf-8", errors="replace")

    try:
        yield from deque(file, maxlen=history)

        while True:
            # Checked before reading, so the old file is read to its end.
            replaced = _replaced(file, path)

            # Emptied by clear_logs: the old position is past the end.
            if os.fstat(file.fileno()).st_size < file.buffer.tell():
                file.seek(0)
                yield CLEARED

            if text := file.read():
                yield text
            elif replaced:
                file.close()
                file = open(path, encoding="utf-8", errors="replace")
            else:
                yield ""

    finally:
        file.close()


def main():
    parser = argparse.ArgumentParser(description="Show Mission Control's log live.")
    parser.add_argument(
        "--clear", action="store_true",
        help="empty the log, delete the old ones and exit",
    )

    if parser.parse_args().clear:
        clear_logs()
        print(f"[Log] Cleared {LOG_FILE}")
        return

    print(f"[Log] {LOG_FILE} (Ctrl+C to stop)", flush=True)

    if not LOG_FILE.exists():
        print("[Log] Waiting for Mission Control...", flush=True)

    try:
        for text in follow(LOG_FILE):
            if text == CLEARED and sys.stdout.isatty():
                print(CLEAR_SCREEN, end="")

            if text:
                print(text, end="", flush=True)
            else:
                time.sleep(POLL_PERIOD)

    except KeyboardInterrupt:
        print("\n[Log] Stopped.")


if __name__ == "__main__":
    main()
