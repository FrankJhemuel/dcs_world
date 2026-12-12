"""Tiny PASS/FAIL helper for the scenario scripts in this folder."""

import sys

_failures = 0


def check(description: str, condition: bool, detail: object = "") -> None:
    """Print one check result and remember failures."""
    global _failures
    _failures += not condition
    suffix = f"  ({detail})" if detail != "" else ""
    print(f"{'PASS' if condition else 'FAIL'}  {description}{suffix}")


def finish() -> None:
    """Exit with status 1 if any check failed."""
    print(f"\n{'all checks passed' if not _failures else f'{_failures} check(s) failed'}")
    sys.exit(1 if _failures else 0)
