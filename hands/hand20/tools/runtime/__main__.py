"""CLI entry point for ``python -m tools.runtime``."""

from .doctor import run_doctor

if __name__ == "__main__":
    raise SystemExit(run_doctor())
