"""Run with python -m src.main."""

from common.cli import run_cli

from .agent import NavigationAgent

if __name__ == "__main__":
    raise SystemExit(run_cli("g1d-r1d-navigation", NavigationAgent()))
