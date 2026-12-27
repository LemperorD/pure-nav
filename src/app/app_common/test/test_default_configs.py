#!/usr/bin/env python3
"""Verify every process entry loads its default YAML without CLI arguments."""
from __future__ import annotations

from pathlib import Path
import re
import subprocess
import sys


EXPECTED_CONFIGS = {
    "pure_nav": "pure_nav.yaml",
    "pure_nav_driver_process": "driver.yaml",
    "pure_nav_navigation_process": "navigation.yaml",
    "pure_nav_auto_aim_process": "autoaim.yaml",
    "pure_nav_ui_process": "ui.yaml",
    "pure_nav_sim_navigation": "simulation.yaml",
}


def run(binary: Path, *arguments: str) -> subprocess.CompletedProcess[str]:
    result = subprocess.run(
        [str(binary), *arguments],
        cwd="/",
        capture_output=True,
        text=True,
        timeout=30,
    )
    if result.returncode != 0:
        raise AssertionError(
            f"{binary.name} {' '.join(arguments)} failed: "
            f"{result.stderr or result.stdout}"
        )
    return result


def main() -> int:
    for raw in sys.argv[1:]:
        binary = Path(raw).resolve()
        expected = EXPECTED_CONFIGS.get(binary.name)
        if expected is None:
            continue

        help_result = run(binary, "--help")
        match = re.search(r"^Default config:\s*(.+)$", help_result.stdout,
                          re.MULTILINE)
        if match is None:
            raise AssertionError(f"{binary.name}: help does not show default YAML")
        config = Path(match.group(1).strip())
        if not config.is_file():
            raise AssertionError(
                f"{binary.name}: default config missing: {config}"
            )
        if config.name != expected:
            raise AssertionError(
                f"{binary.name}: expected default {expected}, got {config}"
            )

        check = run(binary, "--check-config")
        if binary.name == "pure_nav":
            processes = {
                line.split(":", 1)[0]
                for line in check.stdout.splitlines()
                if ":" in line
            }
            if processes != {"driver", "navigation", "auto_aim", "ui"}:
                raise AssertionError(f"unexpected enabled processes: {processes}")
        elif binary.name == "pure_nav_driver_process":
            for module in ("livox", "serial", "hik"):
                if f"{module}=1" not in check.stdout:
                    raise AssertionError(
                        f"default driver config missing {module}: "
                        f"{check.stdout.strip()}"
                    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
