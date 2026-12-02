"""
The configs of the method comparison, read once.

SIMULATION_FILE picks the simulation config for every run: "simulation_simple.yaml"
for the own ship with the simple collision avoidance, "simulation_advanced.yaml"
for the COLREGs collision avoidance.
"""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = ROOT / "method_comparison" / "config"

SIMULATION_FILE = "simulation_advanced.yaml"

with open(CONFIG_DIR / SIMULATION_FILE) as f:
    SIMULATION_CONFIG = yaml.safe_load(f)

with open(CONFIG_DIR / "hardcoded_parameters.yaml") as f:
    HARDCODED_PARAMETERS = yaml.safe_load(f)

# The own ship is the first ship in the simulation config
OWN_SHIP_ID = SIMULATION_CONFIG["ships"][0]["id"]
TARGET_SHIP_IDS = [ship["id"] for ship in SIMULATION_CONFIG["ships"][1:]]
