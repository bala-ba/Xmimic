"""Packaged TienKung3 PartyMimic deployment policies."""
from pathlib import Path

MODELS = ("S1", "S1_mass", "S7", "S7_mass", "S1_mass_240k")
DEFAULT_MODEL = "S1_mass_240k"
MODEL_DIR = Path(__file__).resolve().parent / "models"
