
import os

from drone_control import simulation_config
from drone_control import hardware_config

ENVIRONMENT = os.getenv("DRONE_ENV", "simulation").lower()

if ENVIRONMENT == "simulation":
    CONFIG = simulation_config

elif ENVIRONMENT == "hardware":
    CONFIG = hardware_config

else:
    raise ValueError(
        f"Unknown DRONE_ENV: {ENVIRONMENT}. "
        "Choose 'simulation' or 'hardware'."
    )
