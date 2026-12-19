"""Gymnasium tasks for the 42.3 cm, 15-actuator MicroDuck."""
from gymnasium.envs.registration import register, registry

ENV_ID = "MicroDuckSM30BL-v0"
if ENV_ID not in registry:
    register(id=ENV_ID, entry_point="training.env:MicroDuckEnv")
