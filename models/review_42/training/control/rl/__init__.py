import gymnasium as gym

if "MicroDuckResidualWalk-v0" not in gym.registry:
    gym.register(id="MicroDuckResidualWalk-v0",entry_point=__name__+".env:MicroDuckWalkEnv")
