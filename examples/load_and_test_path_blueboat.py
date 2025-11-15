import matplotlib
matplotlib.use('Qt5Agg')
import matplotlib.pyplot as plt
# Force matplotlib to initialize before any other GUI libraries
plt.figure()
plt.close()

from stable_baselines3 import PPO
import gymnasium as gym
from python_vehicle_simulator.gym.path_tracking_blueboat_env import GymPathTrackingBlueBoatEnv
from python_vehicle_simulator.vehicles.otter import Otter, OtterParameters, OtterThrusterParameters
from python_vehicle_simulator.lib.actuator import Thruster
from python_vehicle_simulator.lib.weather import Wind, Current
from python_vehicle_simulator.utils.unit_conversion import DEG2RAD
from python_vehicle_simulator.lib.navigation import NavigationTOF
import numpy as np, os

# --- Create your environment (must match training setup) ---
dt = 0.02
thruster_params = OtterThrusterParameters()
otter = Otter(
    OtterParameters(),
    dt,
    actuators=[
        Thruster(xy=(0, 0.395), **vars(thruster_params)),
        Thruster(xy=(0, -0.395), **vars(thruster_params))
    ]
)

env = GymPathTrackingBlueBoatEnv(
    own_vessel=otter,
    target_vessels=[],
    obstacles=[],
    wind=Wind(0, 0),
    current=Current(beta=-30.0*DEG2RAD, v=0.0), # 0.3,
    path_params={
        'd_tot':200,
        'max_turn_deg':45,
        'seg_len_range': (1, 3), # (3, 10),
        'start': (0, 0),
        'initial_angle': 0,
    },
    desired_speed_range=(0.5, 2),
    horizon=10,
    render_mode="human"
)

env = gym.wrappers.FlattenObservation(env)


# --- Load the trained PPO model ---
model = PPO.load(os.path.join('ppo_checkpoints', 'ppo_shaky_speed_error_path_blueboat_500000_steps'), env=env)

# --- Test and visualize the agent ---
obs, info = env.reset()
for _ in range(1000):
    action, _states = model.predict(obs, deterministic=True)
    obs, reward, terminated, truncated, info = env.step(action)
    # print("obs: ", obs)
    env.render() 
    if terminated or truncated:
        obs, info = env.reset()