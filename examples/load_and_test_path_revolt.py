import matplotlib
matplotlib.use('Qt5Agg')
import matplotlib.pyplot as plt
# Force matplotlib to initialize before any other GUI libraries
plt.figure()
plt.close()

from stable_baselines3 import PPO
import gymnasium as gym
from python_vehicle_simulator.gym.path_tracking_revolt_env import GymPathTrackingReVoltEnv
from python_vehicle_simulator.vehicles.revolt3 import Revolt3DOF, RevoltParameters3DOF, RevoltBowThrusterParams, RevoltSternThrusterParams
from python_vehicle_simulator.lib.actuator import AzimuthThruster
from python_vehicle_simulator.lib.weather import Wind, Current
from python_vehicle_simulator.utils.unit_conversion import DEG2RAD
from python_vehicle_simulator.lib.navigation import NavigationTOF
import numpy as np, os

# --- Create your environment (must match training setup) ---
dt = 0.2
revolt = Revolt3DOF(
    params=RevoltParameters3DOF(),
    dt=dt,
    actuators=[
        AzimuthThruster(xy=(-1.65, -0.15), **vars(RevoltSternThrusterParams())),
        AzimuthThruster(xy=(-1.65, 0.15), **vars(RevoltSternThrusterParams())), # , faults=[{'type': 'loss-of-efficiency', 't0': 20, 'efficiency': 0.5}]),
        AzimuthThruster(xy=(1.15, 0.0), **vars(RevoltBowThrusterParams()))
    ],
)
env = GymPathTrackingReVoltEnv(
    own_vessel=revolt,
    target_vessels=[],
    obstacles=[],
    wind=Wind(0, 0),
    current=Current(beta=-30.0*DEG2RAD, v=0.0), # 0.3,
    path_params={
        'd_tot':200,
        'max_turn_deg':30,
        'seg_len_range': (3, 5), #(3, 10),
        'start': (0, 0),
        'initial_angle': 0,
    },
    desired_speed_range=(0.5, 1),
    horizon=10,
    render_mode="human",
    dp=1,
    max_steps=500
)

env = gym.wrappers.FlattenObservation(env)


# --- Load the trained PPO model ---
model = PPO.load(os.path.join("ppo_checkpoints", "ppo_path_large_dp_and_max_steps_revolt_600000_steps"), env=env, device='cpu')

# MAYBE CONSIDER RANDOMIZE INITIAL SPEED FOR BETTER EXPLORATION

# --- Test and visualize the agent ---
obs, info = env.reset()
for _ in range(1000):
    action, _states = model.predict(obs, deterministic=True)
    obs, reward, terminated, truncated, info = env.step(action)
    # print("obs: ", obs)
    env.render() 
    if terminated or truncated:
        obs, info = env.reset()