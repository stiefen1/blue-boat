import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from python_vehicle_simulator.gym.path_tracking_revolt_env import GymPathTrackingReVoltEnv
from python_vehicle_simulator.vehicles.revolt3 import Revolt3DOF, RevoltParameters3DOF, RevoltBowThrusterParams, RevoltSternThrusterParams
from python_vehicle_simulator.lib.actuator import AzimuthThruster
from python_vehicle_simulator.lib.weather import Wind, Current
from python_vehicle_simulator.utils.unit_conversion import DEG2RAD


# Potential Improvements:
### Increase max step number
### Increase step size between target waypoints to have a better view of future desired states.


# --- Create your environment ---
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
    render_mode=None,
    max_steps=500,
    dp=1
)

# --- Wrap with Gymnasium compatibility if needed ---
env = gym.wrappers.FlattenObservation(env)  # Optional, if using Dict obs

# --- Create the checkpoint callback ---
checkpoint_callback = CheckpointCallback(
    save_freq=100_000,
    save_path="./ppo_checkpoints/",
    name_prefix="ppo_path_large_dp_and_max_steps_revolt"
)

# --- Train with Stable Baselines3 and checkpointing ---
model = PPO(
    "MlpPolicy",
    env,
    verbose=1,
    tensorboard_log="./ppo_tensorboard/"
)
model.learn(
    total_timesteps=2_000_000,
    tb_log_name="quadratic-cost",
    callback=checkpoint_callback
)

# --- Save the model ---
model.save("ppo_gymnavenv")

# --- Test the trained agent ---
obs, info = env.reset()
for _ in range(1000):
    action, _states = model.predict(obs, deterministic=True)
    obs, reward, terminated, truncated, info = env.step(action)
    env.render()  # Visualize in 3D
    if terminated or truncated:
        obs, info = env.reset()