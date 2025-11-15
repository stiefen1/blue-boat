from python_vehicle_simulator.lib.simulator import Simulator
from python_vehicle_simulator.lib.env import NavEnv
from python_vehicle_simulator.vehicles.otter import Otter, OtterParameters, OtterThrusterParameters
from python_vehicle_simulator.states.states import Eta
from python_vehicle_simulator.lib.control import HeadingAutopilotTwoThrusters
from python_vehicle_simulator.lib.guidance import Guidance
from python_vehicle_simulator.lib.navigation import NavigationTOF
from python_vehicle_simulator.lib.actuator import Thruster
from python_vehicle_simulator.lib.weather import Wind, Current
from python_vehicle_simulator.utils.unit_conversion import DEG2RAD
from python_vehicle_simulator.lib.map import RandomMapGenerator
from setup_ocp import setup_ocp
from acados_template import AcadosOcpSolver
import numpy as np, matplotlib.pyplot as plt

dt = 0.02
N_horizon = 50
Tf = dt*N_horizon
Tsim = 10 # sec


thruster_params = OtterThrusterParameters(T_n=dt)
otter = Otter(
    OtterParameters(),
    dt,
    actuators=[Thruster(xy=(0, 0.395), **vars(thruster_params)), Thruster(xy=(0, -0.395), **vars(thruster_params))],
    nu=(0, 0, 0, 0, 0, 0)
)



env = NavEnv(
    own_vessel=otter,
    target_vessels=[],
    obstacles=[],
    dt=dt,
    current=Current(beta=-30.0*DEG2RAD, v=0.0),
)

print("dt: ", dt)

# sim = Simulator(env, dt=dt, render_mode="human", verbose=2, skip_frames=0)
# sim.run(100, render=True)


ocp = setup_ocp(N_horizon, Tf)
ocp_solver = AcadosOcpSolver(ocp)


# # Wrap environment for video recording
# env = RecordVideo(
#     env, os.getcwd(), name_prefix="cartpole_video", episode_trigger=lambda x: True
# )

nx = ocp_solver.acados_ocp.dims.nx
nu = ocp_solver.acados_ocp.dims.nu

print("nu: ", nu)

# The number of steps taken until truncation

Nsim = int(Tsim // dt) 
simX = np.zeros((Nsim+1, nx))
simX_solver = np.zeros((Nsim+1, nx))
simU = np.zeros((Nsim, nu))

# Start the episode by calling env.reset()
# simX[0,:], _ = env.reset(seed=1337)
simX[0, :] = np.concatenate([env.own_vessel.eta.neyaw, env.own_vessel.nu.uvr])
simX_solver[0, :] = np.concatenate([env.own_vessel.eta.neyaw, env.own_vessel.nu.uvr])

t = np.zeros((Nsim))

# closed loop
i = 0
trunc = False
term = False
cum_reward = 0.0
while i < Nsim:

    # solve ocp and get next control input
    simU[i,:] = ocp_solver.solve_for_x0(x0_bar = simX[i, :], fail_on_nonzero_status=False, print_stats_on_failure=False)

    # Diagnostic output
    north, east, yaw = simX[i, 0], simX[i, 1], simX[i, 2]
    u_vel, v_vel, r_vel = simX[i, 3], simX[i, 4], simX[i, 5]
    n1, n2 = simU[i, 0], simU[i, 1]
    
    if i % 5 == 0:  # Print every 25 steps
        print(f"Step {i:3d}: pos=({north:5.2f},{east:5.2f}) yaw={yaw:5.2f} vel=({u_vel:4.2f},{v_vel:4.2f},{r_vel:4.2f}) thrusters=({n1:6.1f},{n2:6.1f})")
    
    # # Only for rendering
    # iterate = ocp_solver.store_iterate_to_obj()
    # state_trajectory = iterate.x_traj
    # # env.unwrapped.include_this_state_trajectory_to_rendering(state_trajectory)

    # t[i] = ocp_solver.get_stats('time_tot')

    # simulate system / Make a step in the environment
    # x_prime, r, term, trunc, info = env.step(action=simU[i,:], rescale=False)
    # simU[i, :] = np.array([0, 0, 0, 100, 100, 100])
    observation, reward, term, trunc, info, done = env.step(control_commands=simU[i, :])
    # print(env.own_vessel.nu.uvr)
    env.render(mode="human")  # Visualize in 3D

    # cost = np.zeros((ocp.dims.nx+ocp.dims.nu,))
    # for i in range(N_horizon+1):
    #     yrefi = ocp_solver.cost_get(i, "yref")
    #     Wi = ocp_solver.cost_get(i, "W")
    #     xi = ocp_solver.get(i, "x")
    #     ui = ocp_solver.get(i, "u")

    #     if i==N_horizon:
    #         yi = xi
    #         cost[0:6] += 0.5 * (yi-yrefi)**2 * np.diag(Wi)
    #     else:
    #         yi = np.concatenate([xi, ui]) 
    #         cost += 0.5 * (yi-yrefi)**2 * np.diag(Wi) * dt

    

    # print(cost, np.sum(cost))
    # print([f"{cost_i:.2f}" for cost_i in cost])

    simX[i+1, :] = np.concatenate([env.own_vessel.eta.neyaw, env.own_vessel.nu.uvr])
    simX_solver[i+1, :] = ocp_solver.get(1, "x")
    # print(f"state at {i}: ", simX[i, :])
    cum_reward += reward
    # print(simX[i+1, :], simU[i, :])

    i += 1

    if term:
        print(f"Terminated")
    if trunc:
        print(f"Truncated")

env = None

_, ax = plt.subplots()
ax.plot(simU[:, 0], label='Thruster 1')
ax.plot(simU[:, 1], label='Thruster 2')
ax.set_title('Control Inputs')
ax.legend()
ax.set_aspect('equal')
plt.show(block=False)

_, ax = plt.subplots()
ax.plot(simX[:, 1], simX[:, 0], label='Actual trajectory')
ax.plot(simX_solver[:, 1], simX_solver[:, 0], 'red', label='Solver trajectory')
ax.set_title('Vehicle Trajectory')
ax.legend()
ax.set_aspect('equal')
plt.show(block=True)  # This will block until you close the window
