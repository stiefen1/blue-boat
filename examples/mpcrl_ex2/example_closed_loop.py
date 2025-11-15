import os

import numpy as np
from acados_template import AcadosOcpSolver
from gymnasium.wrappers import RecordVideo
from setup_ocp import setup_ocp
from utils import plot_pendulum
from python_vehicle_simulator.gym.path_tracking_revolt_env import GymPathTrackingReVoltEnv

from leap_c.examples.cartpole.env import CartPoleEnv, CartPoleEnvConfig

from python_vehicle_simulator.gym.path_tracking_revolt_env import GymPathTrackingReVoltEnv
from python_vehicle_simulator.vehicles.revolt3 import Revolt3DOF, RevoltParameters3DOF, RevoltBowThrusterParams, RevoltSternThrusterParams
from python_vehicle_simulator.lib.actuator import AzimuthThruster
from python_vehicle_simulator.lib.weather import Wind, Current
from python_vehicle_simulator.utils.unit_conversion import DEG2RAD
import matplotlib.pyplot as plt


### RESSOURCES FOR TRAJECTORY TRACKING:
# https://discourse.acados.org/t/assigning-values-to-parameters-in-external-cost-function/2011




def main():
    Tf = 4
    N_horizon = 20
    
    ocp = setup_ocp(N_horizon, Tf)
    ocp_solver = AcadosOcpSolver(ocp)

    # cfg_env = CartPoleEnvConfig(max_time=5.0)
    # TODO Exercise 1.1: Read the docstring of this class to 
    # make yourself familiar with the environment.
    # env = CartPoleEnv(render_mode="rgb_array", cfg=cfg_env)


    # --- Create your environment ---
    dt = Tf/N_horizon
    revolt = Revolt3DOF(
        params=RevoltParameters3DOF(),
        dt=dt,
        actuators=[
            AzimuthThruster(xy=(-1.65, -0.15), alpha_0=0.0, **vars(RevoltSternThrusterParams(T_n=dt, T_a=dt))),
            AzimuthThruster(xy=(-1.65, 0.15), alpha_0=0.0, **vars(RevoltSternThrusterParams(T_n=dt, T_a=dt))), # , faults=[{'type': 'loss-of-efficiency', 't0': 20, 'efficiency': 0.5}]),
            AzimuthThruster(xy=(1.15, 0.0), alpha_0=0.0, **vars(RevoltBowThrusterParams(T_n=dt, T_a=dt)))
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
        desired_speed_range=(-10, 10),
        heading_max_error=float('inf'),
        horizon=10,
        render_mode="human",
        controller_type="acados",
        max_steps=int(20//dt)
    )

    # # Wrap environment for video recording
    # env = RecordVideo(
    #     env, os.getcwd(), name_prefix="cartpole_video", episode_trigger=lambda x: True
    # )

    nx = ocp_solver.acados_ocp.dims.nx
    nu = ocp_solver.acados_ocp.dims.nu
 
    # The number of steps taken until truncation
    Nsim = env.max_steps # int(cfg_env.max_time / cfg_env.dt) + 1
    
    simX = np.zeros((Nsim+1, nx))
    simX_solver = np.zeros((Nsim+1, nx))
    simU = np.zeros((Nsim, nu))

    # Start the episode by calling env.reset()
    # simX[0,:], _ = env.reset(seed=1337)
    env.reset(seed=1337, random=False)
    simX[0, :] = np.concatenate([env.own_vessel.eta.neyaw, env.own_vessel.nu.uvr])
    simX_solver[0, :] = np.concatenate([env.own_vessel.eta.neyaw, env.own_vessel.nu.uvr])

    # print("last x: ", ocp_solver.get(1, 'x'), simX[i+1, :])

    t = np.zeros((Nsim))

    # closed loop
    i = 0
    trunc = False
    term = False
    cum_reward = 0.0
    while not (trunc or term):


        # solve ocp and get next control input
        simU[i,:] = ocp_solver.solve_for_x0(x0_bar = simX[i, :], fail_on_nonzero_status=False, print_stats_on_failure=True)
        print("cost: ", ocp_solver.get_cost(), " | u: ", simU[i, :])
        
        # # Only for rendering
        # iterate = ocp_solver.store_iterate_to_obj()
        # state_trajectory = iterate.x_traj
        # # env.unwrapped.include_this_state_trajectory_to_rendering(state_trajectory)

        # t[i] = ocp_solver.get_stats('time_tot')

        # simulate system / Make a step in the environment
        # x_prime, r, term, trunc, info = env.step(action=simU[i,:], rescale=False)
        # simU[i, :] = np.array([0, 0, 0, 100, 100, 100])
        observation, reward, term, trunc, info = env.step(action=simU[i, :], rescale=False)
        env.render()  # Visualize in 3D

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

    # evaluate timings and print reward
    # scale to milliseconds
    # t *= 1000
    # print(f'Computation time in ms: min {np.min(t):.3f} median ' 
    #       f'{np.median(t):.3f} max {np.max(t):.3f}')
    # print(f'Achieved cumulative reward: {cum_reward:.3f}')
    # if info["task"]["success"]:
    #     print('Successfully balanced the pole!')
    # else:
    #     print('Failed to balance the pole.')

    # plot results
    # model = ocp_solver.acados_ocp.model
    # plot_pendulum(np.linspace(0, (Tf/N_horizon)*Nsim, Nsim+1), Fmax, simU, simX, latexify=False, 
    #               time_label=model.t_label, x_labels=model.x_labels, u_labels=model.u_labels)
    
    env.close()
    # plt.figure()
    plt.plot(simU[:, 0])
    plt.plot(simU[:, 1])
    plt.plot(simU[:, 2])
    plt.show()
    plt.close()

    plt.plot(simU[:, 3])
    plt.plot(simU[:, 4])
    plt.plot(simU[:, 5])
    plt.show()
    plt.close()

    plt.plot(simX[:, 1], simX[:, 0])
    plt.plot(simX_solver[:, 1], simX[:, 0], 'red')
    plt.show()
    plt.close()

    # plt.plot(simX[:, 1])
    # plt.show()
    # plt.close()

    # plt.plot(simX[:, 0])
    # plt.show()
    # plt.close()

    # plt.plot(simX[:, 3])
    # plt.show()
    # plt.close()


if __name__ == '__main__':
    main()
