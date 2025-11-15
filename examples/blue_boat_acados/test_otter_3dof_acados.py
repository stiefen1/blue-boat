from python_vehicle_simulator.lib.simulator import Simulator
from python_vehicle_simulator.lib.env import NavEnv
from python_vehicle_simulator.vehicles.otter import Otter3DOF, OtterParameters3DOF, OtterThrusterParameters
from python_vehicle_simulator.states.states import Eta
from python_vehicle_simulator.lib.control import HeadingAutopilotTwoThrusters
from python_vehicle_simulator.lib.guidance import Guidance
from python_vehicle_simulator.lib.navigation import NavigationTOF
from python_vehicle_simulator.lib.actuator import Thruster
from python_vehicle_simulator.lib.weather import Wind, Current
from python_vehicle_simulator.utils.unit_conversion import DEG2RAD
from python_vehicle_simulator.lib.map import RandomMapGenerator
from setup_ocp import setup_ocp_3dof
from acados_template import AcadosOcpSolver
import numpy as np, matplotlib.pyplot as plt

dt = 0.1
N_horizon = 20
Tf = dt*N_horizon
Tsim = 20 # sec

# Create 3DOF Otter with thrusters
thruster_params = OtterThrusterParameters(T_n=dt)
otter_3dof = Otter3DOF(
    OtterParameters3DOF(),
    dt,
    actuators=[Thruster(xy=(0, 0.395), **vars(thruster_params)), Thruster(xy=(0, -0.395), **vars(thruster_params))],
    nu=(0, 0, 0),  # 3DOF initial velocity [u, v, r]
    eta=(0, 0, 0)  # 3DOF initial position [n, e, psi]
)

# Create environment with 3DOF vessel
env = NavEnv(
    own_vessel=otter_3dof,
    target_vessels=[],
    obstacles=[],
    dt=dt,
    current=Current(beta=-30.0*DEG2RAD, v=0.0),
)

print("dt: ", dt)
print("Using 3DOF Otter model")

# Setup 3DOF OCP
ocp = setup_ocp_3dof(N_horizon, Tf)
ocp_solver = AcadosOcpSolver(ocp)

nx = ocp_solver.acados_ocp.dims.nx  # Should be 6 for 3DOF
nu = ocp_solver.acados_ocp.dims.nu  # Should be 2 for thrusters

print("nx (states): ", nx)
print("nu (controls): ", nu)

# Simulation arrays
Nsim = int(Tsim // dt) 
simX = np.zeros((Nsim+1, nx))
simX_solver = np.zeros((Nsim+1, nx))
simU = np.zeros((Nsim, nu))

# Initial conditions - 3DOF state: [n, e, psi, u, v, r]
initial_eta_3dof = otter_3dof.get_eta_3dof()  # [n, e, psi]
initial_nu_3dof = otter_3dof.get_nu_3dof()    # [u, v, r]
simX[0, :] = np.concatenate([initial_eta_3dof, initial_nu_3dof])
simX_solver[0, :] = simX[0, :]

print(f"Initial state: {simX[0, :]}")

# Initialize solver with a reasonable trajectory guess
print("Initializing solver with non-zero trajectory...")
target_pos = np.array([5, 0, 0])  # target position
target_vel = np.array([0.5, 0, 0])  # target velocity

for k in range(N_horizon):
    # Linear trajectory from current to target position
    alpha = k / max(1, N_horizon - 1)
    
    # Interpolated state
    x_init = np.zeros(6)
    x_init[0:3] = alpha * target_pos  # position
    x_init[3:6] = alpha * target_vel  # velocity
    
    # Small positive control to encourage movement
    u_init = np.array([20.0, 20.0])  # modest thruster commands
    
    ocp_solver.set(k, "x", x_init)
    ocp_solver.set(k, "u", u_init)

# Set terminal state
ocp_solver.set(N_horizon, "x", np.concatenate([target_pos, target_vel]))

t = np.zeros((Nsim))

# closed loop simulation
i = 0
trunc = False
term = False
cum_reward = 0.0
while i < Nsim:

    # Check for numerical stability before solving
    current_state = simX[i, :]
    if np.any(np.isnan(current_state)) or np.any(np.isinf(current_state)) or np.any(np.abs(current_state) > 1e6):
        print(f"Step {i}: Numerical instability detected, stopping simulation")
        print(f"Current state: {current_state}")
        break
    
    # solve ocp and get next control input
    control_output = ocp_solver.solve_for_x0(x0_bar = current_state, fail_on_nonzero_status=False, print_stats_on_failure=False)
    
    # Clamp control outputs to safe bounds
    simU[i,:] = control_output

    if i < 5 or i % 10 == 0:  # Debug first few steps and every 10th step
        print(f"Step {i}:")
        print(f"  Current state: {current_state}")
        print(f"  Control output: {control_output}")
        for j in range(min(3, N_horizon)):
            try:
                u_j = ocp_solver.get(j, "u")
                x_j = ocp_solver.get(j, "x")
                print(f"    Horizon {j}: u={u_j}, x_pos={x_j[0:3]}, x_vel={x_j[3:6]}")
            except:
                print(f"    Horizon {j}: Failed to get solution")
        print(f"  Target: pos=[5,0,0], vel=[0.5,0,0]")
    
    # Diagnostic output
    north, east, yaw = simX[i, 0], simX[i, 1], simX[i, 2]
    u_vel, v_vel, r_vel = simX[i, 3], simX[i, 4], simX[i, 5]
    n1, n2 = simU[i, 0], simU[i, 1]
    
    if i % 5 == 0:  # Print every 5 steps
        print(f"Step {i:3d}: pos=({north:5.2f},{east:5.2f}) yaw={yaw:5.2f} vel=({u_vel:4.2f},{v_vel:4.2f},{r_vel:4.2f}) thrusters=({n1:6.1f},{n2:6.1f})")
    
    # Apply control to 3DOF vessel
    # The control commands will be applied through the environment step function
    # No need to manually convert thruster commands here
    
    # Simulate system dynamics
    observation, reward, term, trunc, info, done = env.step(control_commands=simU[i, :])

    
    # Render visualization (skip if unstable)
    try:
        env.render(mode="human")
    except (ValueError, RuntimeWarning) as e:
        print(f"Step {i}: Rendering failed due to numerical issues: {e}")
        break
    
    # Update state for next iteration
    current_eta_3dof = otter_3dof.get_eta_3dof()
    current_nu_3dof = otter_3dof.get_nu_3dof()
    simX[i+1, :] = np.concatenate([current_eta_3dof, current_nu_3dof])
    
    # Get solver prediction for comparison
    simX_solver[i+1, :] = ocp_solver.get(1, "x")
    
    cum_reward += reward
    
    i += 1

    if term:
        print(f"Terminated at step {i}")
        break
    if trunc:
        print(f"Truncated at step {i}")
        break

env = None

print(f"Simulation completed. Total reward: {cum_reward:.2f}")

# Plot results
_, ax = plt.subplots()
ax.plot(simU[:i, 0], label='Thruster 1 (Left)')
ax.plot(simU[:i, 1], label='Thruster 2 (Right)')
ax.set_title('3DOF Control Inputs')
ax.set_xlabel('Time Steps')
ax.set_ylabel('Propeller Speed (RPM)')
ax.legend()
ax.grid(True)
plt.show(block=False)

_, ax = plt.subplots()
ax.plot(simX[:i+1, 1], simX[:i+1, 0], 'b-', label='Actual trajectory', linewidth=2)
ax.plot(simX_solver[:i+1, 1], simX_solver[:i+1, 0], 'r--', label='Solver trajectory', linewidth=2)
ax.plot([0], [0], 'go', markersize=8, label='Start')
ax.plot([5], [5], 'ro', markersize=8, label='Target')
ax.set_title('3DOF Vehicle Trajectory')
ax.set_xlabel('East Position (m)')
ax.set_ylabel('North Position (m)')
ax.legend()
ax.grid(True)
ax.axis('equal')
plt.show(block=True)  # This will block until you close the window