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
from navigation_otter import NavigationOtter3WithEKF
from fault_diagnosis_blueboat import DiagnosisOfBlueBoat3Dofs, ParticleFilterDiagnosisBlueBoatActuators
from python_vehicle_simulator.lib.path import PWLPath
from setup_path_tracking_ocp import setup_ocp_3dof
from acados_template import AcadosOcpSolver
import numpy as np, matplotlib.pyplot as plt

Q_OTTER = np.diag([0.2**2, 0.2**2, (0.2*np.pi/180)**2, 0.02**2, 0.02**2, 15*np.pi/180/3600, 1, 1])
R_OTTER = np.diag([5e-3, 5e-3, 0.1*np.pi/180, 5e-2, 5e-2, 5e-2, 1, 1])

dt = 0.1
N_horizon = 30
Tf = dt*N_horizon
Tsim = 400 # sec


path = PWLPath([ # North-East
    (0, 0),
    (20, 20),
    (40, 20),
    (60, 0),
    (40, -20),
    (20, -20)
])

# Sinusoïd
north_max = 50
n_pts = 100
amp = 20
n_sinus = 1
north = np.linspace(0, north_max, n_pts)
east = amp * np.sin(n_sinus * 2 * np.pi * north / north_max)
path_sinusoid = PWLPath(
    np.concatenate([north[:, None], east[:, None]], axis=1).tolist()
) # FAULT AT t=100s

# Line
path_line = PWLPath([
    (0, 0),
    (100, 0)
]) # FAULT AT T=50

path_zigzag = PWLPath([
    (0, 0),
    (10, 10),
    (30, -10),
    (50, 10),
    (70, -10),
    (90, 10),
    (100, 0)
]) # FAULT AT T=50


FAULT_DIAGNOSIS = True
EKF = False
FAULT = True
filename = 'small_sinus_2_m_per_s.npz'
path = path_sinusoid 

desired_speed = 2.0  # m/s (reduced for stability during tuning)



# Create 3DOF Otter with thrusters
thruster_params = OtterThrusterParameters(T_n=dt*10) # YOU ALSO HAVE TO CHANGE IT IN KALMAN FILTER IF YOU MODIFY IT HERE
otter_3dof = Otter3DOF(
    OtterParameters3DOF(),
    dt,
    actuators=[
        Thruster(xy=(0, 0.395), **vars(thruster_params), faults=[{'type': 'loss-of-efficiency', 't0': 30, 'efficiency': 0.5}]),
        Thruster(xy=(0, -0.395), **vars(thruster_params), faults=[{'type': 'loss-of-efficiency', 't0': 70, 'efficiency': 0.25 if FAULT else 1.0}]) # 0.25
    ],
    nu=(0, 0, 0),  # 3DOF initial velocity [u, v, r]
    eta=(0, 0, 0),  # 3DOF initial position [n, e, psi]
    

)

diagnosis_module = DiagnosisOfBlueBoat3Dofs(np.array(6*[0.0]), np.array(6*[0.0]), dt)
# diagnosis_module = ParticleFilterDiagnosisBlueBoatActuators(
#     np.array(6*[0.0]), np.array(6*[0.0]), dt, R_OTTER[0:6, 0:6]*10, Q_OTTER[0:6, 0:6]
# )

navigation = NavigationOtter3WithEKF(
    np.array(6*[0]),
    np.array(6*[0]),
    dt
)

# Create environment with 3DOF vessel
env = NavEnv(
    own_vessel=otter_3dof,
    target_vessels=[],
    obstacles=[],
    dt=dt,
    current=Current(beta=-30.0*DEG2RAD, v=0.0),
)


# Plot path and some target points
ax = path.plot()
xypsi = np.array(path.get_target_wpts_from(20, 10, desired_speed*dt, N_horizon))
ax.scatter(xypsi[:, 1], xypsi[:, 0], c='red')
ax.set_title(f"Desired Path")
ax.set_aspect('equal')
plt.show()


print("Using 3DOF Otter model (EXTERNAL cost, tuning phase)")

# Setup 3DOF OCP
ocp = setup_ocp_3dof(N_horizon, Tf)
ocp_solver = AcadosOcpSolver(ocp)

nx = ocp_solver.acados_ocp.dims.nx  # Should be 6 for 3DOF
nu = ocp_solver.acados_ocp.dims.nu  # Should be 2 for thrusters

print("nx (states): ", nx)
print("nu (controls): ", nu)

# Simulation arrays
Nsim = int(Tsim // dt) 
simX = np.zeros((1, nx))
simY = np.zeros((1, nx))
simX_solver = np.zeros((1, nx))
simU = np.zeros((0, nu))
simD = np.zeros((0, 2)) # Diagnostic
simP = np.zeros((0, 1)) # Path progression

# Initial conditions - 3DOF state: [n, e, psi, u, v, r]
initial_eta_3dof = otter_3dof.get_eta_3dof()  # [n, e, psi]
initial_nu_3dof = otter_3dof.get_nu_3dof()    # [u, v, r]
simX[0, :] = np.concatenate([initial_eta_3dof, initial_nu_3dof, np.array([0, 0])])
simY[0, :] = np.concatenate([initial_eta_3dof, initial_nu_3dof, np.array([0, 0])])

simX_solver[0, :] = simX[0, :]

print(f"Initial state: {simX[0, :]}")

# Initialize solver with a reasonable trajectory guess
print("Initializing solver with non-zero trajectory...")
target_pos = np.array([5, 5, 0])  # target position
target_vel = np.array([desired_speed, 0, 0])  # target velocity

diagnosis = {'delta': [1, 1]}
for k in range(N_horizon):
    # Linear trajectory from current to target position
    alpha = k / max(1, N_horizon - 1)
    
    # Interpolated state
    x_init = np.zeros(ocp.dims.nx)
    x_init[0:3] = alpha * target_pos  # position
    x_init[3:6] = alpha * target_vel  # velocity
    
    # Small positive control to encourage movement
    u_init = np.array([12.0, 8.0])  # differential thruster to seed yaw change
    x_init[6:8] = u_init
    
    ocp_solver.set(k, "x", x_init)
    ocp_solver.set(k, "u", u_init)

# Set terminal state
ocp_solver.set(N_horizon, "x", np.concatenate([target_pos, target_vel, u_init]))

t = np.zeros((Nsim))

# closed loop simulation
i = 0
trunc = False
term = False
cum_reward = 0.0
print("Start closed-loop simulation")





def wrap_angle(a: float) -> float:
    return (a + np.pi) % (2*np.pi) - np.pi

current_state_ekf = simX[0, :]
while np.linalg.norm(simX[i, 0:2] - path.waypoints[-1]) >= 5:

    # Check for numerical stability before solving
    current_state = simY[i, :] if EKF else simX[i, :]
    

    # target_wpts = path.get_target_wpts_from(current_state_ekf[0], current_state_ekf[1], desired_speed*dt, N_horizon+2)
    target_wpts = path.get_target_wpts_from(current_state[0], current_state[1], desired_speed*dt, N_horizon+2)


    # Build and set parameter vector pdes for each stage
    eff1 = diagnosis['delta'][0] if FAULT_DIAGNOSIS else 1.0
    eff2 = diagnosis['delta'][1] if FAULT_DIAGNOSIS else 1.0
    for j in range(N_horizon):
        nd, ed, psid = target_wpts[j+1]
        psid = wrap_angle(psid)
        if j == 0 and i % 5 == 0:
            print(f"desired heading: {psid:.2f} | estimated heading: {wrap_angle(current_state_ekf[2]):.2f}")
        u_des, v_des, r_des = desired_speed, 0.0, 0.0
        p_stage = np.array([nd, ed, psid, u_des, v_des, r_des, eff1, eff2], dtype=float)
        ocp_solver.set(j, "p", p_stage)
        
    # Terminal parameters
    ndT, edT, psiT = target_wpts[N_horizon+1]
    pdes_terminal = np.array([ndT, edT, wrap_angle(psiT), desired_speed, 0.0, 0.0, eff1, eff2], dtype=float)
    ocp_solver.set(N_horizon, "p", pdes_terminal)
    
    # solve ocp and get next control input
    control_output = ocp_solver.solve_for_x0(x0_bar = current_state, fail_on_nonzero_status=False, print_stats_on_failure=False)
    # Retrieve stage cost for diagnosis (total NLP cost)
    try:
        cost_val = ocp_solver.get_cost()
    except Exception:
        cost_val = np.nan
    
    simU = np.append(simU, [control_output], axis=0) # [otter_3dof.actuators[0].info['u_actual'][0], otter_3dof.actuators[1].info['u_actual'][0]] # control_output
    north, east, yaw = simX[i, 0], simX[i, 1], wrap_angle(simX[i, 2])
    u_vel, v_vel, r_vel = simX[i, 3], simX[i, 4], simX[i, 5]
    n1, n2 = simU[i, 0], simU[i, 1]
    
    if i % 5 == 0:  # Print every 5 steps
        desired_heading = wrap_angle(target_wpts[1][2])
        print(f"Step {i:3d}: pos=({north:5.2f},{east:5.2f}) yaw={yaw:5.2f} vel=({u_vel:4.2f},{v_vel:4.2f},{r_vel:4.2f}) thrusters=({n1:6.1f},{n2:6.1f}) | desired heading: {desired_heading:5.2f} | cost: {cost_val:8.3f}")
    
    # Apply control to 3DOF vessel
    # The control commands will be applied through the environment step function
    # No need to manually convert thruster commands here
    
    # Simulate system dynamics
    observation, reward, term, trunc, info, done = env.step(control_commands=control_output)

    # Navigation
    observation, info = navigation(otter_3dof.eta.to_numpy(), otter_3dof.nu.to_numpy(), None, None, [], [], u_actual=np.array([actuator.info['u_actual'][0] for actuator in otter_3dof.actuators]), u_des=simU[i, :], efficiency=[eff1, eff2])
    eta_ekf, nu_ekf, u_actual_ekf = observation['eta'], observation['nu'], observation['u_actual']
    # print(observation['eta'], observation['nu'], observation['u_actual'])

    eta = eta_ekf if EKF else otter_3dof.eta.to_numpy()
    nu = nu_ekf if EKF else otter_3dof.nu.to_numpy()
    u_actual = u_actual_ekf if EKF else [actuator.u_actual_prev[0] for actuator in otter_3dof.actuators]

    # Diagnosis
    diagnosis, diagnosis_info = diagnosis_module(eta , nu, u_actual=u_actual) # (otter_3dof.eta.to_numpy(), otter_3dof.nu.to_numpy(), u_actual=[actuator.info['u_actual'][0] for actuator in otter_3dof.actuators])
    simD = np.append(simD, [diagnosis['delta']], axis=0)
    # print("Diagnosis: ", simD[i,:])
    
    # Render visualization (skip if unstable)
    try:
        env.render(mode="human")
    except (ValueError, RuntimeWarning) as e:
        print(f"Step {i}: Rendering failed due to numerical issues: {e}")
        break
    

    # Update state for next iteration
    current_eta_3dof = otter_3dof.get_eta_3dof()
    current_nu_3dof = otter_3dof.get_nu_3dof()
    current_thruster_speed = otter_3dof.get_thruster_actual_speeds()
    current_state_ekf = np.array([eta_ekf[0], eta_ekf[1], eta_ekf[5], nu_ekf[0], nu_ekf[1], nu_ekf[5], u_actual_ekf[0], u_actual_ekf[1]])
    simX = np.append(simX, [np.concatenate([current_eta_3dof, current_nu_3dof, current_thruster_speed])], axis=0)
    simY = np.append(simY, [current_state_ekf], axis=0)
    # print("Estimation error: ", simY[i+1]-simX[i+1])
    
    # Get solver prediction for comparison
    simX_solver = np.append(simX_solver, [ocp_solver.get(1, "x")], axis=0)
    simP = np.append(simP, [[path.progression(current_eta_3dof[0], current_eta_3dof[1])]], axis=0)

    # Warm start next iteration: shift predicted trajectory & controls
    for k in range(N_horizon):
        x_guess = ocp_solver.get(min(k+1, N_horizon), "x")
        ocp_solver.set(k, "x", x_guess)
        if k < N_horizon-1:
            u_guess = ocp_solver.get(k+1, "u")
            ocp_solver.set(k, "u", u_guess)
    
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
np.savez(filename, x=simX, u=simU, d=simD, p=simP, y=simY, ref=path.waypoints)

# Plot results
_, ax = plt.subplots()
ax.plot(simU[:i, 0], '--', label='Thruster 1 (command)', c='red')
ax.plot(simU[:i, 1], '--', label='Thruster 2 (command)', c='blue')
ax.plot(simX[:i, 6], label='Thruster 1 (actual)', c='red')
ax.plot(simX[:i, 7], label='Thruster 2 (actual)', c='blue')
ax.set_title('3DOF Control Inputs')
ax.set_xlabel('Time Steps')
ax.set_ylabel('Propeller Speed (RPM)')
ax.legend()
ax.grid(True)
plt.show(block=False)

_, ax = plt.subplots()
ax.plot(simD[:i, 0], c='red', label='Estimated (Thruster 1)')
ax.plot(simD[:i, 1], c='blue', label='Estimated (Thruster 2)')
# Overlay true fault profiles (dashed):
# T1: 1.0 before t=30s, 0.5 after; T2: 1.0 before t=70s, 0.25 after
t1_idx = int(30.0 / dt)
t2_idx = int(70.0 / dt)

ax.hlines(1.0, xmin=0, xmax=min(t1_idx, i), colors='red', linestyles='--')
if i > t1_idx:
    ax.hlines(0.5, xmin=t1_idx, xmax=i, colors='red', linestyles='--')

ax.hlines(1.0, xmin=0, xmax=min(t2_idx, i), colors='blue', linestyles='--')
if i > t2_idx:
    ax.hlines(0.25, xmin=t2_idx, xmax=i, colors='blue', linestyles='--')

# Vertical markers spanning only the step change (from previous value to next)
ax.vlines(t1_idx, ymin=0.5, ymax=1.0, colors='red', linestyles=':', linewidth=1.5, label='True (Thruster 1)')
ax.vlines(t2_idx, ymin=0.25, ymax=1.0, colors='blue', linestyles=':', linewidth=1.5, label='True (Thruster 2)')
ax.set_title('Fault Diagnosis')
ax.set_xlabel('Time Steps')
ax.set_ylabel('Efficiency [-]')
ax.legend()
ax.grid(True)
plt.show(block=False)

_, ax = plt.subplots()
ax.plot(simP[:i, 0], label='Path Progression')
ax.set_title('Path progression')
ax.set_xlabel('Time Steps')
ax.set_ylabel('Progression [-]')
ax.legend()
ax.grid(True)
plt.show(block=False)

_, ax = plt.subplots()
ax.plot(simX[:i+1, 1], simX[:i+1, 0], 'b-', label='Actual trajectory', linewidth=2)
ax.plot(simX_solver[:i+1, 1], simX_solver[:i+1, 0], 'r--', label='Solver trajectory', linewidth=2)
ax.plot([0], [0], 'go', markersize=8, label='Start')
path.plot(ax=ax, label='Target')
ax.set_title('3DOF Vehicle Trajectory')
ax.set_xlabel('East Position (m)')
ax.set_ylabel('North Position (m)')
ax.legend()
ax.grid(True)
ax.axis('equal')
plt.show(block=True)  # This will block until you close the window