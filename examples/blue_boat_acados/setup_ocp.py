from typing import Any, Tuple, List

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp

from leap_c.examples.utils.casadi import integrate_erk4, integrate_euler
from leap_c.ocp.acados.parameters import AcadosParameter, AcadosParameterManager

# from python_vehicle_simulator.vehicles.revolt3 import RevoltParameters3DOF, RevoltThrusterParameters
from python_vehicle_simulator.vehicles.otter import OtterParameters, OtterThrusterParameters
from python_vehicle_simulator.utils.math_fn import Smtrx
from python_vehicle_simulator.lib.physics import GRAVITY, Hoerner
from python_vehicle_simulator.utils.unit_conversion import knot_to_m_per_sec

from python_vehicle_simulator.utils.math_fn import R_casadi, Rzyx_casadi

INF = float('inf')

def lagrange(xk:ca.SX, uk:ca.SX, pk_des:Tuple[float, float, float], nu_des:np.ndarray, param_manager: AcadosParameterManager, *args, **kwargs) -> ca.SX:
    """ 
    
    From Reinforcement learning-based NMPC for tracking control of ASVs:Theory and experiments (https://www.sciencedirect.com/science/article/pii/S0967066121002823)
    """
    # return param_manager.get("huber_penalty_weight") * huber_cost(xk, pk_des, param_manager) + param_manager.get("heading_penalty_weight") * heading_cost(xk, pk_des) + speed_cost(xk, nu_des, param_manager) + thruster_cost(uk, param_manager)
    return quad_cost(xk, pk_des, param_manager) + param_manager.get("heading_penalty_weight") * heading_cost(xk, pk_des) + speed_cost(xk, nu_des, param_manager) + thruster_cost(uk, param_manager)

    # return ca.mtimes(ca.transpose(xk[0:3]-np.array(pk_des)), xk[0:3]-np.array(pk_des))

def mayer(xf:ca.SX, pk_des:np.ndarray, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> ca.SX:
    xdes = ca.vertcat(pk_des[0:3], nu_des)
    return (xf-xdes).T @ param_manager.get("Q_terminal") @ (xf-xdes) 

def huber_cost(xk:Any, pk_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    return param_manager.get("huber_penalty_slope")**2 * (ca.sqrt(1 + ((xk[0]-pk_des[0])**2 + (xk[1]-pk_des[1])**2) / param_manager.get("huber_penalty_slope") **2) - 1 ) 

def quad_cost(xk:Any, pk_des: Tuple[float, float, float], param_manager: AcadosParameterManager) -> Any:
    ne_des = np.array([pk_des[0], pk_des[1]])
    return (xk[0:2]-ne_des).T @ param_manager.get("Q_pos") @ (xk[0:2]-ne_des)

def heading_cost(xk:Any, pk_des:np.ndarray) -> Any:
    return 0.5 * (1 - ca.cos(xk[2] - pk_des[2])) # It's not this weight that makes it crazy

def speed_cost(xk:Any, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    return (xk[3:6]-nu_des).T @ param_manager.get("Q") @ (xk[3:6]-nu_des)

def thruster_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    return uk.T @ param_manager.get("Rt") @ uk

# def alpha_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
#     return uk[0:3].T @ param_manager.get("Ra") @ uk[0:3]

# def force_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
#     return uk[3:6].T @ param_manager.get("Rf") @ uk[3:6]

def lagrange_3dof(xk:ca.SX, uk:ca.SX, pk_des:np.ndarray, nu_des:np.ndarray, param_manager: AcadosParameterManager, *args, **kwargs) -> ca.SX:
    """ 3DOF version of lagrange cost function - state is [n, e, psi, u, v, r] """
    return quad_cost_3dof(xk, pk_des, param_manager) + param_manager.get("heading_penalty_weight") * heading_cost_3dof(xk, pk_des) + speed_cost_3dof(xk, nu_des, param_manager) + thruster_cost(uk, param_manager)

def mayer_3dof(xf:ca.SX, pk_des:np.ndarray, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> ca.SX:
    """ 3DOF version of mayer cost function - state is [n, e, psi, u, v, r] """
    xdes = ca.vertcat(pk_des[0:3], nu_des)
    return (xf-xdes).T @ param_manager.get("Q_terminal") @ (xf-xdes) 

def quad_cost_3dof(xk:Any, pk_des: np.ndarray, param_manager: AcadosParameterManager) -> Any:
    """ 3DOF version of quad cost - positions are [n, e] in states [0, 1] """
    ne_des = np.array([pk_des[0], pk_des[1]])
    return (xk[0:2]-ne_des).T @ param_manager.get("Q_pos") @ (xk[0:2]-ne_des)

def heading_cost_3dof(xk:Any, pk_des:np.ndarray) -> Any:
    """ 3DOF version of heading cost - heading is in state [2] """
    return 0.5 * (1 - ca.cos(xk[2] - pk_des[2]))

def speed_cost_3dof(xk:Any, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    """ 3DOF version of speed cost - velocities are [u, v, r] in states [3, 4, 5] """
    return (xk[3:6]-nu_des).T @ param_manager.get("Q") @ (xk[3:6]-nu_des)

def create_otter_params(
) -> list[AcadosParameter]:
    """Returns a list of parameters used in the cartpole controller.

    Args:
        param_interface: Determines the exposed parameter interface of the controller.
        N_horizon: The number of steps in the MPC horizon.
    """
    
    vessel_params = OtterParameters()
    actuators_params = OtterThrusterParameters()
    return [
        # Cost matrix factorization parameters
        AcadosParameter(
            "Q", default=np.diag([0.1, 0.1, 0.1]), interface="fix" 
        ),  # cost weights of state residuals
        AcadosParameter(
            "Q_pos", default=np.diag([100, 100]), interface="fix" 
        ), # cost weights of state residuals
        AcadosParameter(
            "Q_terminal", default=np.diag([1e2, 1e2, 0, 0, 0, 0]), interface="fix"
        ),  # cost weights of control input residuals
        AcadosParameter(
            "Rt", default=np.diag([1e-6, 1e-6]), interface="fix"
        ),  # cost weights of control input residuals
        AcadosParameter(
            "huber_penalty_weight", default=np.diag([30]), interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "huber_penalty_slope", default=np.diag([10]),interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "heading_penalty_weight", default=np.diag([5e3]),interface="fix" # 50
        ),  # cost weights of control input residuals
        AcadosParameter(
            "singular_value_weight", default=np.diag([1e-5]), interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "efficiency", default=np.array([1, 1, 1]), interface="fix" # can vary over time
        ),
        AcadosParameter(
            "lbx", default=np.array([-1e3, -1e3, -np.pi, -1, -1, -np.pi]), interface="fix"
        ),
        AcadosParameter(
            "ubx", default=np.array([1e3, 1e3, np.pi, knot_to_m_per_sec(3), 1, np.pi]), interface="fix"
        ),
        AcadosParameter(
            "lbu", default=np.array(2*[actuators_params.n_min]), interface="fix"
        ),
        AcadosParameter(
            "ubu", default=np.array(2*[actuators_params.n_max]), interface="fix"
        ),
        AcadosParameter(
            "pdes", default=np.array([0, 0, 0, 0]), interface="non-learnable" # nd, ed, psid, ud
        )
    ]

def create_otter_params_3dof() -> list[AcadosParameter]:
    """Returns a list of parameters used in the 3DOF Otter controller."""
    
    vessel_params = OtterParameters()
    actuators_params = OtterThrusterParameters()
    return [
        # Cost matrix factorization parameters
        AcadosParameter(
            "Q", default=np.diag([0.1, 0.1, 0.1]), interface="fix" 
        ),  # cost weights of velocity residuals [u, v, r] - moderate penalty on velocity error
        AcadosParameter(
            "Q_pos", default=np.diag([10, 10]), interface="fix" 
        ), # cost weights of position residuals [n, e] - moderate penalty on position error
        AcadosParameter(
            "Q_terminal", default=np.diag([50, 50, 5, 5, 5, 5]), interface="fix"
        ),  # terminal cost weights - moderate penalty on terminal error
        AcadosParameter(
            "Rt", default=np.diag([1e-3, 1e-3]), interface="fix"
        ),  # cost weights of control input residuals - increased control penalty for stability
        AcadosParameter(
            "heading_penalty_weight", default=np.diag([10.0]),interface="fix"
        ),  # heading cost weight (reduced from 5e3)
        AcadosParameter(
            "lbx_3dof", default=np.array([-1e3, -1e3, -np.pi, -1, -1, -np.pi]), interface="fix"
        ),  # state lower bounds [n, e, psi, u, v, r]
        AcadosParameter(
            "ubx_3dof", default=np.array([1e3, 1e3, np.pi, knot_to_m_per_sec(3), 1, np.pi]), interface="fix"
        ),  # state upper bounds [n, e, psi, u, v, r]
        AcadosParameter(
            "lbu", default=np.array(2*[actuators_params.n_min]), interface="fix"
        ),
        AcadosParameter(
            "ubu", default=np.array(2*[actuators_params.n_max]), interface="fix"
        ),
    ]

def crossFlowDrag(L,B,T,nu_r):
    """
    tau_crossflow = crossFlowDrag(L,B,T,nu_r) computes the cross-flow drag 
    integrals for a marine craft using strip theory. 

    M d/dt nu_r + C(nu_r)*nu_r + D*nu_r + g(eta) = tau + tau_crossflow
    """

    rho = 1026               # density of water
    n = 20                   # number of strips

    dx = L/20             
    Cd_2D = Hoerner(B,T)    # 2D drag coefficient based on Hoerner's curve

    Yh = 0
    Nh = 0
    xL = -L/2
    
    for i in range(0,n+1):
        v_r = nu_r[1]             # relative sway velocity
        r = nu_r[5]               # yaw rate
        Ucf = ca.fabs(v_r + xL * r) * (v_r + xL * r)
        Yh = Yh - 0.5 * rho * T * Cd_2D * Ucf * dx         # sway force
        Nh = Nh - 0.5 * rho * T * Cd_2D * xL * Ucf * dx    # yaw moment
        xL += dx
        
    
    tau_crossflow = np.array([0, Yh, 0, 0, 0, Nh])

    return tau_crossflow

def m2c(M, nu):
    """
    C = m2c(M,nu) computes the Coriolis and centripetal matrix C from the
    mass matrix M and generalized velocity vector nu (Fossen 2021, Ch. 3)
    """

    M = 0.5 * (M + M.T)     # systematization of the inertia matrix

    M11 = M[0:3,0:3]
    M12 = M[0:3,3:6] 
    M21 = M12.T
    M22 = M[3:6,3:6] 

    nu1 = nu[0:3]
    nu2 = nu[3:6]
    dt_dnu1 = np.matmul(M11,nu1) + np.matmul(M12,nu2)
    dt_dnu2 = np.matmul(M21,nu1) + np.matmul(M22,nu2)

    #C  = [  zeros(3,3)      -Smtrx(dt_dnu1)
    #      -Smtrx(dt_dnu1)  -Smtrx(dt_dnu2) ]
    C = ca.SX.zeros( (6,6) )    
    C[0:3,3:6] = -Smtrx(dt_dnu1)
    C[3:6,0:3] = -Smtrx(dt_dnu1)
    C[3:6,3:6] = -Smtrx(dt_dnu2)
        
    return C


def m2c_3dof(M: ca.SX, nu: ca.SX) -> ca.SX:
    """
    C = m2c_3dof(M, nu) computes the Coriolis and centripetal matrix C from the
    3DOF mass matrix M and the velocity vector nu (u, v, r).
    This exactly matches the NumPy implementation in Otter3DOF.__dynamics__()
    """
    # Extract mass matrix elements (note: m33 is not used in the actual Coriolis matrix)
    m11 = M[0, 0]  # surge mass
    m22 = M[1, 1]  # sway mass
    # m33 = M[2, 2]  # yaw inertia - not used in Coriolis matrix!
    
    # Extract velocity components
    u = nu[0]  # surge velocity
    v = nu[1]  # sway velocity  
    r = nu[2]  # yaw rate
    
    # Coriolis matrix for 3DOF surface vessel (exactly matching NumPy implementation)
    C = ca.SX.zeros(3, 3)
    C[0, 0] = 0
    C[0, 1] = 0  
    C[0, 2] = -m22 * v
    C[1, 0] = 0
    C[1, 1] = 0
    C[1, 2] = m11 * u
    C[2, 0] = m22 * v
    C[2, 1] = -m11 * u
    C[2, 2] = 0
    
    return C


def define_f_expl_expr_6dofs(x:ca.SX, u:ca.SX, param_manager: AcadosParameterManager) -> ca.SX:
    n1 = u[0]
    n2 = u[1]

    # dynamics
    vessel_params = OtterParameters()
    thruster_params = OtterThrusterParameters()

    # actuators
    # a1 = Thruster(xy=(0, 0.395), **vars(thruster_params))
    # a2 = Thruster(xy=(0, -0.395), **vars(thruster_params))
    # tau_actuators = a1.dynamics(np.array([n1]), None, None, dt) + a2.dynamics(np.array([n2]), None, None, dt)   # Generalized actuator forces

    k1 = ca.if_else(n1 > 0, thruster_params.k_pos, -thruster_params.k_neg)
    k2 = ca.if_else(n2 > 0, thruster_params.k_pos, -thruster_params.k_neg)


    thrust1 = k1 * n1**2
    f1 = np.array([1, 0, 0, 0, 0, 0.395]) * thrust1
    thrust2 = k2 * n2**2
    f2 = np.array([1, 0, 0, 0, 0, -0.395]) * thrust2
    tau_actuators = f1 + f2

    eta, nu = np.array([x[0], x[1], 0, 0, 0, x[2]]), np.array([x[3], x[4], 0, 0, 0, x[5]])

    u_c = 0 # current.u(eta[5])
    v_c = 0 # current.v(eta[5])

    nu_c = np.array([u_c, v_c, 0, 0, 0, 0])  # current velocity vector
    Dnu_c = np.array([nu[5]*v_c, -nu[5]*u_c, 0, 0, 0, 0]) # derivative
    nu_r = nu - nu_c  # relative velocity vector
    # print("nu_r: ", nu_r)

    # Rigid body and added mass Coriolis and centripetal matrices
    # CRB_CG = [ (m+mp) * Smtrx(nu2)          O3   (Fossen 2021, Chapter 6)
    #              O3                   -Smtrx(Ig*nu2)  ]
    CRB_CG = ca.SX.zeros((6, 6))
    CRB_CG[0:3, 0:3] = vessel_params.m_tot * Smtrx(nu[3:6])
    CRB_CG[3:6, 3:6] = -Smtrx(np.matmul(vessel_params.Ig, nu[3:6]))
    CRB = vessel_params.H_rg.T @ CRB_CG @ vessel_params.H_rg  # transform CRB from CG to CO

    CA = m2c(vessel_params.MA, nu_r)
    C = CRB + CA
    # print("CA: ", CA, "CRB: ", CRB) both are nan
    # print(vessel_params.MA)

    # Payload force and moment expressed in BODY
    R = Rzyx_casadi(*eta[3:6])
    f_payload = np.matmul(R.T, np.array([0, 0, vessel_params.mp * GRAVITY]))              
    m_payload = np.matmul(vessel_params.S_rp, f_payload)
    g_0 = np.array([ f_payload[0],f_payload[1],f_payload[2], 
                        m_payload[0],m_payload[1],m_payload[2] ])

    # Hydrodynamic linear damping + nonlinear yaw damping
    tau_damp = -np.matmul(vessel_params.D, nu_r)
    tau_damp[5] = tau_damp[5] - 10 * vessel_params.D[5, 5] * ca.fabs(nu_r[5]) * nu_r[5]

    # State derivatives (with dimension)
    tau_crossflow = crossFlowDrag(vessel_params.loa, vessel_params.B_pont, vessel_params.draft, nu_r)
    sum_tau = (
        tau_actuators
        + tau_damp
        + tau_crossflow
        - np.matmul(C, nu_r)
        - np.matmul(vessel_params.Gmtrx, eta)
        + g_0
    )

    # USV dynamics
    nu_dot = Dnu_c + np.matmul(vessel_params.Minv, sum_tau)
    nu_dot = ca.vertcat(nu_dot[0], nu_dot[1], nu_dot[5])

    eta_dot = R_casadi(eta[5]) @ nu_dot

    # Explicit continuous-time dynamics
    f_expl = ca.vertcat(
        eta_dot,
        nu_dot
    )

    print("tau: ", g_0)
    # print("f_expl[3]: ", f_expl[3])
    # print("f_expl: ", f_expl)
    return f_expl  # type:ignore


def define_f_expl_expr_3dofs(x: ca.SX, u: ca.SX, param_manager: AcadosParameterManager) -> ca.SX:
    """
    3DOF Otter dynamics for Acados OCP
    State: x = [n, e, psi, u, v, r] (3DOF position + 3DOF velocity)
    Control: u = [n1, n2] (propeller speeds)
    """
    # Control inputs
    n1 = u[0]  # Left propeller speed
    n2 = u[1]  # Right propeller speed
    
    # Import 3DOF parameters
    from python_vehicle_simulator.vehicles.otter import OtterParameters3DOF, OtterThrusterParameters
    
    vessel_params = OtterParameters3DOF()
    thruster_params = OtterThrusterParameters()
    
    # State variables
    # Position: [n, e, psi]
    n_pos = x[0]    # North position
    e_pos = x[1]    # East position  
    psi = x[2]      # Yaw angle
    
    # Velocity: [u, v, r] 
    u_vel = x[3]    # Surge velocity
    v_vel = x[4]    # Sway velocity
    r_vel = x[5]    # Yaw rate
    
    # Thruster dynamics (same as 6DOF version)
    k1 = ca.if_else(n1 > 0, thruster_params.k_pos, -thruster_params.k_neg)
    k2 = ca.if_else(n2 > 0, thruster_params.k_pos, -thruster_params.k_neg)
    
    thrust1 = k1 * n1**2
    thrust2 = k2 * n2**2
    
    # Thruster force allocation (3DOF: [X, Y, N])
    # Both thrusters at y = ±0.395m, producing surge force and yaw moment
    X_total = thrust1 + thrust2                           # Total surge force
    Y_total = 0.0                                         # No direct sway force from propellers
    N_total = 0.395 * thrust1 - 0.395 * thrust2         # Yaw moment (right - left)
    
    tau_actuators = ca.vertcat(X_total, Y_total, N_total)
    
    # 3DOF Coriolis-centripetal matrix (use 3DOF-specific function) 
    M_3dof = ca.SX(vessel_params.M)  # Convert to CasADi
    nu_3dof = ca.vertcat(u_vel, v_vel, r_vel)
    nu_3dof_sx = ca.SX(nu_3dof)  # Ensure it's SX type
    C = m2c_3dof(M_3dof, nu_3dof_sx)
    
    # Current velocity (simplified - no current for now)
    u_c = 0.0
    v_c = 0.0
    
    nu_c = ca.vertcat(u_c, v_c, 0.0)     # Current velocity in 3DOF
    nu_r = ca.vertcat(u_vel, v_vel, r_vel) - nu_c  # Relative velocity
    
    # Linear damping (reuse existing damping matrix)
    D_3dof = ca.SX(vessel_params.D)  # Convert to CasADi
    tau_damp_linear = -D_3dof @ nu_r
    
    # Quadratic damping (simplified)
    tau_damp_quad = ca.vertcat(
        -0.1 * ca.fabs(u_vel) * u_vel,  # Surge quadratic damping
        -0.2 * ca.fabs(v_vel) * v_vel,  # Sway quadratic damping
        -0.1 * ca.fabs(r_vel) * r_vel   # Yaw quadratic damping
    )
    
    # Cross-flow drag (simplified 3DOF version)
    Y_crossflow = -0.5 * 1026 * vessel_params.draft * 1.2 * ca.fabs(v_vel) * v_vel
    N_crossflow = -0.5 * 1026 * vessel_params.draft * 1.2 * (vessel_params.loa/4) * ca.fabs(v_vel) * v_vel
    tau_crossflow = ca.vertcat(0.0, Y_crossflow, N_crossflow)
    
    # Total forces and moments
    sum_tau = (
        tau_actuators
        + tau_damp_linear 
        + tau_damp_quad
        + tau_crossflow
        - C @ nu_r
    )
    
    # 3DOF dynamics: M * nu_dot = sum_tau (reuse existing inverse)
    M_inv_3dof = ca.SX(vessel_params.Minv)  # Convert to CasADi
    nu_dot = M_inv_3dof @ sum_tau
    
    # 3DOF kinematics: eta_dot = R(psi) * nu (reuse existing R_casadi function)
    eta_dot = R_casadi(psi) @ ca.vertcat(u_vel, v_vel, r_vel)
    
    # Complete state derivative: [eta_dot, nu_dot]
    f_expl = ca.vertcat(eta_dot, nu_dot)
    
    return f_expl



def setup_ocp(N_horizon: int, Tf: float) -> AcadosOcp:
    """Create an ocp object to formulate the OCP for the cartpole system.
    
    Args:
        Fmax: Maximum force that can be applied to the cart.
        N_horizon: Number of steps in the prediction horizon.
        Tf: Total time horizon of the prediction horizon.
    """
    # TODO Exercise 1.2: Fill in the blanks in this method
    # create ocp object to formulate the OCP
    ocp = AcadosOcp()
    
    # set model
    # Contains the dynamics of the CartPole environment
    # ocp.model = export_pendulum_model(dt=Tf/N_horizon)

    ocp.model.name = "blue_boat"

    ocp.dims.nx = 6 # (eta, nu)
    ocp.dims.nu = 2 # (f1, f2, f3, a1, a2, a3)

    x = ca.SX.sym("x", ocp.dims.nx)
    u = ca.SX.sym("u", ocp.dims.nu)

    dt = Tf/N_horizon

    param_manager = AcadosParameterManager(create_otter_params(), N_horizon)
    param_manager.assign_to_ocp(ocp)
    f_expl = define_f_expl_expr_6dofs(x, u, param_manager)

    ocp.model.disc_dyn_expr = integrate_erk4(
        f_expl=f_expl,
        x=x,
        u=u,
        p=[],
        dt=Tf/N_horizon,
    )

    ocp.solver_options.integrator_type = "DISCRETE"
    # ocp.solver_options.nlp_solver_max_iter = 200

    ocp.model.x = x
    ocp.model.u = u

    # ======================= set cost =======================
    # NOTE: NONLINEAR_LS pseudo: 0.5 * (y_expr - yref)^T W (y_expr - yref)
    ocp.cost.cost_type = 'EXTERNAL' # 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'EXTERNAL' # 'NONLINEAR_LS'

    # weight matrices
    # ocp.cost.W = np.diag([0, 1e1, 20, 1e3, 1e-1, 1e-1, 1e-1, 1e-1, 1e-1, 1e-5, 1e-5, 1e-5])  # state and input weights
    # ocp.cost.W_e = ocp.cost.W[:nx, :nx]

    # expressions for ys
    x = ocp.model.x
    u = ocp.model.u
    # NOTE (use x and u from the two lines above here)
    # ocp.model.cost_y_expr = ca.vertcat(x, u)
    # ocp.model.cost_y_expr_e = x

    nu_des = np.array([0.5, 0, 0])
    ocp.model.cost_expr_ext_cost = lagrange(x, u, (5, 5, np.pi/4), nu_des, param_manager)
    ocp.model.cost_expr_ext_cost_e = mayer(x, (5, 5, np.pi/4), nu_des, param_manager)

    # references
    # ocp.cost.yref = np.array([0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0])  # desired state and input
    # ocp.cost.yref_e = ocp.cost.yref[:nx]

    # ============== set constraints ================
    # Actuator constraints
    # NOTE: Use Fmax
    ocp.constraints.x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    ocp.constraints.lbu = param_manager.get("lbu")
    ocp.constraints.ubu = param_manager.get("ubu")
    ocp.constraints.idxbu = np.array([0, 1])

    ocp.constraints.lbx = param_manager.get("lbx")
    ocp.constraints.ubx = param_manager.get("ubx")
    ocp.constraints.idxbx = np.array([0, 1, 2, 3, 4, 5])

    # ============== set ocp options ================
    # prediction horizon
    ocp.solver_options.N_horizon = N_horizon
    ocp.solver_options.tf = Tf

    # additional ocp options
    # ocp.solver_options.hessian_approx = 'EXACT'
    # additional ocp options
    # ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    ocp.solver_options.qp_tol = 1e-6

    # ocp.solver_options.qp_tol = 1e-6 # 1e-8
    # ocp.solver_options.nlp_solver_max_iter = 100
    # ocp.solver_options.globalization_fixed_step_length = 0.0
    # ocp.solver_options.globalization = 'FUNNEL_L1PEN_LINESEARCH'

    # # ocp.solver_options.nlp_solver_warm_start_first_qp_from_nlp
    # ocp.solver_options.nlp_solver_warm_start_first_qp = True
    # ocp.solver_options.nlp_solver_warm_start_first_qp_from_nlp = True
    
    # ============= Finalize =============
    ocp.code_export_directory = 'c_generated_code_ocp'

    return ocp


def setup_ocp_3dof(N_horizon: int, Tf: float) -> AcadosOcp:
    """Create an ocp object to formulate the OCP for the 3DOF Otter system.
    
    Args:
        N_horizon: Number of steps in the prediction horizon.
        Tf: Total time horizon of the prediction horizon.
    """
    # create ocp object to formulate the OCP
    ocp = AcadosOcp()
    
    # set model
    ocp.model.name = "blue_boat_3dof"

    ocp.dims.nx = 6  # 3DOF state: [n, e, psi, u, v, r]
    ocp.dims.nu = 2  # 2 thrusters: [n1, n2]

    x = ca.SX.sym("x", ocp.dims.nx)
    u = ca.SX.sym("u", ocp.dims.nu)

    dt = Tf/N_horizon

    # Use 3DOF parameters (subset of full parameters)
    param_manager = AcadosParameterManager(create_otter_params_3dof(), N_horizon)
    param_manager.assign_to_ocp(ocp)
    
    # Use 3DOF dynamics
    f_expl = define_f_expl_expr_3dofs(x, u, param_manager)

    ocp.model.disc_dyn_expr = integrate_erk4(
        f_expl=f_expl,
        x=x,
        u=u,
        p=[],
        dt=Tf/N_horizon,
    )

    ocp.solver_options.integrator_type = "DISCRETE"

    ocp.model.x = x
    ocp.model.u = u

    # ======================= set cost =======================
    ocp.cost.cost_type = 'EXTERNAL'
    ocp.cost.cost_type_e = 'EXTERNAL'

    # 3DOF cost function
    nu_des = np.array([0.5, 0, 0])  # Desired velocity [u, v, r]
    pk_des_3dof = np.array([5, 5, 0])  # Desired position [n, e, psi]
    ocp.model.cost_expr_ext_cost = lagrange_3dof(x, u, pk_des_3dof, nu_des, param_manager)
    ocp.model.cost_expr_ext_cost_e = mayer_3dof(x, pk_des_3dof, nu_des, param_manager)

    # ============== set constraints ================
    # Initial conditions
    ocp.constraints.x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    # Control constraints
    ocp.constraints.lbu = param_manager.get("lbu")
    ocp.constraints.ubu = param_manager.get("ubu")
    ocp.constraints.idxbu = np.array([0, 1])

    # State constraints
    ocp.constraints.lbx = param_manager.get("lbx_3dof")
    ocp.constraints.ubx = param_manager.get("ubx_3dof")
    ocp.constraints.idxbx = np.array([0, 1, 2, 3, 4, 5])

    # ============== set ocp options ================
    ocp.solver_options.N_horizon = N_horizon
    ocp.solver_options.tf = Tf

    # solver settings - relaxed for better convergence
    ocp.solver_options.qp_tol = 1e-8  # Less strict tolerance
    ocp.solver_options.nlp_solver_max_iter = 200  # More iterations
    ocp.solver_options.nlp_solver_tol_stat = 1e-4  # Relaxed stationarity tolerance
    ocp.solver_options.nlp_solver_tol_eq = 1e-6    # Equality constraint tolerance
    ocp.solver_options.nlp_solver_tol_ineq = 1e-6  # Inequality constraint tolerance
    ocp.solver_options.nlp_solver_tol_comp = 1e-6  # Complementarity tolerance

    # ============= Finalize =============
    ocp.code_export_directory = 'c_generated_code_ocp_3dof'

    return ocp


if __name__ == "__main__":
    print("6DOF OCP:")
    print(setup_ocp(10, 2))
    print("\n3DOF OCP:")
    print(setup_ocp_3dof(10, 2))