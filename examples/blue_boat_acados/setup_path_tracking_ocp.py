from typing import Any, Tuple, List

import casadi as ca
import numpy as np
from numpy.typing import NDArray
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


def thruster_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    """Quadratic thruster usage penalty."""
    return uk.T @ param_manager.get("Rt") @ uk

# def alpha_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
#     return uk[0:3].T @ param_manager.get("Ra") @ uk[0:3]

# def force_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
#     return uk[3:6].T @ param_manager.get("Rf") @ uk[3:6]

def lagrange_3dof(xk:ca.SX, uk:ca.SX, pk_des:np.ndarray, nu_des:np.ndarray, param_manager: AcadosParameterManager, *args, **kwargs) -> Any:
    """3DOF stage cost expressed as sum-of-squares for GAUSS_NEWTON stability.

    State: xk = [n, e, psi, u, v, r]
    Parameters pk_des = [n_d, e_d, psi_d]; nu_des = [u_d, v_d, r_d]
    Cost structure: 0.5 * (||W_pos^{1/2}(pos_err)||^2 + w_heading * angle_err^2 + ||W_vel^{1/2}(vel_err)||^2 + ||W_thr^{1/2} u||^2)
    All weighting matrices kept from existing parameters (Q_pos, Q, Rt) and heading weight scalar.
    """
    # position error (2,)
    ne_des = ca.vertcat(pk_des[0], pk_des[1])
    pos_err = xk[0:2] - ne_des
    # heading error wrapped to (-pi,pi) using atan2 for smooth derivative
    ang_err = ca.atan2(ca.sin(xk[2] - pk_des[2]), ca.cos(xk[2] - pk_des[2]))
    # velocity error (3,)
    vel_err = xk[3:6] - nu_des
    # weights / matrices
    # Cast weighting matrices to SX to keep symbolic type
    Q_pos = param_manager.get("Q_pos")            # 2x2 DM
    Q_vel = param_manager.get("Q")                # 3x3 DM
    Rt = param_manager.get("Rt")                  # 2x2 DM
    w_heading_raw = param_manager.get("heading_weight")  # array([scalar])
    w_heading = w_heading_raw[0] if hasattr(w_heading_raw, "__len__") else w_heading_raw
    # Build quadratic terms (each already positive semi-definite)
    cost_pos = pos_err.T @ Q_pos @ pos_err
    cost_heading = w_heading * ang_err**2
    cost_vel = vel_err.T @ Q_vel @ vel_err
    cost_thr = uk.T @ Rt @ uk
    return 0.5 * (cost_pos + cost_heading + cost_vel + cost_thr)

def mayer_3dof(xf:ca.SX, pk_des:np.ndarray, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    """Terminal cost: quadratic penalty on full state deviation."""
    xdes = ca.vertcat(pk_des[0:3], nu_des)
    return 0.5 * (xf - xdes).T @ param_manager.get("Q_terminal") @ (xf - xdes)

def quad_cost_3dof(xk:Any, pk_des: np.ndarray, param_manager: AcadosParameterManager) -> Any:
    """(Deprecated) Position cost kept for reference; superseded by sum-of-squares form."""
    ne_des = ca.vertcat(pk_des[0], pk_des[1])
    return (xk[0:2]-ne_des).T @ param_manager.get("Q_pos") @ (xk[0:2]-ne_des)

def heading_cost_3dof(xk:Any, pk_des:np.ndarray) -> Any:
    """(Deprecated) Non-convex heading cost; replaced by wrapped quadratic in lagrange_3dof."""
    return 0.5 * (1 - ca.cos(xk[2] - pk_des[2]))

def speed_cost_3dof(xk:Any, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    """Velocity deviation quadratic cost (used in legacy formulation)."""
    return (xk[3:6]-nu_des).T @ param_manager.get("Q") @ (xk[3:6]-nu_des)



def create_otter_params_3dof() -> list[AcadosParameter]:
    """Returns a list of parameters used in the 3DOF Otter controller."""
    
    vessel_params = OtterParameters()
    actuators_params = OtterThrusterParameters()
    return [
    # Velocity weights: increase yaw rate penalty to tame overshoot
    AcadosParameter("Q", default=np.diag([1.0, 1.0, 50.0]), interface="fix"),
        AcadosParameter("Q_pos", default=np.diag([50.0, 50.0]), interface="fix"),
        AcadosParameter("Q_terminal", default=np.diag([80.0, 80.0, 20.0, 5.0, 5.0, 5.0]), interface="fix"),
    # Control effort weights: raise to discourage saturated thrusters
    AcadosParameter("Rt", default=np.diag([1e-2, 1e-2]), interface="fix"),
    # Scalar heading weight for wrapped quadratic term (choose moderate value)
    # Heading weight reduced to mitigate aggressive yaw acceleration
    AcadosParameter("heading_weight", default=np.array([1e1]), interface="fix"),
        AcadosParameter("lbx_3dof", default=np.array([-1e3, -1e3, -2*np.pi, -2.0, -1.0, -np.pi]), interface="fix"),
        AcadosParameter("ubx_3dof", default=np.array([1e3, 1e3, 2*np.pi, 2.0, 1.0, np.pi]), interface="fix"),
    # Narrower symmetric control bounds to avoid large thrust spikes
    AcadosParameter("lbu", default=np.array([actuators_params.n_min, actuators_params.n_min]), interface="fix"),
    AcadosParameter("ubu", default=np.array([actuators_params.n_max, actuators_params.n_max]), interface="fix"),
        AcadosParameter("pdes", default=np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), interface="non-learnable"),
    ]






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
    psi = x[2]      # Yaw angle
    
    # Velocity: [u, v, r] 
    u = x[3]    # Surge velocity
    v = x[4]    # Sway velocity
    r = x[5]    # Yaw rate
    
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

    # Current velocity (simplified - no current for now)
    u_c = 0.0
    v_c = 0.0
    
    nu_c = ca.vertcat(u_c, v_c, 0.0)     # Current velocity in 3DOF
    nu_r = ca.vertcat(u, v, r) - nu_c  # Relative velocity
    
    # Linear damping (reuse existing damping matrix)
    D = ca.SX(vessel_params.D)  # Convert to CasADi
    C = ca.SX(vessel_params.CA(nu_r[0], nu_r[1], r) + vessel_params.CRB(u, v, r))

    # Total forces and moments
    sum_tau = (
        tau_actuators
        - D @ nu_r 
        - C @ nu_r
    )
    
    # 3DOF dynamics: M * nu_dot = sum_tau (reuse existing inverse)
    M_inv_3dof = ca.SX(vessel_params.Minv)  # Convert to CasADi
    nu_dot = M_inv_3dof @ sum_tau
    
    # 3DOF kinematics: eta_dot = R(psi) * nu (reuse existing R_casadi function)
    eta_dot = R_casadi(psi) @ ca.vertcat(u, v, r)
    
    # Complete state derivative: [eta_dot, nu_dot]
    f_expl = ca.vertcat(eta_dot, nu_dot)
    
    return f_expl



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
        p=[],  # no additional parameters for integrator
        dt=Tf/N_horizon,
    )

    ocp.solver_options.integrator_type = "DISCRETE"

    ocp.model.x = x
    ocp.model.u = u

    # ======================= set cost =======================
    # Use EXTERNAL cost; references are passed via parameters (pdes)
    ocp.cost.cost_type = 'EXTERNAL'
    ocp.cost.cost_type_e = 'EXTERNAL'

    # Split desired reference from parameters
    pdes = param_manager.get("pdes")  # SX(6,)
    pk_des_3dof = pdes[0:3]
    nu_des_3dof = pdes[3:6]

    # External cost expressions
    ocp.model.cost_expr_ext_cost = lagrange_3dof(x, u, pk_des_3dof, nu_des_3dof, param_manager)
    ocp.model.cost_expr_ext_cost_e = mayer_3dof(x, pk_des_3dof, nu_des_3dof, param_manager)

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

    # Solver settings - use EXACT Hessian for EXTERNAL cost to avoid warnings
    # Use GAUSS_NEWTON with sum-of-squares cost for improved QP definiteness
    ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
    # Light Levenberg-Marquardt style regularization if supported (ignored otherwise)
    try:
        ocp.solver_options.levenberg_marquardt = 1e-4
    except AttributeError:
        pass
    ocp.solver_options.qp_tol = 1e-8
    ocp.solver_options.nlp_solver_max_iter = 200
    ocp.solver_options.nlp_solver_tol_stat = 1e-4
    ocp.solver_options.nlp_solver_tol_eq = 1e-6
    ocp.solver_options.nlp_solver_tol_ineq = 1e-6
    ocp.solver_options.nlp_solver_tol_comp = 1e-6

    # ============= Finalize =============
    ocp.code_export_directory = 'c_generated_code_ocp_3dof'

    return ocp


if __name__ == "__main__":
    print("3DOF OCP (path tracking) summary:")
    print(setup_ocp_3dof(10, 2))