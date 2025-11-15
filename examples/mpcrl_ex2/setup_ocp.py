from typing import Any, Tuple, List

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp

from leap_c.examples.utils.casadi import integrate_erk4, integrate_euler
from leap_c.ocp.acados.parameters import AcadosParameter, AcadosParameterManager

from python_vehicle_simulator.vehicles.revolt3 import RevoltParameters3DOF, RevoltThrusterParameters
from python_vehicle_simulator.utils.math_fn import R_casadi

def lagrange(xk:ca.SX, uk:ca.SX, pk_des:Tuple[float, float, float], nu_des:np.ndarray, param_manager: AcadosParameterManager, *args, **kwargs) -> ca.SX:
    """ 
    
    From Reinforcement learning-based NMPC for tracking control of ASVs:Theory and experiments (https://www.sciencedirect.com/science/article/pii/S0967066121002823)
    """
    return (param_manager.get("huber_penalty_weight") * huber_cost(xk, pk_des, param_manager) + param_manager.get("heading_penalty_weight") * heading_cost(xk, pk_des) + param_manager.get("singular_value_weight") * singularity_cost(uk, param_manager) + speed_cost(xk, nu_des, param_manager) + alpha_cost(uk, param_manager) + force_cost(uk, param_manager))
    # return ca.mtimes(ca.transpose(xk[0:3]-np.array(pk_des)), xk[0:3]-np.array(pk_des))

def mayer(xf:ca.SX, pk_des:np.ndarray, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> ca.SX:
    xdes = ca.vertcat(pk_des[0:3], np.array([nu_des, 0, 0]))
    return (xf-xdes).T @ param_manager.get("Q_terminal") @ (xf-xdes) 

def huber_cost(xk:Any, pk_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    return param_manager.get("huber_penalty_slope")**2 * (ca.sqrt(1 + ((xk[0]-pk_des[0])**2 + (xk[1]-pk_des[1])**2) / param_manager.get("huber_penalty_slope") **2) - 1 ) 

def heading_cost(xk:Any, pk_des:np.ndarray) -> Any:
    return 0.5 * (1 - ca.cos(xk[2] - pk_des[2])) # It's not this weight that makes it crazy

def singularity_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    T = RevoltThrusterParameters().T(uk[0], uk[1], uk[2])
    return 1 / (param_manager.get("singular_value_penalty") + ca.det(T @ T.T))

def speed_cost(xk:Any, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    return (xk[3:6]-nu_des).T @ param_manager.get("Q") @ (xk[3:6]-nu_des)

def alpha_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    return uk[0:3].T @ param_manager.get("Ra") @ uk[0:3]

def force_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    return uk[3:6].T @ param_manager.get("Rf") @ uk[3:6]

def create_revolt3_params(
) -> list[AcadosParameter]:
    """Returns a list of parameters used in the cartpole controller.

    Args:
        param_interface: Determines the exposed parameter interface of the controller.
        N_horizon: The number of steps in the MPC horizon.
    """
    
    vessel_params = RevoltParameters3DOF()
    actuators_params = RevoltThrusterParameters()
    return [
        # Cost matrix factorization parameters
        AcadosParameter(
            "Q", default=np.diag([1, 10, 10]), interface="fix" 
        ),  # cost weights of state residuals
        AcadosParameter(
            "Ra", default=np.diag([1e-2, 1e-2, 1e-2]), interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "Rf", default=1e-1*np.diag([1e-5, 1e-5, 1e-5]), interface="fix"
        ),  # cost weights of control input residuals
        AcadosParameter(
            "Q_terminal", default=np.diag([1, 1, 10, 1, 1, 1]), interface="fix"
        ),  # cost weights of control input residuals
        AcadosParameter(
            "singular_value_penalty", default=np.array([1e-3]), interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "huber_penalty_weight", default=np.diag([30]), interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "huber_penalty_slope", default=np.diag([10]),interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "heading_penalty_weight", default=np.diag([50]),interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "singular_value_weight", default=np.diag([1e-5]), interface="fix" 
        ),  # cost weights of control input residuals
        AcadosParameter(
            "efficiency", default=np.array([1, 1, 1]), interface="fix" # can vary over time
        ),
        AcadosParameter(
            "lbx", default=vessel_params.lbx, interface="fix"
        ),
        AcadosParameter(
            "ubx", default=vessel_params.ubx, interface="fix"
        ),
        AcadosParameter(
            "lbu", default=np.concatenate([actuators_params.lba, np.array(3*[0])]), interface="fix"
        ),
        AcadosParameter(
            "ubu", default=np.concatenate([actuators_params.uba, actuators_params.n_max]), interface="fix"
        ),
        AcadosParameter(
            "lbx", default=vessel_params.lbx, interface="fix"
        ),
        AcadosParameter(
            "ubx", default=vessel_params.ubx, interface="fix"
        ),
        AcadosParameter(
            "pdes", default=np.array([0, 0, 0, 0]), interface="non-learnable" # nd, ed, psid, ud
        )
    ]

def define_f_expl_expr(x:ca.SX, u:ca.SX, param_manager: AcadosParameterManager) -> ca.SX:
    eta = x[0:3]
    nu = x[3:6]
    a = u[0:3]
    n = u[3:6]

    delta = param_manager.get("efficiency")

    # dynamics
    vessel_params = RevoltParameters3DOF()
    thruster_params = RevoltThrusterParameters()
    Minv = vessel_params.Minv
    C = vessel_params.CA(nu) + vessel_params.CRB(nu)
    D = vessel_params.D
    
    tau = thruster_params.T(a[0], a[1], a[2]) @ (thruster_params.k_pos * n**2 * delta)   # Generalized actuator forces
    nu_dot = Minv @ (tau - (C+D) @ nu )                       # nu_dot
    eta_dot = R_casadi(eta[2]) @ nu_dot

    # Explicit continuous-time dynamics
    f_expl = ca.vertcat(
        eta_dot,
        nu_dot
    )
    return f_expl  # type:ignore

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

    ocp.model.name = "revolt3"

    ocp.dims.nx = 6 # (eta, nu)
    ocp.dims.nu = 6 # (f1, f2, f3, a1, a2, a3)

    x = ca.SX.sym("x", ocp.dims.nx)
    u = ca.SX.sym("u", ocp.dims.nu)

    param_manager = AcadosParameterManager(create_revolt3_params(), N_horizon)
    param_manager.assign_to_ocp(ocp)
    f_expl = define_f_expl_expr(x, u, param_manager)

    ocp.model.disc_dyn_expr = integrate_euler( # integrate_erk4(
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

    ocp.model.cost_expr_ext_cost = lagrange(x, u, (5, 0, 0), 0.5, param_manager)
    ocp.model.cost_expr_ext_cost_e = mayer(x, (5, 0, 0), 0.5, param_manager)

    # references
    # ocp.cost.yref = np.array([0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0])  # desired state and input
    # ocp.cost.yref_e = ocp.cost.yref[:nx]

    # ============== set constraints ================
    # Actuator constraints
    # NOTE: Use Fmax
    ocp.constraints.x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    ocp.constraints.lbu = param_manager.get("lbu")
    ocp.constraints.ubu = param_manager.get("ubu")
    ocp.constraints.idxbu = np.array([0, 1, 2, 3, 4, 5])

    ocp.constraints.lbx =  param_manager.get("lbx") # np.array([-np.pi])
    ocp.constraints.ubx = param_manager.get("ubx") # np.array([np.pi]) 
    ocp.constraints.idxbx = np.array([0, 1, 2, 3, 4, 5]) # np.array([2]) 

    # ============== set ocp options ================
    # prediction horizon
    ocp.solver_options.N_horizon = N_horizon
    ocp.solver_options.tf = Tf

    # additional ocp options
    ocp.solver_options.hessian_approx = 'EXACT'
    # ocp.solver_options.qp_tol = 1e-6 # 1e-8
    ocp.solver_options.nlp_solver_max_iter = 100
    # ocp.solver_options.globalization_fixed_step_length = 0.0
    ocp.solver_options.globalization = 'FUNNEL_L1PEN_LINESEARCH'

    # ocp.solver_options.nlp_solver_warm_start_first_qp_from_nlp
    ocp.solver_options.nlp_solver_warm_start_first_qp = True
    ocp.solver_options.nlp_solver_warm_start_first_qp_from_nlp = True
    
    # ============= Finalize =============
    ocp.code_export_directory = 'c_generated_code_ocp'

    return ocp


if __name__ == "__main__":
    print(setup_ocp(10, 2))