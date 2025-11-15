from typing import Literal, Tuple, Any

import casadi as ca
import gymnasium as gym
import numpy as np
from acados_template import AcadosModel, AcadosOcp

from leap_c.examples.utils.casadi import integrate_erk4
from leap_c.ocp.acados.parameters import AcadosParameter, AcadosParameterManager

from python_vehicle_simulator.vehicles.revolt3 import RevoltParameters3DOF, RevoltThrusterParameters
from python_vehicle_simulator.utils.math_fn import R_casadi

ReVolt3AcadosParamInterface = Literal["global", "stagewise"]
"""Determines the exposed parameter interface of the controller.
"global" means that learnable parameters are the same for all stages of the horizon,
while "stagewise" means that learnable parameters can vary between stages.
"""
ReVolt3AcadosCostType = Literal["EXTERNAL", "NONLINEAR_LS"]
"""The type of cost to use, either "EXTERNAL" or "NONLINEAR_LS". Both model the same cost function, 
but the former uses an exact Hessian in the optimization, while the latter uses a 
Gauss-Newton Hessian approximation.
"""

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
    T = RevoltThrusterParameters().T(uk[3], uk[4], uk[5])
    return 1 / (param_manager.get("singular_value_penalty") + ca.det(T @ T.T))

def speed_cost(xk:Any, nu_des:np.ndarray, param_manager: AcadosParameterManager) -> Any:
    return (xk[3:6]-nu_des).T @ param_manager.get("Q") @ (xk[3:6]-nu_des)

def alpha_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    return uk[3:6].T @ param_manager.get("Ra") @ uk[3:6]

def force_cost(uk:Any, param_manager: AcadosParameterManager) -> Any:
    return uk[0:3].T @ param_manager.get("Rf") @ uk[0:3]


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
            "Rf", default=np.diag([1e-5, 1e-5, 1e-5]), interface="fix"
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
            "singular_value_weight", default=np.diag([1e-5]), interface="learnable" 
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
            "lbu", default=np.concatenate([actuators_params.lba, actuators_params.f_min]), interface="fix"
        ),
        AcadosParameter(
            "ubu", default=np.concatenate([actuators_params.uba, actuators_params.f_max]), interface="fix"
        ),
        AcadosParameter(
            "pdes", default=np.array([0, 0, 0, 0]), interface="non-learnable" # nd, ed, psid, ud
        )
    ]


def define_f_expl_expr(model: AcadosModel, param_manager: AcadosParameterManager=None) -> ca.SX:
    eta = model.x[0:3]
    nu = model.x[3:6]
    f = model.u[0:3]
    a = model.u[3:6]

    delta = np.array([1, 1, 1]) if param_manager is None else param_manager.get("efficiency")

    # dynamics
    vessel_params = RevoltParameters3DOF()
    thruster_params = RevoltThrusterParameters()
    Minv = vessel_params.Minv
    C = vessel_params.CA(nu) + vessel_params.CRB(nu)
    D = vessel_params.D
    tau = thruster_params.T(a[0], a[1], a[2]) @ (f*delta)   # Generalized actuator forces
    nu_dot = Minv @ (tau - (C+D) @ nu )                       # nu_dot
    eta_dot = R_casadi(eta[2]) @ nu_dot

    # Explicit continuous-time dynamics
    f_expl = ca.vertcat(
        eta_dot,
        nu_dot
    )
    return f_expl  # type:ignore


def export_parametric_ocp(
    param_manager: AcadosParameterManager,
    cost_type: ReVolt3AcadosCostType = "EXTERNAL",
    name: str = "revolt3",
    N_horizon: int = 50,
    T_horizon: float = 0.2,
) -> AcadosOcp:
    ocp = AcadosOcp()

    ocp.solver_options.N_horizon = N_horizon
    ocp.solver_options.tf = T_horizon

    param_manager.assign_to_ocp(ocp)

    dt = ocp.solver_options.tf / ocp.solver_options.N_horizon

    ######## Model ########
    ocp.model.name = name

    ocp.dims.nx = 6 # (eta, nu)
    ocp.dims.nu = 6 # (f1, f2, f3, a1, a2, a3)
    # ocp.dims.np_global = 4 # xd, yd, psid, ud

    ocp.model.x = ca.SX.sym("x", ocp.dims.nx)
    ocp.model.u = ca.SX.sym("u", ocp.dims.nu)
    ocp.cost.yref = ca.SX.sym("yref", 4) # xd, yd, psid, ud
    ocp.cost.yref_e = ca.SX.sym("yref_e", 4) # xd, yd, psid, ud
    ocp.model.cost_y_expr = ca.vertcat(ocp.model.x, ocp.model.u)
    ocp.model.cost_y_expr_e = ocp.model.x

    # p = ca.vertcat(
    #     ,
        
    # )  # type:ignore
    ocp.model.p = ca.vertcat(param_manager.non_learnable_parameters.cat) # ca.SX.sym("p", ocp.dims.np)
    ocp.model.p_global = ca.vertcat(param_manager.learnable_parameters.cat)

    f_expl = define_f_expl_expr(ocp.model, param_manager=param_manager)
    ocp.model.disc_dyn_expr = integrate_erk4(
        f_expl=f_expl,
        x=ocp.model.x,
        u=ocp.model.u,
        p=ocp.model.p,
        dt=dt,
    )

    ######## Cost ########

    x = ocp.model.x
    u = ocp.model.u
    # p = ocp.model.p # stage-wise parameter -> I should use this one according to one of the TA
    yref = ocp.cost.yref
    yref_e = ocp.cost.yref_e

    if cost_type == "EXTERNAL":
        ocp.cost.cost_type = cost_type
        ocp.model.cost_expr_ext_cost = lagrange(x, u, yref[0:3], yref[3], param_manager=param_manager)

        ocp.cost.cost_type_e = cost_type
        ocp.model.cost_expr_ext_cost_e = mayer(x, yref_e[0:3], yref_e[3], param_manager=param_manager)

        ocp.solver_options.hessian_approx = "EXACT"
    else:
        raise ValueError(f"Cost type {cost_type} not supported. Use 'EXTERNAL' or 'NONLINEAR_LS'.")
    

    ######## Constraints ########
    ocp.constraints.idxbx_0 = np.array([0, 1, 2, 3, 4, 5])
    ocp.constraints.x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    ocp.constraints.lbu = param_manager.get("lbu")
    ocp.constraints.ubu = param_manager.get("ubu")
    ocp.constraints.idxbu = np.array([0, 1, 2, 3, 4, 5])

    ocp.constraints.lbx = param_manager.get("lbx")
    ocp.constraints.ubx = param_manager.get("ubx")
    ocp.constraints.idxbx = np.array([0, 1, 2, 3, 4, 5])
    ocp.constraints.lbx_e = ocp.constraints.lbx
    ocp.constraints.ubx_e = ocp.constraints.ubx
    ocp.constraints.idxbx_e = ocp.constraints.idxbx

    ######## Solver configuration ########
    ocp.solver_options.integrator_type = "DISCRETE"
    ocp.solver_options.nlp_solver_type = "SQP"

    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.qp_solver_ric_alg = 1

    return ocp


if __name__ == "__main__":
    N_horizon = 50
    param_manager = AcadosParameterManager(create_revolt3_params(), N_horizon)
    ocp = export_parametric_ocp(param_manager, N_horizon=N_horizon)
    print("OCP: ", ocp)
