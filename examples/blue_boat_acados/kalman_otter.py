from python_vehicle_simulator.lib.kalman import IExtendedKalmanFilter
import numpy as np


class EKFOtter3(IExtendedKalmanFilter):
    """
    3Dofs Extended Kalman Filter for the Revolt vessel


    CURRENTLY THIS KALMAN TAKES GENREALIZED FROCES AS INPUT BUT IT PREVENTS IT FROM BEING TESTED FOR ACTUATOR FAULTS, BECAUSE IT DOES NOT
    INCLUDE THE ACTUATION MODEL. -> WE HAVE TO CHANGE IT.

    According to https://ntnuopen.ntnu.no/ntnu-xmlui/handle/11250/2452115, measurement uncertainties for ReVolt are:

    heading +- 0.2°
    position +- 1cm
    u, v, r += 0.05
    
    """
    def __init__(
            self,
            x0:np.ndarray,
            dt:float,
            Q:np.ndarray,
            R:np.ndarray,
            P0:np.ndarray,
            *args,
            efficiency: np.ndarray = np.ones((2,)),
            **kwargs
            ):
        super().__init__(Q, R, x0, P0, dt, *args, **kwargs)
        self.efficiency = efficiency
        self.init_model()

    def init_model(self) -> None:
        import sympy as sp
        from python_vehicle_simulator.vehicles.otter import OtterParameters3DOF, OtterThrusterParameters

        params = OtterParameters3DOF()
        actuator_params = OtterThrusterParameters()

        T_n = 10 * self.dt

        n, e, psi, u, v, r = sp.symbols('n e psi u v r')
        n1, n2 = sp.symbols('n1 n2')
        n1_des, n2_des = sp.symbols('n1_des n2_des') # Goal is, among other things, to estimate n1, n2. Fault diagnosis will use these values
        eta = sp.Matrix([n, e, psi])
        nu = sp.Matrix([u, v, r])
        x = sp.Matrix([n, e, psi, u, v, r, n1, n2])

        n1_kp1 = n1 + (n1_des - n1) * self.dt / T_n
        n2_kp1 = n2 + (n2_des - n2) * self.dt / T_n

        # Kinematic equations: eta_dot = J(psi) * nu
        J_psi = sp.Matrix([
            [sp.cos(psi), -sp.sin(psi), 0],
            [sp.sin(psi), sp.cos(psi), 0],
            [0, 0, 1]
        ])
        eta_dot = J_psi @ nu
        eta_kp1 = eta + eta_dot * self.dt 

        # Coriolis-centripetal matrix (3DOF)        
        CRB = params.CRB(u, v, r)
        CA = params.CA(u, v, r)
        C = CA + CRB

        # Actuators
        th1_neg = -self.efficiency[0] * actuator_params.k_neg * n1**2
        th1_pos = self.efficiency[0] * actuator_params.k_pos * n1**2 
        th2_neg = -self.efficiency[1] * actuator_params.k_neg * n2**2
        th2_pos = self.efficiency[1] * actuator_params.k_pos * n2**2 

        tau_u_neg = th1_neg + th2_neg
        tau_u_pos = th1_pos + th2_pos
        tau_u_k1_pos_k2_neg = th1_pos + th2_neg
        tau_u_k1_neg_k2_pos = th1_neg + th2_pos

        tau_r_neg = 0.395 * th1_neg - 0.395 * th2_neg
        tau_r_pos = 0.395 * th1_pos - 0.395 * th2_pos
        tau_r_k1_pos_k2_neg = 0.395 * th1_pos - 0.395 * th2_neg
        tau_r_k1_neg_k2_pos = 0.395 * th1_neg - 0.395 * th2_pos

        tau_actuators_pos = sp.Matrix([tau_u_pos, 0, tau_r_pos])
        tau_actuators_neg = sp.Matrix([tau_u_neg, 0, tau_r_neg])
        tau_actuators_k1_pos_k2_neg = sp.Matrix([tau_u_k1_pos_k2_neg, 0, tau_r_k1_pos_k2_neg])
        tau_actuators_k1_neg_k2_pos = sp.Matrix([tau_u_k1_neg_k2_pos, 0, tau_r_k1_neg_k2_pos])

        
        # Total forces and moments
        tau_coriolis = - C @ nu
        tau_damping = - params.D @ nu
        tau_tot_pos = tau_actuators_pos + tau_coriolis + tau_damping
        tau_tot_neg = tau_actuators_neg + tau_coriolis + tau_damping
        tau_tot_k1_pos_k2_neg = tau_actuators_k1_pos_k2_neg + tau_coriolis + tau_damping
        tau_tot_k1_neg_k2_pos = tau_actuators_k1_neg_k2_pos + tau_coriolis + tau_damping
        
        # Acceleration
        nu_dot_pos = params.Minv @ tau_tot_pos
        nu_dot_neg = params.Minv @ tau_tot_neg
        nu_dot_k1_pos_k2_neg = params.Minv @ tau_tot_k1_pos_k2_neg
        nu_dot_k1_neg_k2_pos = params.Minv @ tau_tot_k1_neg_k2_pos

        nu_kp1_pos = nu + nu_dot_pos * self.dt
        nu_kp1_neg = nu + nu_dot_neg * self.dt
        nu_kp1_k1_pos_k2_neg = nu + nu_dot_k1_pos_k2_neg * self.dt
        nu_kp1_k1_neg_k2_pos = nu + nu_dot_k1_neg_k2_pos * self.dt
        
        f_pos = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_pos[0, 0],   # u_k+1
            nu_kp1_pos[1, 0],   # v_k+1
            nu_kp1_pos[2, 0],    # r_k+1
            n1_kp1,
            n2_kp1
        ])

        f_neg = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_neg[0, 0],   # u_k+1
            nu_kp1_neg[1, 0],   # v_k+1
            nu_kp1_neg[2, 0],    # r_k+1
            n1_kp1,
            n2_kp1
        ])

        f_k1_pos_k2_neg = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_k1_pos_k2_neg[0, 0],   # u_k+1
            nu_kp1_k1_pos_k2_neg[1, 0],   # v_k+1
            nu_kp1_k1_pos_k2_neg[2, 0],    # r_k+1
            n1_kp1,
            n2_kp1
        ])

        f_k1_neg_k2_pos = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_k1_neg_k2_pos[0, 0],   # u_k+1
            nu_kp1_k1_neg_k2_pos[1, 0],   # v_k+1
            nu_kp1_k1_neg_k2_pos[2, 0],    # r_k+1
            n1_kp1,
            n2_kp1
        ])

        Jx_pos = f_pos.jacobian(x)
        Jx_neg = f_neg.jacobian(x)
        Jx_k1_pos_k2_neg = f_k1_pos_k2_neg.jacobian(x)
        Jx_k1_neg_k2_pos = f_k1_neg_k2_pos.jacobian(x)

        # Lambdify
        # self.Jx_lambda = sp.lambdify([n, e, psi, u, v, r, n1, n2], J_delta_pos, 'numpy') # We don't care about k_neg != k_pos here for simplicity

        self.Jx_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2], Jx_pos, 'numpy')
        self.Jx_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2], Jx_neg, 'numpy')
        self.Jx_k1_pos_k2_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2], Jx_k1_pos_k2_neg, 'numpy')
        self.Jx_k1_neg_k2_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2], Jx_k1_neg_k2_pos, 'numpy')

        self.f_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2, n1_des, n2_des], f_pos, 'numpy')
        self.f_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2, n1_des, n2_des], f_neg, 'numpy')
        self.f_k1_pos_k2_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2, n1_des, n2_des], f_k1_pos_k2_neg, 'numpy')
        self.f_k1_neg_k2_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2, n1_des, n2_des], f_k1_neg_k2_pos, 'numpy')

    def f(self, x:np.ndarray, u:np.ndarray, *args, **kwargs) -> np.ndarray:
        """
        System's model: x' = f(x, u) + v | Here us is the actuator's generalized force
        """
        if u[0] >= 0 and u[1] >= 0:
            return self.f_pos(*(x.tolist() + u.tolist())).squeeze()
        elif u[0] <= 0 and u[1] <= 0:
            return self.f_neg(*(x.tolist() + u.tolist())).squeeze()
        elif u[0] >= 0 and u[1] <= 0:
            return self.f_k1_pos_k2_neg(*(x.tolist() + u.tolist())).squeeze()
        elif u[0] <= 0 and u[1] >= 0:
            return self.f_k1_neg_k2_pos(*(x.tolist() + u.tolist())).squeeze()
        else:
            raise ValueError(f"Invalid value received for u. Got u={u}")
    
    def dfdx(self, x:np.ndarray, *args, **kwargs) -> np.ndarray:
        """
        Jacobian of system's model: df/dx for x = x_prev, u = u_prev
        """
        n1, n2 = x[6], x[7]
        if n1 >= 0 and n2 >= 0:
            return self.Jx_pos(*(x.tolist())).squeeze()
        elif n1 <= 0 and n2 <= 0:
            return self.Jx_neg(*(x.tolist())).squeeze()
        elif n1 >= 0 and n2 <= 0:
            return self.Jx_k1_pos_k2_neg(*(x.tolist())).squeeze()
        elif n1 <= 0 and n2 >= 0:
            return self.Jx_k1_neg_k2_pos(*(x.tolist())).squeeze()
        else:
            raise ValueError(f"Invalid value received for n1, n2. Got n1={n1}, n2={n2}.")
    
    def h(self, x:np.ndarray, *args, **kwargs) -> np.ndarray:
        z = x # All states are measured
        return z

    def dhdx(self, x:np.ndarray, *args, **kwargs) -> np.ndarray:
        """
        Jacobian of the measurement's model: dh/dx for z = h(x)
        """
        return np.eye(*x.shape)