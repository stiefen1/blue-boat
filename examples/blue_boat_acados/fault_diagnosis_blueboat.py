from python_vehicle_simulator.lib.diagnosis import IDiagnosis
import numpy as np
from typing import List, Tuple, Dict


class DiagnosisOfBlueBoat3Dofs(IDiagnosis):
    def __init__(
            self,
            eta: np.ndarray,
            nu: np.ndarray,
            dt: float,
            *args,
            lr: float = 50,
            efficiency: np.ndarray = np.ones((2,)),
            **kwargs
    ):
        super().__init__(eta=eta.copy(), nu=nu.copy(), params=efficiency.copy(), dt=dt, *args, **kwargs)
        self.init_model()
        self.lr = lr

    def __get__(self, eta:np.ndarray, nu:np.ndarray, u_actual:List[np.ndarray], *args, **kwargs) -> Tuple[Dict, Dict]:
        eta_prev, nu_prev = self.eta, self.nu
        n1, n2 = u_actual[0]['u_actual'][0], u_actual[1]['u_actual'][0]
        x = np.array([eta[0], eta[1], eta[5], nu[0], nu[1], nu[5]])[:, None]

        if n1 >= 0 and n2 >= 0:
            # pos
            f_lambda = self.f_pos
            Jdelta_lambda = self.J_delta_pos

        elif n1 <= 0 and n2 <= 0:
            # neg
            f_lambda = self.f_neg
            Jdelta_lambda = self.J_delta_neg

        elif n1 >= 0 and n2 <= 0:
            # k1_pos_k2_neg
            f_lambda = self.f_k1_pos_k2_neg
            Jdelta_lambda = self.J_delta_k1_pos_k2_neg
        
        elif n1 <= 0 and n2 >= 0:
            # k1_neg_k2_pos
            f_lambda = self.f_k1_neg_k2_pos
            Jdelta_lambda = self.J_delta_k1_neg_k2_pos

        else:
            raise ValueError(f"Invalid values for n1, n2. Got n1={n1}, n2={n2}.")

        error = f_lambda(eta_prev[0], eta_prev[1], eta_prev[5], nu_prev[0], nu_prev[1], nu_prev[5], n1, n2, self.params[0], self.params[1]) - x
        dfddelta = Jdelta_lambda(eta_prev[0], eta_prev[1], eta_prev[5], nu_prev[0], nu_prev[1], nu_prev[5], n1, n2)
        gradient = 2 * error.T @ dfddelta
        self.params = np.clip((self.params - self.lr * gradient)[0], 0, 1)
        info = {}
        return {'delta': self.params}, info
    
    def init_model(self) -> None:
        import sympy as sp
        from python_vehicle_simulator.vehicles.otter import OtterParameters3DOF, OtterThrusterParameters

        params = OtterParameters3DOF()
        actuator_params = OtterThrusterParameters()

        n, e, psi, u, v, r = sp.symbols('n e psi u v r')
        n1, n2 = sp.symbols('n1 n2')
        d1, d2 = sp.symbols('d1, d2')
        delta = sp.Matrix([d1, d2])
        eta = sp.Matrix([n, e, psi])
        nu = sp.Matrix([u, v, r])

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
        th1_neg = -d1 * actuator_params.k_neg * n1**2
        th1_pos = d1 * actuator_params.k_pos * n1**2 
        th2_neg = -d2 * actuator_params.k_neg * n2**2
        th2_pos = d2 * actuator_params.k_pos * n2**2 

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
            nu_kp1_pos[2, 0]    # r_k+1
        ])

        f_neg = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_neg[0, 0],   # u_k+1
            nu_kp1_neg[1, 0],   # v_k+1
            nu_kp1_neg[2, 0]    # r_k+1
        ])

        f_k1_pos_k2_neg = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_k1_pos_k2_neg[0, 0],   # u_k+1
            nu_kp1_k1_pos_k2_neg[1, 0],   # v_k+1
            nu_kp1_k1_pos_k2_neg[2, 0]    # r_k+1
        ])

        f_k1_neg_k2_pos = sp.Matrix([
            eta_kp1[0, 0],  # n_k+1
            eta_kp1[1, 0],  # e_k+1
            eta_kp1[2, 0],  # psi_k+1
            nu_kp1_k1_neg_k2_pos[0, 0],   # u_k+1
            nu_kp1_k1_neg_k2_pos[1, 0],   # v_k+1
            nu_kp1_k1_neg_k2_pos[2, 0]    # r_k+1
        ])

        J_delta_pos = f_pos.jacobian(delta)
        J_delta_neg = f_neg.jacobian(delta)
        J_delta_k1_pos_k2_neg = f_k1_pos_k2_neg.jacobian(delta)
        J_delta_k1_neg_k2_pos = f_k1_neg_k2_pos.jacobian(delta)

        # Lambdify
        self.J_delta_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2], J_delta_pos, 'numpy')
        self.J_delta_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2], J_delta_neg, 'numpy')
        self.J_delta_k1_pos_k2_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2], J_delta_k1_pos_k2_neg, 'numpy')
        self.J_delta_k1_neg_k2_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2], J_delta_k1_neg_k2_pos, 'numpy')

        self.f_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2, d1, d2], f_pos, 'numpy')
        self.f_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2, d1, d2], f_neg, 'numpy')
        self.f_k1_pos_k2_neg = sp.lambdify([n, e, psi, u, v, r, n1, n2, d1, d2], f_k1_pos_k2_neg, 'numpy')
        self.f_k1_neg_k2_pos = sp.lambdify([n, e, psi, u, v, r, n1, n2, d1, d2], f_k1_neg_k2_pos, 'numpy')




if __name__ == "__main__":
    diagnoser = DiagnosisOfBlueBoat3Dofs(
        np.array(6*[0]),
        np.array(6*[0]),
        0.1
    )
    print(diagnoser)