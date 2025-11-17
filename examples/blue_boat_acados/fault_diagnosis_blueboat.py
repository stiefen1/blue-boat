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
            lr: float = 30, # 50
            efficiency: np.ndarray = np.ones((2,)),
            **kwargs
    ):
        super().__init__(eta=eta.copy(), nu=nu.copy(), params=efficiency.copy(), dt=dt, *args, **kwargs)
        self.init_model()
        self.lr = lr

    def __get__(self, eta:np.ndarray, nu:np.ndarray, u_actual:List[np.ndarray], *args, **kwargs) -> Tuple[Dict, Dict]:
        eta_prev, nu_prev = self.eta, self.nu
        n1, n2 = u_actual[0], u_actual[1]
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

        # keep_max = np.zeros_like(gradient)
        # keep_max[0, np.argmax(gradient, axis=1)] = 1
        # gradient = keep_max * gradient

        self.params = np.clip((self.params - self.lr * gradient)[0], 0, 1)
        info = {}
        return {'delta': self.params}, info
    
    def init_model(self) -> None:
        import sympy as sp
        from python_vehicle_simulator.vehicles.otter import OtterParameters3DOF, OtterThrusterParameters

        params = OtterParameters3DOF()
        actuator_params = OtterThrusterParameters()

        n, e, psi, u, v, r, n1, n2 = sp.symbols('n e psi u v r n1 n2')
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


class ParticleFilterDiagnosisBlueBoatActuators(DiagnosisOfBlueBoat3Dofs):
    def __init__(
            self,
            eta:np.ndarray,
            nu:np.ndarray,
            dt:float,
            meas_cov:np.ndarray,
            process_cov:np.ndarray,
            *args,
            n_particles:int = 100, # Number of particles
            delta0:np.ndarray=np.ones((1, 2)),
            effective_size_thresh:int = None,
            **kwargs
    ) -> None:
        super().__init__(eta=eta, nu=nu, dt=dt, *args, delta0=delta0, **kwargs)
        self.meas_cov_inv:np.ndarray = np.linalg.inv(meas_cov)
        self.process_cov:np.ndarray = process_cov
        self.n_particles = n_particles
        self.effective_size_thresh = effective_size_thresh or n_particles // 10
        self.particles = np.ones((self.n_particles, 2)) * delta0
        self.weights = np.ones((self.n_particles,)) / self.n_particles

    def __get__(self, eta:np.ndarray, nu:np.ndarray, u_actual:List, *args, **kwargs) -> Tuple[Dict, Dict]:
        eta_prev, nu_prev = self.eta, self.nu
        n1, n2 = u_actual[0], u_actual[1]
        y = np.array([eta[0], eta[1], eta[5], nu[0], nu[1], nu[5]])[:, None]

        if n1 >= 0 and n2 >= 0:
            # pos
            f_lambda = self.f_pos

        elif n1 <= 0 and n2 <= 0:
            # neg
            f_lambda = self.f_neg

        elif n1 >= 0 and n2 <= 0:
            # k1_pos_k2_neg
            f_lambda = self.f_k1_pos_k2_neg
        
        elif n1 <= 0 and n2 >= 0:
            # k1_neg_k2_pos
            f_lambda = self.f_k1_neg_k2_pos

        else:
            raise ValueError(f"Invalid values for n1, n2. Got n1={n1}, n2={n2}.")
        
        n1 = u_actual[0]
        n2 = u_actual[1]
        

        # FT = self.FT_lambda(a1, n1, a2, n2, a3, n3, 1, 1, 1) # delta = [1, 1, 1]
        # if np.linalg.det(FT) != 0:
        #     FT_inv = np.linalg.inv(FT)
        #     d = FT_inv @ 
        
        x_hat = np.ndarray((6, self.n_particles))
        # process_noise = np.random.multivariate_normal(np.zeros(3), self.process_cov, size=self.n_particles)
        # new_particles = np.clip(self.particles + process_noise, 0, 1)
        # process_noise = np.array([0., 0., 0.])
        new_particles = self.particles.copy()
        p = np.random.uniform(0, 1, 2)
        for particle in new_particles:
            for i in range(2):
                if p[i] > 0.8:
                    e = np.random.uniform(-0.2, 0.2)
                    particle[i] = particle[i] + e
            
        new_particles = np.clip(new_particles, 0, 1)

        # new_particles = self.particles + process_noise

        
        # Process model
        for i in range(self.n_particles):
            # print("particle i: ", new_particles[i])
            x_hat[:, i] = f_lambda(
                eta_prev[0], eta_prev[1], eta_prev[5], nu_prev[0], nu_prev[1], nu_prev[5],
                n1, n2,
                new_particles[i, 0], new_particles[i, 1]
            )[:, 0]

        # plt.figure()
        # plt.scatter(x_hat[3, :], x_hat[4, :])
        # plt.title(f"u vs v - {self.n_particles}")
        # plt.show() 
        # plt.waitforbuttonpress()

        
        # Update weights
        diff = x_hat - y                    # shape (6, N)
        quad_form = np.einsum('ij,jk,ik->i', diff.T, self.meas_cov_inv, diff.T)  # length N
        likelihood = self.weights * np.exp(-0.5 * quad_form)
        # likelihood = self.weights * np.exp(-0.5*np.diag((x_hat-y[:, None]).T @ self.meas_cov @ (x_hat-y[:, None]))) # Check likelihood of this w.r.t measurement noise

        if np.sum(likelihood) > 1e-9:
            self.weights = likelihood / np.sum(likelihood)
        else:
            self.weights = np.ones((self.n_particles,)) / self.n_particles


        # Find best
        # best_particle = np.sum(self.weights[:, None] * new_particles, axis=0)
        # best_particle = new_particles[np.argmax(self.weights)]

        K = self.n_particles // 10  # or any number <= n_particles
        # 1) Get indices of particles with largest weights
        topK_idx = np.argsort(self.weights)[-K:]  # last K indices have largest weights
        # 2) Take weighted average among these K particles
        topK_weights = self.weights[topK_idx]
        topK_weights /= np.sum(topK_weights)     # normalize weights
        best_particle = np.sum(new_particles[topK_idx] * topK_weights[:, None], axis=0)

        # Resample with probability self.weights pick new_particles, if effective sample size < threshold
        effective_sample_size = 1 / np.sum(np.square(self.weights))
        if effective_sample_size < self.effective_size_thresh:
            # print("Resample!")
            # Draw N indices according to weights
            indices = np.random.choice(self.n_particles, size=self.n_particles, p=self.weights)
            # Resample particles and reset weights
            new_particles = new_particles[indices]
            self.weights = np.ones(self.n_particles) / self.n_particles

        self.particles = new_particles.copy()
        # print("std: ", np.std(self.particles, axis=0))
        # print("sample size: ", effective_sample_size)

        info = {'particles': new_particles.copy().T, 'top-k-particles': new_particles[topK_idx].copy().T, 'sigma': np.std(new_particles[topK_idx], axis=0)}
        return {'delta': best_particle}, info



if __name__ == "__main__":
    diagnoser = DiagnosisOfBlueBoat3Dofs(
        np.array(6*[0]),
        np.array(6*[0]),
        0.1
    )
    print(diagnoser)