from python_vehicle_simulator.lib.navigation import INavigation
import numpy as np
from kalman_otter import EKFOtter3
from typing import Any, List, Tuple, Dict
from matplotlib.axes import Axes

Q_OTTER = np.diag([0.2**2, 0.2**2, (0.2*np.pi/180)**2, 0.02**2, 0.02**2, 15*np.pi/180/3600, 1, 1]) 
R_OTTER = np.diag([5e-3, 5e-3, 0.1*np.pi/180, 5e-3, 5e-3, 5e-3, 1, 1]) 


class NavigationOtter3WithEKF(INavigation):
    """
        According to https://ntnuopen.ntnu.no/ntnu-xmlui/handle/11250/2452115, measurement uncertainties for ReVolt are:

        heading +- 0.2°
        position +- 1cm
        u, v +- 0.05 m/s
        r not specified, assuming it is very low according to graph. let's say r +- 0.05 deg/s as well
    """
    def __init__(
            self,
            eta:np.ndarray,
            nu:np.ndarray,
            dt:float,
            *args,
            Q:np.ndarray = Q_OTTER,
            R:np.ndarray = R_OTTER,
            P0:np.ndarray = np.eye(8)*0.1,
            u_actual: np.ndarray = np.zeros((2,)),
            offset=None,
            std=None,
            **kwargs
    ):
        super().__init__(eta, nu, [], *args, **kwargs)
        if offset is None:
            self.offset = {
                'eta': (np.random.random(size=(6,))-0.5) * 2 * 0.0, # [-1, 1] * 0.5
                'nu': (np.random.random(size=(6,))-0.5) * 2 * 0.0, # [-1, 1] * 0.1
                'u_actual': (np.random.random(size=(2,))-0.5) * 2 * 0.0
            }

        if std is None:
            self.std = {
                'eta' : np.array([R[0, 0], R[1, 1], 0, 0, 0, R[2, 2]]),
                'nu' : np.array([R[3, 3], R[4, 4], 0, 0, 0, R[5, 5]]),
                'u_actual': np.array([R[6, 6], R[7, 7]])
            }
            # self.std = {
            #     'eta': (np.abs(np.random.random(size=(6,))-0.5)) * 2 * 0.5, # [-1, 1] * 0.5 
            #     'nu': (np.abs(np.random.random(size=(6,))-0.5)) * 2 * 0.1 # [-1, 1] * 0.1
            # }
            # self.std['eta'][5] = 0.05

        self.ekf = EKFOtter3(Q=Q, R=R, x0=np.array([eta[0], eta[1], eta[5], nu[0], nu[1], nu[5], u_actual[0], u_actual[1]]), P0=P0, dt=dt)
        
    def __get__(self, eta:np.ndarray, nu:np.ndarray, current:Any, wind:Any, obstacles:List[Any], target_vessels:List[Any], u_actual:np.ndarray, u_des:np.ndarray, efficiency: np.ndarray, *args, **kwargs) -> Tuple[Dict, Dict]:
        """
        
        """

        # Measurement
        eta = eta + np.random.normal(loc=self.offset['eta'], scale=self.std['eta'])
        nu = nu + np.random.normal(loc=self.offset['nu'], scale=self.std['nu'])
        u_actual = u_actual + np.random.normal(loc=self.offset['u_actual'], scale=self.std['u_actual'])
        
        # Filtering
        self.ekf.efficiency = efficiency
        x = self.ekf(np.array([u_des[0], u_des[1]]), np.array([eta[0], eta[1], eta[5], nu[0], nu[1], nu[5], u_actual[0], u_actual[1]]))

        observation = {
            "eta": np.array([x[0], x[1], 0, 0, 0, x[2]]),
            "nu": np.array([x[3], x[4], 0, 0, 0, x[5]]),
            "current": current,
            "wind": wind,
            "obstacles": obstacles,
            "target_vessels": target_vessels,
            "u_actual": np.array([x[6], x[7]])
        }

        info = {}
        return observation, info
    
    def reset(self):
        pass

    def __plot__(self, ax:Axes, *args, verbose:int=0, **kwargs) -> Axes:
        if self.last_observation is None:
            return ax
        
        eta = self.last_observation["eta"]
        ax.scatter(eta[1], eta[0], c='purple')
        return ax

    def __scatter__(self, ax:Axes, *args, **kwargs) -> Axes:
        if self.last_observation is None:
            return ax
        
        eta = self.last_observation["eta"]
        ax.scatter(eta[1], eta[0], c='purple')
        return ax

    def __fill__(self, ax:Axes, *args, **kwargs) -> Axes:
        return ax