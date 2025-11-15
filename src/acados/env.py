from dataclasses import dataclass
from typing import Any, Callable

import gymnasium as gym
import numpy as np
from gymnasium import spaces
from gymnasium.envs.classic_control import utils as gym_utils
from python_vehicle_simulator.vehicles.revolt3 import RevoltParameters3DOF, RevoltThrusterParameters
from python_vehicle_simulator.utils.math_fn import Rzyx, ssa


@dataclass(kw_only=True)
class ReVolt3EnvConfig:
    """Configuration for the ReVolt3 environment."""

    desired_speed: float = 0.5              # desired speed of the vessel [m/s]
    dt: float = 0.2                         # simulation time step [s]
    max_time: float = 60.0                  # maximum simulation time until truncation [s]
    delta: np.ndarray = np.array([1, 1, 1]) # Efficiency
    action_repeat:int = 1

    # path parameters
    path_params = {'d_tot':50, 'max_turn_deg':30, 'seg_len_range': (5, 10), 'start': (0, 0), 'initial_angle':0}
    horizon = 50
    desired_speed_range = (0.2, 1.0)

    # Actuators
    actuator_params = RevoltThrusterParameters()

    # observation space
    ne_range = {"min": np.array(2*[-path_params['d_tot']]), "max": np.array(2*[path_params['d_tot']])}
    uvr_range = {"min": np.array([-10, -10, -10]), "max": np.array([10, 10, 10])}
    rel_target_range = {"min":np.array(horizon*[0]), "max": np.array(horizon*[path_params['d_tot']])} # relative distance to a point of the horizon
    rel_yaw_range = {"min": np.array(horizon*[-np.pi]), "max": np.array(horizon*[np.pi])} # relative bearing angle to a point of the horizon
    speed_error_range = {"min": np.array([0]), "max": np.array([3*desired_speed_range[1]])}
    u_actual_range = {"min": np.concatenate([actuator_params.f_min, actuator_params.lba]), "max": np.concatenate([actuator_params.f_max, actuator_params.uba])}

    # Reward function
    huber_penalty_slope = 10 # delta
    huber_penalty_weight = 30 # q_x,y
    heading_penalty_weight = 50 # q_psi
    singular_value_penalty = 1e-3 # epsilon -> for nonsigular thruster configuration
    singular_value_weight = 1e-5 # rho -> for nonsigular thruster configuration



class ReVolt3Env(gym.Env):
    """
    An environment of the ReVolt3 model ship meant for path following

    Observation Space:
    ------------------

    The observation is a `ndarray` with shape `(4,)` and dtype `np.float32`
    representing the state of the system.

    | Num | Observation           | Min                 | Max               |
    |-----|-----------------------|---------------------|-------------------|
    | 0   | Cart Position         | -2*x_threshold      | 2*x_threshold     |
    | 1   | Pole Angle (theta)    | -2pi                | 2pi               |
    | 2   | Cart Velocity         | -Inf                | Inf               |
    | 3   | Pole Angular Velocity | -Inf                | Inf               |


    Action Space:
    -------------

    The action is a `ndarray` with shape `(1,)` which can take values in the range (-Fmax, Fmax)
    indicating the direction of the fixed force the cart is pushed with (action > 0 -> push right).


    Reward:
    -------
    Since this is an environment for the swingup task, the agent achieves maximum reward
    when the pole is upright (theta = 0) and minimum reward when the pole
    is hanging down (theta = pi or theta = -pi). In particular, the reward is symmetric around 0
    and bounded between 0 and 0.1 in each step.


    Terminates:
    -----------
    If the cart position is outside of the x_threshold interval (-x_threshold, x_threshold).

    Truncates:
    ----------
    After max_time seconds of simulation time.

    Info:
    -----
    The info dictionary contains:
    - "task": {"violation": bool, "success": bool}
      - violation: True if out of bounds
      - success: True if the pole was upright in the last 10 steps.

    Attributes:
        cfg: Configuration for the environment.
        reset_needed: A flag indicating whether the environment needs to be reset
            before the next step.
        t: The current time in the episode (since the last reset).
        x: The current state of the system.
        integrator: A function that performs one integration step of the system dynamics.
        x_trajectory: A list of states representing the states of the episode so far.
        action_space: The action space of the environment.
        observation_space: The observation space of the environment.
        render_mode: The mode to render with. Supported modes are: human, rgb_array, None.
        pos_trajectory: A list of cart positions representing a planned trajectory
            (e.g., from the controller). Only used for rendering.
        pole_end_trajectory: A list of pole end positions representing a planned trajectory
            of the pole end (e.g., from the controller). Only used for rendering.
        screen_width: The width of the rendering screen.
        screen_height: The height of the rendering screen.
        window: The pygame window used for rendering.
        clock: The pygame clock used for rendering.
    """

    cfg: ReVolt3EnvConfig
    reset_needed: bool
    t: float
    x: np.ndarray | None
    integrator: Callable
    x_trajectory: list[np.ndarray]
    action_space: gym.spaces.Box
    observation_space: gym.spaces.Box
    render_mode: str | None
    pos_trajectory: list[float] | None
    pole_end_trajectory: list[tuple[float, float]] | None
    screen_width: int
    screen_height: int
    window: Any  # pygame window object
    clock: Any  # pygame clock object

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 30}

    def __init__(self, render_mode: str | None = None, cfg: ReVolt3EnvConfig | None = None):
        """
        Args:
            render_mode: The mode to render with. Supported modes are: human, rgb_array, None.
            cfg: Configuration for the environment. If None, default configuration is used.
        """
        self.cfg = ReVolt3EnvConfig() if cfg is None else cfg

        def f_explicit(
            x,
            u,
        ):
            eta = x[0:3]
            nu = x[3:6]
            f = u[0:3]
            a = u[3:6]

            # dynamics
            vessel_params = RevoltParameters3DOF()
            thruster_params = RevoltThrusterParameters()
            Minv = vessel_params.Minv
            C = vessel_params.CA(nu) + vessel_params.CRB(nu)
            D = vessel_params.D
            tau = thruster_params.T(a[0], a[1], a[2]) @ (f*self.cfg.delta)  # Generalized actuator forces
            nu_dot = Minv @ (tau - (C+D) @ nu )                             # nu_dot
            eta_dot = Rzyx(0, 0, eta[2]) @ nu_dot

            # Explicit continuous-time dynamics
            f_expl = np.concatenate([
                eta_dot,
                nu_dot
            ])

            return f_expl

        def rk4_step(f, x, u, h):
            k1 = f(x, u)
            k2 = f(x + 0.5 * h * k1, u)
            k3 = f(x + 0.5 * h * k2, u)
            k4 = f(x + h * k3, u)
            return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

        self.integrator = lambda x, u, h: rk4_step(f_explicit, x, u, h)

        self.observation_space = gym.spaces.Dict(
            {
                "ne": gym.spaces.Box(-1.0, 1.0, shape=(2,)),                    # Because we want the vessel to remain within bounds
                "uvr": gym.spaces.Box(-1.0, 1.0, shape=(3,)),                   # Surge-Sway-YawRate
                "rel_target": gym.spaces.Box(-1.0, 1.0, shape=(self.horizon,)), # Easier to figure out using relative pose
                "rel_yaw": gym.spaces.Box(-1.0, 1.0, shape=(self.horizon,))  ,
                "speed_error": gym.spaces.Box(-1.0, 1.0, shape=(1,)),
                "u_actual": gym.spaces.Box(-1.0, 1.0, shape=(6,))      
            }
        )
        self.action_space = gym.spaces.Box(-np.ones(shape=(6,)), np.ones(shape=(6,))) # action space is -1, +1

        self.reset_needed = True
        self.t = 0
        self.x = None
        self.x_trajectory = []

        # For rendering
        if not (render_mode is None or render_mode in self.metadata["render_modes"]):
            raise ValueError(f"render_mode must be one of {self.metadata['render_modes']}")
        self.render_mode = render_mode
        self.pos_trajectory = None
        self.pole_end_trajectory = None
        self.screen_width = 600
        self.screen_height = 400
        self.window = None
        self.clock = None

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict]:
        if self.reset_needed:
            raise Exception("Call reset before using the step method.")
        self.x = self.integrator(self.x, action, self.cfg.dt)
        self.x_trajectory.append(self.x)  # type: ignore
        self.t += self.cfg.dt
        
        term = self.terminated()

        r = self.reward(action) # abs(np.pi - (abs(theta))) / (10 * np.pi)  # Reward for swingup; Max: 0.1

        trunc = False
        info = {"task": {"violation": term, "success": False}}
        if self.t > self.cfg.max_time:
            success = True # Should be change for something meaningful
            info = {"task": {"violation": False, "success": success}}
            trunc = True
        self.reset_needed = trunc or term

        obs = self.get_normalized_state()

        return self.x, r, term, trunc, info
    
    def get_normalized_state(self) -> np.ndarray:
        """Convert internal state to normalized observation format."""
        # Get raw values
        ne = self.x[0:2]
        uvr = self.x[3:6]
        distances, rel_yaws = [], []
        for target in self.path.get_target_wpts_from(ne[0], ne[1], self.cfg.action_repeat*self.cfg.dt*self.cfg.desired_speed, self.cfg.horizon):
            delta = target[0:2] - ne
            distance = float(np.linalg.norm(delta))
            rel_yaw = ssa(self.x[2] + np.atan2(-delta[1], delta[0]))
            distances.append(distance)
            rel_yaws.append(rel_yaw)

        u_actual = np.concatenate([actuator.u_actual_prev for actuator in self.own_vessel.actuators])

        # Normalize each and cast to float32
        ne_norm = self._normalize(ne, self.ne_range["min"], self.ne_range["max"]).astype(np.float32)
        uvr_norm = self._normalize(uvr, self.uvr_range["min"], self.uvr_range["max"]).astype(np.float32)
        rel_target_norm = self._normalize(np.array(distances), self.rel_target_range["min"], self.rel_target_range["max"]).astype(np.float32)
        rel_yaw_norm = self._normalize(np.array(rel_yaws), self.rel_yaw_range["min"], self.rel_yaw_range["max"]).astype(np.float32)
        speed_error_norm = self._normalize(np.array(self.own_vessel.nu.u - self.desired_speed), self.speed_error_range["min"], self.speed_error_range["max"]).astype(np.float32)
        u_actual_norm = self._normalize(u_actual, self.u_actual_range["min"], self.u_actual_range["max"]).astype(np.float32)

        return {
            "ne": ne_norm,
            "uvr": uvr_norm,
            "rel_target": rel_target_norm,
            "rel_yaw": rel_yaw_norm,
            "speed_error": speed_error_norm,
            "u_actual": u_actual_norm,
        }

    def _normalize(self, x, min_val, max_val):
        """Normalize x from [min_val, max_val] to [-1, 1]."""
        return 2 * (x - min_val) / (max_val - min_val) - 1


    def terminated(self) -> bool:
        return False

    def reward(self, u:np.ndarray) -> float:
        eta = self.x[0:3]
        nu = self.x[3:6]
        eta_d = np.array(self.path.get_target_wpts_from(eta[0], eta[1], 0, 1)[0]) # dp is wrong but we don't care because we only take the first point
        nu_d = np.array([self.cfg.desired_speed, 0, 0])
        force = u[0:3]
        alpha = u[3:6]
        return -self.cost(eta, nu, eta_d, nu_d, force, alpha) #float(np.exp(-self.cost(eta, nu, eta_d, nu_d, force, alpha)/10))

    def cost(self, eta:np.ndarray, nu:np.ndarray, eta_d:np.ndarray, nu_d:np.ndarray, force:np.ndarray, alpha:np.ndarray=np.array([0, 0, 0])) -> float:
        cost = self.cfg.huber_penalty_weight * self.cost_tracking(eta[0:2], eta_d[0:2])
        cost += self.cfg.heading_penalty_weight * self.cost_heading(eta[2], eta_d[2])
        cost += self.cfg.singular_value_weight * self.cost_singularity(alpha)
        cost += self.cost_speed(nu, nu_d)
        cost += self.cost_alpha(alpha)
        cost += self.cost_force(force)
        return float(cost[0, 0])
    
    def cost_tracking(self, p:np.ndarray, p_d:np.ndarray) -> float:
        return float(self.huber_penalty_slope**2 * (np.sqrt(1 + ((p[0:2]-p_d[0:2]).T @ (p[0:2]-p_d[0:2])) / self.huber_penalty_slope**2) - 1))
    
    def cost_heading(self, psi:float, psi_d:float) -> float:
        return float((1 - np.cos(psi - psi_d)) / 2)
    
    def cost_speed(self, nu:np.ndarray, nu_d:np.ndarray) -> float:
        return float((nu-nu_d).T @ self.Q @ (nu-nu_d))
    
    def cost_alpha(self, alpha:np.ndarray) -> float:
        return alpha.T @ self.Ra @ alpha
    
    def cost_force(self, force:np.ndarray) -> float:
        return force.T @ self.Rf @ force
    
    def cost_singularity(self, alpha:np.ndarray) -> float:
        B = np.array([
            [np.cos(alpha[0]), np.sin(alpha[0]), self.own_vessel.actuators[0].xy[0]*np.sin(alpha[0]) - self.own_vessel.actuators[0].xy[1] * np.cos(alpha[0])],
            [np.cos(alpha[1]), np.sin(alpha[1]), self.own_vessel.actuators[1].xy[0]*np.sin(alpha[1]) - self.own_vessel.actuators[1].xy[1] * np.cos(alpha[1])],
            [np.cos(alpha[2]), np.sin(alpha[2]), self.own_vessel.actuators[2].xy[0]*np.sin(alpha[2]) - self.own_vessel.actuators[2].xy[1] * np.cos(alpha[2])]
        ])
        return 1/(np.linalg.det(B@B.T) + self.singular_value_penalty)
    

    def reset(
        self, *, seed: int | None = None, options: dict | None = None
    ) -> tuple[np.ndarray, dict]:  # type: ignore
        if seed is not None:
            super().reset(seed=seed)
            self.observation_space.seed(seed)
            self.action_space.seed(seed)
            self.path
        self.t = 0
        self.x = self.init_state(options)
        self.reset_needed = False

        self.x_trajectory = []
        self.pos_trajectory = None
        self.pole_end_trajectory = None
        return self.x, {}

    def init_state(self, options: dict | None) -> np.ndarray:
        return np.array([0.0, np.pi, 0.0, 0.0], dtype=np.float32)

    def include_this_state_trajectory_to_rendering(self, state_trajectory: np.ndarray):
        """Meant for setting a state trajectory for rendering.
        If a state trajectory is not set before the next call of render,
        the rendering will not render a state trajectory.

        NOTE: The record_video wrapper of gymnasium will call render() AFTER every step.
        This means if you use the wrapper,
        make a step,
        calculate action and state trajectory from the observations,
        and input the state trajectory with this function before taking the next step,
        the picture being rendered after this next step will be showing
        the trajectory planned BEFORE DOING the step.
        """
        self.pos_trajectory = []
        self.pole_end_trajectory = []
        for x in state_trajectory:
            self.pos_trajectory.append(x[0])
            self.pole_end_trajectory.append(self.calc_pole_end(x[0], x[1], self.cfg.length))

    def calc_pole_end(self, x_coord: float, theta: float, length: float) -> tuple[float, float]:
        # NOTE: The minus is necessary because theta is seen as counterclockwise
        pole_x = x_coord - length * np.sin(theta)
        pole_y = length * np.cos(theta)
        return pole_x, pole_y

    def render(self):
        import pygame
        from pygame import gfxdraw

        if self.window is None and self.render_mode == "human":
            pygame.init()
            pygame.display.init()
            self.window = pygame.display.set_mode((self.screen_width, self.screen_height))
        if self.clock is None and self.render_mode == "human":
            self.clock = pygame.time.Clock()

        if self.x is None:
            return None

        world_width = 2 * self.cfg.x_threshold
        center = (int(self.screen_width / 2), int(self.screen_height / 2))
        scale = self.screen_width / world_width
        polewidth = 10.0
        polelen = scale * self.cfg.length
        cartwidth = 50.0
        cartheight = 30.0
        axleoffset = cartheight / 4.0
        ground_height = 180

        canvas = pygame.Surface((self.screen_width, self.screen_height))
        canvas.fill((255, 255, 255))

        # ground
        gfxdraw.hline(canvas, 0, self.screen_width, ground_height, (0, 0, 0))

        # cart
        left, right, top, bot = (
            -cartwidth / 2,
            cartwidth / 2,
            cartheight / 2,
            -cartheight / 2,
        )

        pos = self.x[0]  # type:ignore
        theta = self.x[1]  # type:ignore
        cartx = pos * scale + center[0]
        cart_coords = [(left, bot), (left, top), (right, top), (right, bot)]
        cart_coords = [(c[0] + cartx, c[1] + ground_height) for c in cart_coords]
        gfxdraw.aapolygon(canvas, cart_coords, (0, 0, 0))
        gfxdraw.filled_polygon(canvas, cart_coords, (0, 0, 0))

        # pole
        left, right, top, bot = (
            -polewidth / 2,
            polewidth / 2,
            polelen - polewidth / 2,
            -polewidth / 2,
        )

        pole_coords = []
        for coord in [(left, bot), (left, top), (right, top), (right, bot)]:
            coord = pygame.math.Vector2(coord).rotate_rad(theta)
            coord = (coord[0] + cartx, coord[1] + ground_height + axleoffset)
            pole_coords.append(coord)
        pole_color = (202, 152, 101)
        gfxdraw.aapolygon(canvas, pole_coords, pole_color)
        gfxdraw.filled_polygon(canvas, pole_coords, pole_color)

        # Axle of pole
        gfxdraw.aacircle(
            canvas,
            int(cartx),
            int(ground_height + axleoffset),
            int(polewidth / 2),
            (129, 132, 203),
        )
        gfxdraw.filled_circle(
            canvas,
            int(cartx),
            int(ground_height + axleoffset),
            int(polewidth / 2),
            (129, 132, 203),
        )

        # Draw the planned trajectory if it exists
        if self.pos_trajectory is not None:
            if self.pole_end_trajectory is None:
                raise AttributeError("Why is pole_end_trajectory None, but pos_trajectory isn't?")
            planxs = [int(x * scale + center[0]) for x in self.pos_trajectory]
            plan_pole_end = [
                (
                    int(x * scale + center[0]),
                    int(ground_height + axleoffset + y * scale - polewidth / 2),
                )
                for x, y in self.pole_end_trajectory
            ]

            r = 3  # Radius of the small circles representing the trajectory points

            # Draw the positions offset in the y direction for better visibility
            for i, planx in enumerate(planxs):
                if abs(planx) + r > self.screen_width:
                    # Dont render out of bounds
                    continue
                gfxdraw.filled_circle(canvas, int(planx), int(ground_height + i), r, (255, 5, 5))
            for i, plan_pole_end in enumerate(plan_pole_end):
                if abs(plan_pole_end[0]) + r > self.screen_width:
                    # Dont render out of bounds
                    continue
                gfxdraw.filled_circle(
                    canvas, int(plan_pole_end[0]), int(plan_pole_end[1]), r, (5, 255, 5)
                )

        canvas = pygame.transform.flip(canvas, False, True)

        if self.render_mode == "human":
            self.window.blit(canvas, (0, 0))  # type:ignore
            pygame.event.pump()
            pygame.display.update()
            self.clock.tick(self.metadata["render_fps"])  # type:ignore

        else:  # rgb_array
            return np.transpose(np.array(pygame.surfarray.pixels3d(canvas)), axes=(1, 0, 2))

    def close(self):
        if self.window is not None:
            import pygame

            pygame.display.quit()
            pygame.quit()


class ReVolt3BalanceEnv(ReVolt3Env):
    """The same as the CartPoleEnv, but instead of swinging up, the pole starts in an upwards,
    slightly disbalanced, position and the agent should learn to balance the pole.
    """

    def init_state(self, options: dict | None) -> np.ndarray:
        low, high = gym_utils.maybe_parse_reset_bounds(
            options,
            -0.05,
            0.05,  # default low
        )  # default high
        return self.np_random.uniform(low=low, high=high, size=(4,))
