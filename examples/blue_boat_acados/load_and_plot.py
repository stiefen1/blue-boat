import os
import numpy as np
import matplotlib.pyplot as plt
from python_vehicle_simulator.vehicles.otter import OtterThrusterParameters

actuator_params = OtterThrusterParameters()

# Expected contents per .npz file (created elsewhere):
# x: state trajectory (N+1, nx) with columns [north, east, psi, ...]
# u: control trajectory (N, nu)
# d: diagnosis signals (any shape)
# p: progression scalar over time (N+1,) or (N,)
# y: EKF or measurement logs (optional)
# ref: reference path waypoints (M, 2) assumed [east, north] shared among files

# Configure the set of result files to compare
files = [
    # 'sinus_fault_with_ekf.npz',
    # 'sinus_no_fault_with_ekf.npz',
    # 'sinus_fault_with_ekf_and_diagnosis.npz',
    # 'line_fault_with_ekf.npz',
    # 'line_no_fault_with_ekf.npz',
    # 'line_fault_with_ekf_and_diagnosis.npz',
    # 'zigzag_fault_with_ekf.npz',
    # 'zigzag_no_fault_with_ekf.npz',
    # 'zigzag_fault_with_ekf_and_diagnosis.npz',
    'small_sinus_2_m_per_s.npz'
]

fault_at_t = 50
dt = 0.1
fault_idx = int(round(fault_at_t / dt))

# --- Styling for compact, scientific-looking plots ---
plt.style.use('seaborn-v0_8-whitegrid')
plt.rcParams.update({
    'font.size': 10,
    'axes.titlesize': 11,
    'axes.labelsize': 10,
    'legend.fontsize': 9,
    'figure.dpi': 120,
    'savefig.dpi': 150,
    'grid.alpha': 0.3,
    'axes.facecolor': '#ffffff',
})

# Utility: pretty label from filename
def label_from_filename(fname: str) -> str:
    base = os.path.basename(fname)
    name, _ = os.path.splitext(base)
    return name.replace('_', ' ')

# Specific legend label overrides by basename
LABEL_OVERRIDES = {
    'sinus_no_fault_with_ekf.npz': 'no fault',
    'sinus_fault_with_ekf.npz': 'fault, no estimation',
    'sinus_fault_with_ekf_and_diagnosis.npz': 'fault, estimation',
    'zigzag_no_fault_with_ekf.npz': 'no fault',
    'zigzag_fault_with_ekf.npz': 'fault, no estimation',
    'zigzag_fault_with_ekf_and_diagnosis.npz': 'fault, estimation',
}

# Geometry helpers for polyline defined as [[east, north], ...]
def nearest_point_on_polyline(p_e: float, p_n: float, polyline: np.ndarray):
    """Return (east_ref, north_ref) of the closest point on polyline to (p_e, p_n)."""
    if polyline is None or polyline.shape[0] < 2:
        return np.nan, np.nan
    P0 = polyline[:-1, :]  # (M-1, 2)
    P1 = polyline[1:, :]   # (M-1, 2)
    v = P1 - P0            # (M-1, 2)
    w = np.array([p_e, p_n]) - P0  # (M-1, 2)
    v2 = np.sum(v * v, axis=1)
    v2 = np.where(v2 == 0.0, 1e-12, v2)
    t = (w[:, 0] * v[:, 0] + w[:, 1] * v[:, 1]) / v2
    t = np.clip(t, 0.0, 1.0)
    proj = P0 + (t[:, None] * v)
    diff = np.array([p_e, p_n]) - proj
    d2 = np.sum(diff * diff, axis=1)
    idx = int(np.argmin(d2))
    return float(proj[idx, 0]), float(proj[idx, 1])

# Load all runs, tolerate missing files/keys
runs = []
ref_path = None
for fname in files:
    try:
        data = np.load(fname)
    except FileNotFoundError:
        print(f"[warn] file not found, skipping: {fname}")
        continue
    except Exception as e:
        print(f"[warn] could not load {fname}: {e}")
        continue
    needed = ['x', 'ref']
    if not all(k in data for k in needed):
        print(f"[warn] missing keys in {fname}, need {needed}, has {list(data.keys())}")
        continue

    x = np.asarray(data['x'])
    u = np.asarray(data['u']) if 'u' in data else None
    d = np.asarray(data['d']) if 'd' in data else None
    p = np.asarray(data['p']) if 'p' in data else None
    y = np.asarray(data['y']) if 'y' in data else None
    ref = np.asarray(data['ref'])

    # Standardize ref path shape to (M, 2)
    if ref.ndim == 2 and ref.shape[0] == 2 and ref.shape[1] != 2:
        ref = ref.T  # (2, M) -> (M, 2)
    if ref.ndim != 2 or ref.shape[1] != 2:
        print(f"[warn] unexpected ref shape in {fname}: {ref.shape}, expecting (M,2)")
    if ref_path is None:
        ref_path = ref
    base = os.path.basename(fname)
    label = LABEL_OVERRIDES.get(base, label_from_filename(fname))
    runs.append({'file': fname, 'label': label, 'x': x, 'u': u, 'd': d, 'p': p, 'y': y})

if len(runs) == 0:
    raise SystemExit("No valid runs loaded. Check file paths and contents.")

# Axes mapping: states are [north, east, ...] — plot East on x-axis, North on y-axis
NORTH_IDX, EAST_IDX = 0, 1
# Assumed state ordering includes surge speed u at index 3: [n, e, psi, u, v, r, ...]
SURGE_IDX = 3
THR1_IDX, THR2_IDX = 6, 7

# Weighted IAE configuration: select state indices and their weights.
# Default: only position (north,east) with equal importance.
WEIGHTED_IAE_WEIGHTS = {
    NORTH_IDX: 1.0,
    EAST_IDX: 1.0,
    # Add more like: 2: 0.2 for psi, 3: 0.1 for u, etc.
}

# --- Figure 1: East-North trajectory vs shared reference path ---
fig1, ax1 = plt.subplots(figsize=(6.0, 5.0))

if ref_path is not None and ref_path.ndim == 2 and ref_path.shape[1] == 2:
    # Assume ref columns are [east, north]
    ax1.plot(ref_path[:, EAST_IDX], ref_path[:, NORTH_IDX], color='#444444', lw=1.8, ls='--', label='reference path')

for run in runs:
    x = run['x']
    if x.ndim < 2 or x.shape[1] < 2:
        print(f"[warn] skipping {run['file']} due to unexpected x shape: {x.shape}")
        continue
    east = x[:, EAST_IDX]
    north = x[:, NORTH_IDX]
    ax1.plot(east, north, lw=2.0, label=run['label'])
    ax1.set_xlim((-50, 50))
    ax1.set_ylim((0, 100))

# Mark fault position on path for each run
first_fault_marker = True
for run in runs:
    x = run['x']
    if x.ndim < 2 or x.shape[1] < 2:
        continue
    idx = min(max(fault_idx, 0), x.shape[0]-1)
    e_fault = x[idx, EAST_IDX]
    n_fault = x[idx, NORTH_IDX]
    lbl = f"fault position (t={fault_at_t:.1f}s)" if first_fault_marker else None
    ax1.scatter(e_fault, n_fault, s=36, c='#d62728', edgecolors='k', zorder=5, label=lbl)
    first_fault_marker = False

ax1.set_title('East–North Trajectory vs Reference')
ax1.set_xlabel('East [m]')
ax1.set_ylabel('North [m]')
ax1.set_aspect('equal', adjustable='box')
ax1.legend(loc='best', frameon=True, framealpha=0.9)

for spine in ax1.spines.values():
    spine.set_linewidth(0.6)

fig1.tight_layout()

# --- Figure 2: Progression over steps ---
fig2, ax2 = plt.subplots(figsize=(6.0, 3.6))

any_progression = False
for run in runs:
    p = run['p']
    if p is None:
        print(f"[warn] no progression 'p' in {run['file']}, skipping in progression plot")
        continue
    # Flatten to 1D for plotting; if 2D, prefer first column
    if p.ndim > 1:
        p_plot = p[:, 0]
    else:
        p_plot = p
    t = np.arange(p_plot.shape[0]) * dt
    ax2.plot(t, p_plot, lw=2.0, label=run['label'])
    any_progression = True

# Mark fault time on progression plot
if any_progression:
    ax2.axvline(fault_at_t, color='#d62728', lw=1.5, ls='--', label=f'fault at t={fault_at_t:.1f}s (idx={fault_idx})')

ax2.set_title('Progression Over Time')
ax2.set_xlabel('Time [s]')
ax2.set_ylabel('Progression [-]')
if any_progression:
    ax2.legend(loc='best', frameon=True, framealpha=0.9)
for spine in ax2.spines.values():
    spine.set_linewidth(0.6)
fig2.tight_layout()

# --- Figure 3: Surge speed over time ---
fig3, ax3 = plt.subplots(figsize=(6.0, 3.6))

any_surge = False
for run in runs:
    x = run['x']
    if x.ndim < 2 or x.shape[1] <= SURGE_IDX:
        print(f"[warn] no surge speed column at idx {SURGE_IDX} in {run['file']} (x shape {x.shape}); skipping")
        continue
    u_surge = x[:, SURGE_IDX]
    t = np.arange(u_surge.shape[0]) * dt
    ax3.plot(t, u_surge, lw=2.0, label=run['label'])
    any_surge = True

if any_surge:
    ax3.axvline(fault_at_t, color='#d62728', lw=1.5, ls='--', label=f'fault at t={fault_at_t:.1f}s')
ax3.set_title('Surge Speed Over Time')
ax3.set_xlabel('Time [s]')
ax3.set_ylabel('Surge speed u [m/s]')
if any_surge:
    ax3.legend(loc='best', frameon=True, framealpha=0.9)
for spine in ax3.spines.values():
    spine.set_linewidth(0.6)
fig3.tight_layout()

# --- Figure 4: Weighted Cumulative Integral Absolute Error (IAE) ---
fig4, ax4 = plt.subplots(figsize=(6.0, 3.6))

any_iae = False
for run in runs:
    x = run['x']
    if x.ndim < 2 or x.shape[1] < 2 or ref_path is None or ref_path.shape[0] < 2:
        print(f"[warn] cannot compute weighted IAE for {run['file']} (x shape {x.shape}, ref {None if ref_path is None else ref_path.shape})")
        continue
    # Build reference polyline in [east, north] to match helper
    poly_en = ref_path[:, [EAST_IDX, NORTH_IDX]]

    # Precompute per-step weighted absolute error
    T = x.shape[0]
    err = np.zeros(T)
    for k in range(T):
        north_k = x[k, NORTH_IDX]
        east_k = x[k, EAST_IDX]
        e_ref, n_ref = nearest_point_on_polyline(east_k, north_k, poly_en)
        step_err = 0.0
        for idx, w in WEIGHTED_IAE_WEIGHTS.items():
            if idx >= x.shape[1] or w == 0.0:
                continue
            if idx == NORTH_IDX:
                ref_val = n_ref
            elif idx == EAST_IDX:
                ref_val = e_ref
            else:
                # No explicit reference available for other states; assume 0.
                ref_val = 0.0
            step_err += w * abs(x[k, idx] - ref_val)
        err[k] = step_err

    iae = np.cumsum(err) * dt
    t = np.arange(T) * dt
    ax4.plot(t, iae, lw=2.0, label=run['label'])
    print(f"[info] weighted IAE (final) for {run['file']}: {iae[-1]:.3f}")
    any_iae = True

if any_iae:
    ax4.axvline(fault_at_t, color='#d62728', lw=1.5, ls='--', label=f'fault at t={fault_at_t:.1f}s')
ax4.set_title('Weighted Cumulative IAE vs Time')
ax4.set_xlabel('Time [s]')
ax4.set_ylabel('Weighted IAE [units·s]')
if any_iae:
    ax4.legend(loc='best', frameon=True, framealpha=0.9)
for spine in ax4.spines.values():
    spine.set_linewidth(0.6)
fig4.tight_layout()

# --- Figure 5: Thruster speeds (indices 6 & 7) over time ---
fig5, ax5 = plt.subplots(figsize=(6.0, 3.6))

any_thr = False
thr_t_end = 0.0
for run in runs:
    x = run['x']
    if x.ndim < 2 or x.shape[1] <= THR2_IDX:
        print(f"[warn] missing thruster speed columns at idx {THR1_IDX},{THR2_IDX} in {run['file']} (x shape {x.shape}); skipping")
        continue
    n1 = x[:, THR1_IDX]
    n2 = x[:, THR2_IDX]
    t = np.arange(x.shape[0]) * dt
    ax5.plot(t, n1, lw=2.0, ls='-', label=f"Propeller 1")
    ax5.plot(t, n2, lw=2.0, ls='-', label=f"Propeller 2")
    any_thr = True
    if t.size:
        thr_t_end = max(thr_t_end, float(t[-1]))

# Overlay actuator constraints if available
try:
    n_min = -131 # getattr(actuator_params, 'n_min', None)
    n_max = 134 # getattr(actuator_params, 'n_max', None)
except Exception:
    n_min = n_max = None
if any_thr:
    if n_min is not None:
        ax5.hlines(n_min, xmin=0.0, xmax=thr_t_end, colors='#888888', linestyles=':', linewidth=1.5, label='n_min')
    else:
        print('[info] thruster n_min not provided; skipping constraint line')
    if n_max is not None:
        ax5.hlines(n_max, xmin=0.0, xmax=thr_t_end, colors='#555555', linestyles=':', linewidth=1.5, label='n_max')
    else:
        print('[info] thruster n_max not provided; skipping constraint line')

ax5.set_title('Thruster Speeds Over Time')
ax5.set_xlabel('Time [s]')
ax5.set_ylabel('Thruster speed n [RPM]')
if any_thr:
    ax5.legend(loc='best', frameon=True, framealpha=0.9)
for spine in ax5.spines.values():
    spine.set_linewidth(0.6)
fig5.tight_layout()

# Save figures (optional) and show
out1, out2, out3, out4, out5 = 'fig_en_trajectory.png', 'fig_progression.png', 'fig_surge.png', 'fig_iae_weighted.png', 'fig_thrusters.png'
try:
    fig1.savefig(out1, bbox_inches='tight')
    fig2.savefig(out2, bbox_inches='tight')
    fig3.savefig(out3, bbox_inches='tight')
    fig4.savefig(out4, bbox_inches='tight')
    fig5.savefig(out5, bbox_inches='tight')
    print(f"Saved figures to: {out1}, {out2}, {out3}, {out4}, {out5}")
except Exception as e:
    print(f"[warn] could not save figures: {e}")

plt.show()
