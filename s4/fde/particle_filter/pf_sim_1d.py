# Particle filter simulation class file

# Imports
import numpy as np
import matplotlib.pyplot as plt
import cv2


class ParticleFilter1D():
    """
    Particle filter class for 1D UAV localization along airport runways
    Inputs: airstrip, window length L, number of particles, process noise, random num generator (if applicable)
    """
    def __init__(self, strip, L, num_particles, sigma_s, random_seed = 17, rng=None, heading=1):
        self.strip = strip # Runway strip
        self.L = L
        self.N = num_particles
        self.sigma_s = sigma_s              # Process noise
        self.heading = heading              # +1 moving toward larger s, -1 toward smaller s (known from INS)
        W = strip.shape[1]
        # Valid UAV positions so the forward window [s, s+L] or [s-L, s] stays on the strip
        self.s_min, self.s_max = (0, W - L) if heading > 0 else (L, W)
        self.random_seed = random_seed
        self.rng = rng if rng is not None else np.random.default_rng(self.random_seed)
        self.particles = None
        self.weights = None
        

    def init_uniform(self):
        """
        Initiate uniform particle distribution over valid track positions 
        """
        self.particles = self.rng.uniform(self.s_min, self.s_max, self.N)
        self.weights = np.full(self.N, 1.0/self.N) # Equally weighted

    def predict(self, delta_s):
        """
        Predicting the movement of each particle with motion and process noise
        NOTE: constant velocity motion, also clipping to valid track 
        Inputs: change in distance (gather from motion model, IMU, etc...), timestep
        """
        noise = self.rng.normal(0, self.sigma_s, self.N)
        self.particles += delta_s + noise
        out = (self.particles < self.s_min) | (self.particles > self.s_max)
        self.weights[out] = 0.0
        self.particles = np.clip(self.particles, self.s_min, self.s_max)


    def update(self, z, sigma_z):
        """
        Reweight particles by how well the captured window matches the particles window
        Score: MSE mean-squared error of pixel differences 
        Likelihood: exp(-MSE / (2 sigma_z^2))
        Inputs: captured window z, likelihood std (gray levels)
        NOTE: to be switched with proper update fcn
        """
        # Steps 1-2: cut each particle's window and score against z
        mse = np.array([np.mean((get_window(self.strip, p, self.L, self.heading) - z)**2)
                        for p in self.particles])
        # Step 3: log-likelihood, shifted so the best particle is 0 (avoids underflow)
        log_lik = -mse / (2 * sigma_z**2)
        log_lik -= log_lik.max()
        # Steps 4-5: Bayes update and normalize
        self.weights *= np.exp(log_lik)
        self.weights /= self.weights.sum()


    def update_masked(self, z, mask, sigma_z):
        """
        Reweight particles by normalized pixel MSE over valid pixels only
        Score: z and each particle window normalized to zero mean, unit std over mask, then mean squared difference
        Likelihood: exp(-MSE / (2 sigma_z^2))
        Inputs: captured window z (H, L), valid-pixel mask (H, L) bool, likelihood std sigma_z (normalized MSE scale, 0-4)
        """
        # Steps 1-2: normalize z over valid pixels, cut each particle's window and score over the same pixels
        zv = z[mask].astype(np.float32)
        zv = (zv - zv.mean()) / (zv.std() + 1e-6)
        mse = np.empty(self.N)
        for i, p in enumerate(self.particles):
            wv = get_window(self.strip, p, self.L, self.heading)[mask].astype(np.float32)
            wv = (wv - wv.mean()) / (wv.std() + 1e-6)
            mse[i] = np.mean((zv - wv)**2)
        # Step 3: log-likelihood, shifted so the best particle is 0 (avoids underflow)
        log_lik = -mse / (2 * sigma_z**2)
        log_lik -= log_lik.max()
        # Steps 4-5: Bayes update and normalize
        self.weights *= np.exp(log_lik)
        self.weights /= self.weights.sum()


    def update_st(self, z_J, J_strip, sigma_z):
        """
        Reweight particles by structure tensor similarity between captured and particle windows
        Score: NCC between flattened (3, H, L) structure tensor windows
        Likelihood: exp(-(1 - NCC) / (2 sigma_z^2))
        Inputs: captured window structure tensor z_J (3, H, L), strip structure tensor J_strip (3, H, W),
        likelihood std sigma_z (on the 1 - NCC scale)
        NOTE: per-pixel J (no cell pooling), per-pair NCC (no dataset centering)
        """
        # Steps 1-2: cut each particle's J window and score against z_J with NCC
        z = z_J.ravel() - z_J.mean()
        z /= np.linalg.norm(z) + 1e-12
        ncc = np.empty(self.N)
        for i, p in enumerate(self.particles):
            w = get_window(J_strip, p, self.L, self.heading).ravel()
            w = w - w.mean()
            ncc[i] = z @ w / (np.linalg.norm(w) + 1e-12)
        # Step 3: log-likelihood, shifted so the best particle is 0 (avoids underflow)
        log_lik = -(1 - ncc) / (2 * sigma_z**2)
        log_lik -= log_lik.max()
        # Steps 4-5: Bayes update and normalize
        self.weights *= np.exp(log_lik)
        self.weights /= self.weights.sum()


    def n_eff(self):
        """
        Effective sample size: N if weights are uniform, 1 if one particle holds all weight
        Determines if resample is necessary (N_eff < N/2)
        """
        return 1.0 / np.sum(self.weights**2)

    def resample(self):
        """
        Systematic particle resampling: N evenly spaced points with random offset over cumm weights
        High-weight particles copied, low-weight ones dropped. Weights reset to 1/N 
        """
        points = (self.rng.random() + np.arange(self.N)) / self.N
        cum_w = np.cumsum(self.weights)
        cum_w[-1] = 1.0
        idx = np.searchsorted(cum_w, points)
        self.particles = self.particles[idx]
        self.weights = np.full(self.N, 1.0 / self.N)


    def kde(self, h, ds=1.0):
        """
        Smoothed posterior density: sum of Gaussian bumps (width h) centered on each particle, scaled by its weight
        p(s) = sum_i w_i N(s; s_i, h^2), evaluated on a grid over [s_min, s_max] with spacing ds
        Inputs: bandwidth h (px), grid spacing ds (px)
        Returns: grid s, density p(s)
        """
        s = np.arange(self.s_min, self.s_max + ds, ds)
        bumps = np.exp(-0.5 * ((s[:, None] - self.particles[None, :]) / h)**2) / (h * np.sqrt(2 * np.pi))
        return s, bumps @ self.weights

    def map_estimate(self, h, ds=1.0):
        """
        MAP estimate: position of the tallest peak of the smoothed density (kde)
        Inputs: bandwidth h (px), grid spacing ds (px)
        """
        s, p = self.kde(h, ds)
        return s[np.argmax(p)]









# SIMULATION FUNCTIONS
"""
Functions to be used for the simulation 
NOT fed into the particle filter (except get window fcn).
This way, the filter is unaware of actual state
Functions: true_path, capture
"""


def true_path(s0, v, dt, K):
    """
    True along track UAV position at each step, constant velocity
    Input: initial position (in px), velocity (px/s), time step dt (s), 
    number of steps in FULL traject K
    Output: s_true (K,), in px
    """
    return s0 + v*dt * np.arange(K)


def get_window(strip, s, L, heading=1):
    """
    Forward-looking window from UAV position s: [s, s+L] if heading +1, [s-L, s] if heading -1
    NOTE: no 180 deg rotation for heading -1 (capture and particle windows are cut the same way)
    Input: airstrip (H, W) or stacked maps (C, H, W), position s (px), window length L (px), heading (+1 / -1)
    Output: window (..., strip height, L)
    """
    s = int(round(s))
    w_0, w_1 = (s, s + L) if heading > 0 else (s - L, s)
    if w_0 < 0 or w_1 > strip.shape[-1]:
        raise ValueError(f"s={s} window [{w_0}, {w_1}] outside strip [0, {strip.shape[-1]}]")
    return strip[..., w_0:w_1]

def masked_score_curve(strip, z, mask, L, heading=1):
    """
    Normalized masked MSE between z and the strip window at every valid position s
    Input: strip (H, W), captured window z (H, L), valid-pixel mask (H, L) bool, window length L (px), heading (+1 / -1)
    Output: positions s (n_s,), normalized MSE (n_s,)
    """
    s_vals = np.arange(0, strip.shape[1] - L) if heading > 0 else np.arange(L, strip.shape[1])
    zv = z[mask].astype(np.float32)
    zv = (zv - zv.mean()) / (zv.std() + 1e-6)
    mse = np.empty(len(s_vals))
    for i, s in enumerate(s_vals):
        wv = get_window(strip, s, L, heading)[mask].astype(np.float32)
        wv = (wv - wv.mean()) / (wv.std() + 1e-6)
        mse[i] = np.mean((zv - wv)**2)
    return s_vals, mse

def capture(strip, s, L, heading=1, sigma_meas=0):
    """
    Capturing image view from a UAV position, image at along-track position
    Input: airstrip (x,y) pixel grid, position s (px), Length of window L (px),
    pixel noise std sigma_meas, rng for noise, heading (+1 / -1)
    Output: window (strip height, L)
    """
    window = get_window(strip, s, L, heading).astype(np.float32)
    rng = np.random.default_rng(17)
    if sigma_meas > 0:
        window += rng.normal(0, sigma_meas, window.shape)
    return window



def plot_curr_particles(strip, particles, s_true=None, L=None, s_hat=None, heading=1, particle_windows=False, z=None, p_near=None):
    """
    Plot and visualize current distribution of particles
    Estimate s_hat drawn as a dashed blue line on strip + histogram if given
    Windows drawn only if L is given: true window (green box) needs s_true, particle windows (red boxes) need particle_windows=True
    Captured window shown in an extra row if z is given
    Window of particle p_near (orange box + extra row) shown if p_near and L are given, same gray scale as z
    Input: rectified strip, particle positions, true position (optional), window length L (px),
    state estimate s_hat (optional), heading (+1 / -1), particle_windows flag, captured window z (strip height, L) (optional),
    particle position to inspect p_near (optional)
    """
    H = strip.shape[0]
    show_p = p_near is not None and L is not None
    n_rows = 2 + (z is not None) + show_p
    fig, axs = plt.subplots(n_rows, 1, figsize=(14, 3 * n_rows))
    axs[1].sharex(axs[0])
    axs[0].imshow(strip, cmap='gray', aspect='auto')
    axs[0].scatter(particles, np.full_like(particles, H // 2), s=4, c='r')
    if L is not None:
        if particle_windows:
            for p in particles:
                x0 = p if heading > 0 else p - L
                axs[0].add_patch(plt.Rectangle((x0, 0), L, H - 1, fill=False, ec='r', lw=0.5, alpha=0.3))
        if s_true is not None:
            x0 = s_true if heading > 0 else s_true - L
            axs[0].add_patch(plt.Rectangle((x0, 0), L, H - 1, fill=False, ec='g', lw=2))
        if show_p:
            x0 = p_near if heading > 0 else p_near - L
            axs[0].add_patch(plt.Rectangle((x0, 0), L, H - 1, fill=False, ec='orange', lw=2))
    axs[0].set_title("Particles on strip")
    axs[1].hist(particles, bins=100, range=(0, strip.shape[1]))
    axs[1].set_xlabel("s (px along track)")
    axs[1].set_ylabel("count")
    if s_true is not None:
        for ax in axs[:2]:
            ax.axvline(s_true, c='g', lw=2)
    if s_hat is not None:
        for ax in axs[:2]:
            ax.axvline(s_hat, c='b', ls='--', lw=2)
    vmin, vmax = (z.min(), z.max()) if z is not None else (None, None)
    if z is not None:
        axs[2].imshow(z, cmap='gray', aspect='equal', vmin=vmin, vmax=vmax)
        axs[2].set_title("Captured window")
        axs[2].set_xlabel("px within window")
    if show_p:
        w_p = get_window(strip, p_near, L, heading)
        title = f"Particle window, s={p_near:.0f}"
        if s_true is not None:
            title += f", Δ={p_near - s_true:+.0f} px"
        axs[-1].imshow(w_p, cmap='gray', aspect='equal', vmin=vmin, vmax=vmax)
        axs[-1].set_title(title)
        axs[-1].set_xlabel("px within window")
    plt.tight_layout()
    plt.show()


def plot_density(strip, pf, h, s_true=None, s_hat=None):
    """
    Plot particle weights (red stems) and smoothed density p(s) (black curve, right axis) under the strip
    Truth drawn as solid green line, estimate as dashed blue line if given
    Input: rectified strip, ParticleFilter1D object, bandwidth h (px), true position (optional), estimate s_hat (optional)
    """
    s, p = pf.kde(h)
    fig, axs = plt.subplots(2, 1, figsize=(14, 6), sharex=True)
    axs[0].imshow(strip, cmap='gray', aspect='auto')
    axs[0].set_title("Strip")
    axs[1].vlines(pf.particles, 0, pf.weights, colors='r', lw=0.8)
    axs[1].set_ylabel("particle weight", color='r')
    axs[1].set_xlabel("s (px along track)")
    ax_p = axs[1].twinx()
    ax_p.plot(s, p, c='k', lw=1.5)
    ax_p.set_ylim(bottom=0)
    ax_p.set_ylabel("density p(s)")
    axs[1].set_title(f"Particle weights and smoothed density (h={h} px)")
    for ax in axs:
        if s_true is not None:
            ax.axvline(s_true, c='g', lw=2)
        if s_hat is not None:
            ax.axvline(s_hat, c='b', ls='--', lw=2)
    plt.tight_layout()
    plt.show()


def st_preprocess(img, sigma=2, max_angle=60):
    """
    Structure tensor maps for the PF update: Gaussian-smoothed (integration scale sigma) outer product
    of the Sobel gradient, normalized by trace, orientation filtered
    Trace normalization: contrast-invariant, keeps orientation + coherence only
    Orientation filter: zeros pixels whose dominant gradient is more than max_angle deg from along-track
    Input: grayscale image (H, W), sigma (px), max_angle (deg)
    Output: (3, H, W) maps Jxx, Jyy, Jxy
    """
    img = img.astype(np.float32)
    gx = cv2.Sobel(img, cv2.CV_32F, 1, 0)
    gy = cv2.Sobel(img, cv2.CV_32F, 0, 1)
    J = np.stack([cv2.GaussianBlur(a, (0, 0), sigma) for a in (gx*gx, gy*gy, gx*gy)])
    J = J / (J[0] + J[1] + 1e-6)
    theta = 0.5 * np.arctan2(2*J[2], J[0] - J[1]) # Dominant gradient angle, 0 = along-track
    return J * (np.abs(theta) <= np.deg2rad(max_angle))







# Other utility fcns...

def plot_windows(strip, particles, L, s_true, heading=1):
    """
    Plot strip with each particle's window (red boxes) and the capture window at s_true (green box)
    Input: rectified strip (H, W), particle positions, window length L (px), true position s_true (px), heading (+1 / -1)
    """
    H = strip.shape[0]
    fig, ax = plt.subplots(figsize=(14, 3))
    ax.imshow(strip, cmap='gray')#, aspect='auto')
    for p in particles:
        x0 = p if heading > 0 else p - L
        ax.add_patch(plt.Rectangle((x0, 0), L, H - 1, fill=False, ec='r', lw=0.5, alpha=0.3))
    x0 = s_true if heading > 0 else s_true - L
    ax.add_patch(plt.Rectangle((x0, 0), L, H - 1, fill=False, ec='g', lw=2))
    ax.set_xlabel("s (px along track)")
    ax.set_title("Particle windows (red) and capture window (green)")
    plt.tight_layout()
    plt.show()


