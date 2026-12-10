"""Real-time reduced-order physics of the FFF strip (no ROS; numpy only).

  hot end : melt_exit_temperature()  plug flow through a heated zone, wall at the set point
            nozzle_pressure()        Cross-WLF melt through bore, 118 deg cone and capillary
  strip   : Strip                    one lumped node per deposited segment: air convection
            (fan), radiation, conduction to the bed, the strand below and the line beside
            it in the same layer (reheating), glass transition, Nakamura crystallization and
            reptation weld healing of both bonds.
  rod     : Rod                      one free-standing strand with conduction along it and its
            own surroundings per segment (strand lab: movable heat source and cooling jet).

Temperatures in degC, everything else SI. The material and hot-end numbers below are
ILLUSTRATIVE PLA-like / E3D-V6-like values, not a fitted grade: replace them with your
grade's Cross-WLF (Moldflow) and DSC data. bed_contact is fitted to a measured single PLA
filament (data/, ./run.sh calibrate); strand_contact and side_contact are still to calibrate.
"""
import math

import numpy as np

PLA = {
    'density': 1240.0, 'specific_heat': 1800.0, 'conductivity': 0.15,  # kg/m3, J/(kg K), W/(m K)
    'glass_transition': 60.0, 'melting_point': 155.0, 'emissivity': 0.9,   # degC, degC, -
    # Cross-WLF: eta0 = D1 exp(-A1 (T - D2) / (A2 + T - D2)),
    #            eta  = eta0 / (1 + (eta0 * shear_rate / tau*)^(1 - n))
    'cross_n': 0.3, 'cross_tau': 5.0e4,                                # -, Pa
    'wlf_d1': 1.2e13, 'wlf_d2': 55.0, 'wlf_a1': 30.0, 'wlf_a2': 51.6,  # Pa s, degC, -, K
    # Nakamura: X = X_max (1 - exp(-(int K dt)^n)), K(T) Gaussian (Ziabicki) around T_peak.
    'cryst_rate': 0.02, 'cryst_t_peak': 105.0, 'cryst_width': 30.0,   # 1/s, degC, degC (FWHM)
    'cryst_n': 3.0, 'cryst_max': 0.4,
    # Weld healing D = min(1, (int dt / t_rep(T_interface))^(1/4)) above Tg,
    # t_rep shifted with temperature like eta0 (WLF).
    'reptation_time': 0.01, 'reptation_t_ref': 210.0,                 # s at degC
}
HOTEND = {
    'melt_zone_length': 0.012,   # heated length the filament melts in [m]
    'nusselt': 5.78,             # fully developed plug flow, constant wall temperature
    'bore_diameter': 0.002, 'bore_length': 0.010, 'capillary_length': 0.0006,   # m
    'cone_angle': 118.0,         # included angle of the nozzle cone [deg]
    'bed_contact': 0.11,         # scales bed conductance 2 k w / h; fitted to Vanaei 2021
    'strand_contact': 1.0,       # scales strand-strand conductance k w / h
    'side_contact': 1.0,         # scales side-by-side conductance k h / w (same layer)
}
BED, AIR = -1, -2                # Strip.below for segments on the bed / over nothing
SIGMA = 5.670e-8                 # Stefan-Boltzmann [W/(m2 K4)]


def crystallization_rate(t, m=PLA):
    """Nakamura K(T) [1/s]: Gaussian (Ziabicki) around cryst_t_peak."""
    return m['cryst_rate'] * np.exp(-4 * math.log(2) * ((t - m['cryst_t_peak']) / m['cryst_width']) ** 2)


def crystallinity(theta, m=PLA):
    """Crystalline fraction from the Nakamura integral theta = int K dt."""
    return m['cryst_max'] * (1 - np.exp(-theta ** m['cryst_n']))


def zero_shear_viscosity(t, m=PLA):
    dt = np.maximum(np.asarray(t, float) - m['wlf_d2'], 0.0)    # WLF only holds above D2
    return m['wlf_d1'] * np.exp(-m['wlf_a1'] * dt / (m['wlf_a2'] + dt))


def viscosity(t, shear_rate, m=PLA):
    eta0 = zero_shear_viscosity(t, m)
    return eta0 / (1.0 + (eta0 * shear_rate / m['cross_tau']) ** (1.0 - m['cross_n']))


def melt_exit_temperature(q, t_heater, t_in, filament_d, m=PLA, he=HOTEND):
    """Mean melt temperature [degC] leaving the hot end at flow q [m3/s]. High flow leaves
    less residence time: the classic volumetric flow limit of a hot end."""
    if q <= 0.0:
        return t_heater
    h = he['nusselt'] * m['conductivity'] / filament_d
    ntu = h * math.pi * filament_d * he['melt_zone_length'] / (m['density'] * m['specific_heat'] * q)
    return t_heater - (t_heater - t_in) * math.exp(-ntu)


def nozzle_pressure(q, t, nozzle_d, m=PLA, he=HOTEND, n=50):
    """Pressure drop [Pa] at flow q [m3/s] and melt temperature t, local Poiseuille with the
    viscosity at the apparent wall shear rate 4q/(pi r^3).
    isothermal at the exit temperature, no Rabinowitsch correction."""
    if q <= 0.0:
        return 0.0
    rb, rn = he['bore_diameter'] / 2, nozzle_d / 2
    cone = (rb - rn) / math.tan(math.radians(he['cone_angle'] / 2))
    total = 0.0
    for length, r0, r1 in ((he['bore_length'], rb, rb), (cone, rb, rn),
                           (he['capillary_length'], rn, rn)):
        r = r0 + (r1 - r0) * (np.arange(n) + 0.5) / n
        eta = viscosity(t, 4 * q / (math.pi * r ** 3), m)
        total += float(np.sum(8 * eta * q / (math.pi * r ** 4))) * length / n
    return total


class Strip:
    """Deposited strip, one lumped thermal node per segment (rectangular w x h section)."""

    CELL = 1e-3      # neighbour-search grid in x, y [m]
    ZBIN = 0.05e-3   # ... and in z [m]

    def __init__(self, m=PLA, he=HOTEND):
        self.m, self.he, self.n = m, he, 0
        self.mid = np.zeros((1024, 3))
        self.half = np.zeros((1024, 2))               # half of each segment's xy vector
        self.w, self.h, self.T = np.zeros(1024), np.zeros(1024), np.zeros(1024)
        self.below = np.full(1024, AIR)               # BED, AIR or index of the strand below
        self.side = np.full(1024, AIR)                # AIR or index of the older line beside
        self.covered = np.zeros(1024, bool)           # a strand lies on top
        self.theta = np.zeros(1024)                   # Nakamura integral of K(T) dt
        self.psi = np.zeros(1024)                     # healing integral of dt / t_rep
        self.psi_side = np.zeros(1024)                # ... of the bond to self.side
        self.grid = {}

    def add(self, a, b, w, h, t0):
        """New segment a -> b [m] of width w, layer height h, laid at t0. Returns its index."""
        if self.n == len(self.T):
            for name in ('mid', 'half', 'w', 'h', 'T', 'below', 'side', 'covered', 'theta',
                         'psi', 'psi_side'):
                arr = getattr(self, name)
                fill = AIR if name in ('below', 'side') else 0
                setattr(self, name, np.concatenate([arr, np.full_like(arr, fill)]))
        i, mid = self.n, (np.asarray(a) + np.asarray(b)) / 2
        u = np.asarray(b[:2], float) - np.asarray(a[:2], float)
        length = float(np.hypot(*u))
        u = u / length if length > 0 else u
        below, best = (BED if mid[2] < 1.5 * h else AIR), 0.75 * w
        side, best_side = AIR, math.inf
        ix, iy = (mid[:2] // self.CELL).astype(int)
        span = int(math.ceil(0.5 * h / self.ZBIN))
        for z_ref in (mid[2] - h, mid[2]):              # the layer below, then this layer
            zt = round(z_ref / self.ZBIN)
            for key in ((ix + dx, iy + dy, zt + dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                        for dz in range(-span, span + 1)):
                for j in self.grid.get(key, ()):
                    if abs(self.mid[j, 2] - z_ref) >= 0.5 * h:
                        continue
                    d = self.mid[j, :2] - mid[:2]
                    if z_ref < mid[2]:
                        # distance to segment j itself: crossing lines rarely share midpoints
                        hv = self.half[j]
                        hh = float(hv @ hv)
                        f = min(1.0, max(-1.0, float(-d @ hv) / hh)) if hh > 0 else 0.0
                        dist = math.hypot(*(-d - f * hv))
                        if dist < best:
                            best, below = dist, j
                        continue
                    # beside: parallel, off this segment's axis by about a line width and
                    # alongside it, and not the segment this bead just came from
                    hj = self.half[j]
                    if (abs(float(hj @ u)) < 0.85 * math.hypot(*hj)
                            or math.hypot(*(d + hj + u * length / 2)) < 0.1 * w):
                        continue
                    across, along = abs(d[0] * u[1] - d[1] * u[0]), abs(d[0] * u[0] + d[1] * u[1])
                    if (0.3 * w < across < min(best_side, 0.6 * (w + self.w[j]))
                            and along < max(length, w)):
                        best_side, side = across, j
        if below >= 0:
            self.covered[below] = True
        self.grid.setdefault((ix, iy, round(mid[2] / self.ZBIN)), []).append(i)
        self.mid[i], self.w[i], self.h[i], self.T[i], self.below[i] = mid, w, h, t0, below
        self.side[i], self.half[i] = side, u * length / 2
        self.n += 1
        return i

    def step(self, dt, t_amb, t_bed, h_air):
        """Advance all segments by dt [s]. h_air: convection coefficient [W/(m2 K)]."""
        n, m = self.n, self.m
        if n == 0 or dt <= 0.0:
            return
        T, w, h, below, side = self.T[:n], self.w[:n], self.h[:n], self.below[:n], self.side[:n]
        k = m['conductivity']
        cap = m['density'] * m['specific_heat'] * w * h                # J/(m K)
        js = np.nonzero(side >= 0)[0]                                   # segments with a line beside
        touching = np.minimum(2, (side >= 0) + np.bincount(side[js], minlength=n))
        p_air = h * (2 - touching) + w * ~self.covered[:n] + w * (below == AIR)   # exposed
        g_bed = np.where(below == BED, self.he['bed_contact'] * 2 * k * w / h, 0.0)
        # bonded pairs (j, i): on the strand below, then beside a line of the same layer
        jb = np.nonzero(below >= 0)[0]
        j, i = np.concatenate([jb, js]), np.concatenate([below[jb], side[js]])
        g_con = np.concatenate([self.he['strand_contact'] * k * w[jb] / h[jb],
                                self.he['side_contact'] * k * h[js] / w[js]])
        psi = np.concatenate([self.psi[:n], self.psi_side[:n]])        # healing per pair kind
        pair = np.concatenate([jb, js + n])
        eps = m['emissivity'] * SIGMA
        tk_amb = t_amb + 273.15
        g_air = h_air * p_air

        def balance():
            """Total conductance g and source g * T_equilibrium of each node [W/(m K), W/m]."""
            tk = T + 273.15
            g_rad = eps * p_air * (tk ** 2 + tk_amb ** 2) * (tk + tk_amb)
            g = g_air + g_rad + g_bed
            src = (g_air + g_rad) * t_amb + g_bed * t_bed
            g[j] += g_con
            src[j] += g_con * T[i]
            np.add.at(g, i, g_con)
            np.add.at(src, i, g_con * T[j])
            return g, src

        g, src = balance()
        sub = int(math.ceil(dt / (0.5 * float(np.min(cap / g)))))   # half the shortest tau
        ds = dt / sub
        for step in range(sub):
            # Each node relaxes exactly towards the equilibrium set by its fixed-temperature
            # sinks and its neighbours' current temperatures (exponential Euler).
            if step:
                g, src = balance()
            t_eq = src / g
            T[:] = t_eq + (T - t_eq) * np.exp(-g * ds / cap)
            self.theta[:n] += crystallization_rate(T, m) * ds
            t_int = 0.5 * (T[j] + T[i])
            soft = t_int > m['glass_transition']
            t_rep = m['reptation_time'] * (zero_shear_viscosity(t_int[soft], m)
                                           / zero_shear_viscosity(m['reptation_t_ref'], m))
            psi[pair[soft]] += ds / t_rep                 # each pair once
        self.psi[:n], self.psi_side[:n] = psi[:n], psi[n:]

    def crystallinity(self):
        return crystallinity(self.theta[:self.n], self.m)

    def weld(self):
        """Healing degree 0..1 of each segment's bond to the strand below (NaN if none)."""
        return np.where(self.below[:self.n] >= 0, np.minimum(1.0, self.psi[:self.n] ** 0.25), np.nan)

    def weld_side(self):
        """Healing degree 0..1 of each segment's bond to the line beside it (NaN if none)."""
        return np.where(self.side[:self.n] >= 0, np.minimum(1.0, self.psi_side[:self.n] ** 0.25),
                        np.nan)


def strand_on_bed(ages, t0, t_bed, t_amb, w, h, h_air, m=PLA, he=HOTEND):
    """Temperature [degC] at the given ages [s, ascending] of one segment w x h [m] laid on
    the bed at t0: the real-time model of a single strand, as measured or in the CFD."""
    s = Strip(m, he)
    s.add([0.0, 0.0, h], [1e-3, 0.0, h], w, h, t0)
    out, now = [], 0.0
    for age in ages:
        s.step(age - now, t_amb, t_bed, h_air)
        out.append(s.T[0])
        now = age
    return np.array(out)


class Rod:
    """Free-standing round strand of equal segments along its axis, one lumped node each, with
    conduction between neighbours (ends adiabatic). Each segment sees its own surroundings:
    a convection coefficient h_ext [W/(m2 K)] towards gas at t_ext, plus radiation to t_amb.
    Crystals melt again above the melting point."""

    def __init__(self, n, length, diameter, t0, m=PLA):
        self.m, self.d, self.dz = m, diameter, length / n
        self.T, self.theta = np.full(n, float(t0)), np.zeros(n)

    def step(self, dt, h_ext, t_ext, t_amb):
        m, T, d = self.m, self.T, self.d
        cap = m['density'] * m['specific_heat'] * math.pi * d * d / 4      # J/(m K)
        g_ax = m['conductivity'] * math.pi * d * d / 4 / self.dz ** 2      # W/(m K) per neighbour
        g_conv = np.asarray(h_ext, float) * math.pi * d
        eps, tk_amb = m['emissivity'] * SIGMA * math.pi * d, t_amb + 273.15

        def balance():
            tk = T + 273.15
            g_rad = eps * (tk ** 2 + tk_amb ** 2) * (tk + tk_amb)
            g, src = g_conv + g_rad, g_conv * t_ext + g_rad * t_amb
            g[1:] += g_ax
            src[1:] += g_ax * T[:-1]
            g[:-1] += g_ax
            src[:-1] += g_ax * T[1:]
            return g, src

        g, src = balance()
        sub = max(1, math.ceil(dt * float(g.max()) / (0.5 * cap)))       # half the shortest tau
        ds = dt / sub
        for step in range(sub):
            if step:
                g, src = balance()
            t_eq = np.divide(src, g, out=T.copy(), where=g > 0)
            T[:] = t_eq + (T - t_eq) * np.exp(-g * ds / cap)
            self.theta += crystallization_rate(T, m) * ds
            self.theta[T > m['melting_point']] = 0.0

    def crystallinity(self):
        return crystallinity(self.theta, self.m)

    def state(self):
        """0 glassy (below Tg), 1 rubbery (Tg..melting point), 2 liquid, per segment."""
        return np.digitize(self.T, [self.m['glass_transition'], self.m['melting_point']])
