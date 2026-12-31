"""Build-time acados OCP definition. Planning, sensing and plant simulation run in C++."""

import json
import os
import tempfile
from pathlib import Path
from types import SimpleNamespace
import comfort
import numpy as np
import casadi as ca
from acados_template import AcadosOcp, AcadosOcpSolver

cfg = json.loads(Path(__file__).with_name("settings.json").read_text())
c = SimpleNamespace(**cfg)
assert 0 < c.S_delta < c.S_force and c.N >= 2


# C++ and the code generator read one set of constants.
def header(params, namespace, h):
    print("namespace " + namespace + " {", file=h)
    for key, value in params.items():
        if isinstance(value, list):
            print(
                f"inline constexpr std::array<double,{len(value)}> {key} = {{{', '.join(map(str, value))}}};",
                file=h,
            )
        else:
            print(f"inline constexpr auto {key} = {value};", file=h)
    print("}", file=h)


with open("settings.hpp", "w") as h:
    print("#pragma once\n#include <array>", file=h)
    header(cfg, "cfg", h)
    header(comfort.params, "guide::comfort::param", h)

ocp = AcadosOcp()
m, b, opt = ocp.model, ocp.constraints, ocp.solver_options
m.name = "leash"
# q of Eq. 1 plus a time-dilation state. Its initial value is optimized.
m.x = ca.SX.sym("x", 6)
m.xdot = ca.SX.sym("xdot", 6)
m.u = ca.SX.sym("u", 4)  # Fourth variable is F in 100 N units.
m.p = ca.SX.sym("p", 7 + 5 * c.features)
ocp.parameter_values = np.zeros(m.p.size1())
x, y, theta, phi, length, dt = ca.vertsplit(m.x)
vx, vy, omega, f = ca.vertsplit(m.u)
s, endpoint = ca.vertsplit(m.p[:2])
goal = m.p[2:7]
ax, ay, aw, ap = c.alpha
C, S = ca.cos, ca.sin
# Signed radial and transverse velocity in the leash frame.
radial = vx * C(phi) - vy * S(phi)
cross = vx * S(phi) + vy * C(phi)
wx = C(theta) * vx - S(theta) * vy
wy = S(theta) * vx + C(theta) * vy
yaw = (1 + s * (aw - 1)) * omega
# Differentiate h = r - l e(theta - phi). With slack, h is fixed.
phi_dot = yaw - s * ap * cross / c.leash - (1 - s) * cross / length
rhs = ca.vertcat(
    (1 + s * (ax - 1)) * wx,
    (1 + s * (ay - 1)) * wy,
    yaw,
    phi_dot,
    (1 - s) * radial,
    0,
)
m.f_impl_expr = m.xdot - dt * rhs

# Eq. 10. Sum of signed differences = F_N - F_0. Use F_N = F_{N-1}
# (held last input). endpoint = -1 at 0, +1 at N-1 and 0 elsewhere.
ocp.cost.cost_type = ocp.cost.cost_type_e = "EXTERNAL"
m.cost_expr_ext_cost = (
    ca.dot(ca.DM(c.Q_u), m.u[:3] ** 2)
    + (c.S_force + c.S_delta * endpoint) * 100 * f
    + c.S_length * (c.leash - length)
    + c.S_time * dt
)
m.cost_expr_ext_cost_e = ca.dot(ca.DM(c.Q_target), (m.x[:5] - goal) ** 2)


# Eqs. 12-13. Features are disks or closed axis-aligned segments. The latter
# constrain every point along a LiDAR return run via its nearest point.
def gaps(state):
    x, y, theta, phi, length, _ = ca.vertsplit(state)
    hx, hy = x - length * C(theta - phi), y - length * S(theta - phi)
    clearances = []
    for i in range(c.features):
        cx, cy, rx, ry, r = ca.vertsplit(m.p[7 + i * 5 : 12 + i * 5])
        for px, py, body in [(x, y, c.robot_radius), (hx, hy, c.human_radius)]:
            dx = ca.fmax(ca.fabs(px - cx) - rx, 0)
            dy = ca.fmax(ca.fabs(py - cy) - ry, 0)
            clearances.append(
                dx * dx + dy * dy - (r + body + c.margin + c.mesh_buffer) ** 2
            )
    return ca.vertcat(*clearances)


# Enforce the two body clearances at knots and at a held-input RK4 midpoint.
step = dt / 2
k1 = rhs
k2 = ca.substitute(rhs, m.x, m.x + step * k1 / 2)
k3 = ca.substitute(rhs, m.x, m.x + step * k2 / 2)
k4 = ca.substitute(rhs, m.x, m.x + step * k3)
mid = m.x + step * (k1 + 2 * k2 + 2 * k3 + k4) / 6
nodes, interior = gaps(m.x), gaps(mid)
# Eqs. 5, 9e-g, 11. C++ applies mode-specific bounds on F and l.
mean = c.beta[0] * radial + c.beta[1]
m.con_h_expr_e = nodes
m.con_h_expr_0 = ca.vertcat(interior, f - mean / 100, s * radial + (1 - s))
m.con_h_expr = ca.vertcat(nodes, m.con_h_expr_0)
b.lh_e = np.zeros(nodes.size1())
b.uh_e = np.full(nodes.size1(), 1e4)
b.lh_0 = np.r_[b.lh_e, -c.sigma / 100, 0.]
b.uh_0 = np.r_[b.uh_e, c.sigma / 100, 2.]
b.lh = np.r_[b.lh_e, b.lh_0]
b.uh = np.r_[b.uh_e, b.uh_0]
b.idxbx_0 = np.arange(6)
b.lbx_0 = np.r_[0.0, 0.0, 0.0, 0.0, c.leash, c.min_dt]
b.ubx_0 = np.r_[0.0, 0.0, 0.0, 0.0, c.leash, c.max_dt]
b.idxbx = b.idxbx_e = np.array([3, 4])
b.lbx = b.lbx_e = np.array([-c.max_phi, c.min_length])
b.ubx = b.ubx_e = np.array([c.max_phi, c.leash])
b.idxbu = np.arange(4)
b.lbu = np.r_[-np.array(c.control_limit), 0.0]
b.ubu = np.r_[c.control_limit, c.max_force / 100]

opt.N_horizon = c.N
opt.tf = float(c.N)  # each normalized interval has length 1
opt.integrator_type = "IRK"
opt.collocation_type = "GAUSS_LEGENDRE"
opt.sim_method_num_stages = 3
opt.sim_method_num_steps = 1
opt.sim_method_newton_iter = 5
opt.nlp_solver_type = "SQP"
opt.qp_solver = "FULL_CONDENSING_HPIPM"
opt.hessian_approx = "EXACT"
opt.regularize_method = "PROJECT"
opt.levenberg_marquardt = 0.04
opt.globalization = "MERIT_BACKTRACKING"
opt.nlp_solver_max_iter = 40
opt.qp_solver_iter_max = 80
opt.tol = 1.0e-5
opt.nlp_solver_tol_stat = 1.0e-3
opt.print_level = 0
ocp.name = "leash"
ocp.code_gen_options.code_export_directory = "generated"

# The template renderer in v0.6.2 does not quote its executable name.
with tempfile.TemporaryDirectory() as tmp:
    link = Path(tmp) / "t_renderer"
    link.symlink_to(Path(os.environ["ACADOS_SOURCE_DIR"]) / "bin" / "t_renderer")
    os.environ["TERA_PATH"] = str(link)
    AcadosOcpSolver.generate(ocp)
    comfort.generate()
