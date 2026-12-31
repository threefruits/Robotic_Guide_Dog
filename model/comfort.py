"""Discrete acados formulations of Chen et al., Eqs. (1)–(5)."""

import json
from pathlib import Path
from types import SimpleNamespace

import casadi as ca
import numpy as np
from acados_template import AcadosOcp, AcadosOcpSolver

params = json.loads(Path(__file__).with_name("comfort.json").read_text())
c = SimpleNamespace(**params)


def e(a):
    return ca.vertcat(ca.cos(a), ca.sin(a))


def problem(name, n, nx, nu, np0):
    ocp = AcadosOcp()
    m, b, opt = ocp.model, ocp.constraints, ocp.solver_options
    m.name = ocp.name = name
    ocp.code_gen_options.code_export_directory = "generated_" + name
    m.x, m.u = ca.SX.sym("x", nx), ca.SX.sym("u", nu)
    m.p = ca.SX.sym("p", np0 + 5 * c.features)
    ocp.parameter_values = np.zeros(m.p.size1())
    b.x0 = np.zeros(nx)
    opt.N_horizon = n
    opt.tf = float(n)  # physical step appears explicitly in disc_dyn_expr
    opt.integrator_type = "DISCRETE"
    opt.nlp_solver_type = "SQP"
    opt.qp_solver = "FULL_CONDENSING_HPIPM"
    opt.hessian_approx = "GAUSS_NEWTON"
    opt.levenberg_marquardt = 1e-4
    opt.globalization = "MERIT_BACKTRACKING"
    opt.nlp_solver_max_iter = 45
    opt.qp_solver_iter_max = 80
    opt.tol = 1e-6
    opt.nlp_solver_tol_stat = 2e-4
    opt.print_level = 0
    return ocp


def distance(p, h, d, yaw, include_human=True):
    bodies = [(d + sign * c.offset * e(yaw), c.rd) for sign in (-1, 1)]
    if include_human:
        bodies.append((h, c.rh))
    gaps = []
    for j in range(c.features):
        obs = p[5 * j : 5 * j + 5]
        for center, radius in bodies:
            v = ca.fmax(ca.fabs(center - obs[:2]) - obs[2:4], 0)
            gaps.append(ca.dot(v, v) - (radius + obs[4] + c.margin) ** 2)
    return ca.vertcat(*gaps)


def finish(ocp, residual, weights, terminal, tw, gaps, end_gaps):
    m, b, cost = ocp.model, ocp.constraints, ocp.cost
    cost.cost_type = cost.cost_type_e = "NONLINEAR_LS"
    m.cost_y_expr, m.cost_y_expr_e = residual, terminal
    cost.W, cost.W_e = 2 * np.diag(weights), 2 * np.diag(tw)
    cost.yref = np.zeros(len(weights))
    cost.yref_e = np.zeros(len(tw))
    m.con_h_expr, m.con_h_expr_e = gaps, end_gaps
    b.lh, b.lh_e = np.zeros(gaps.size1()), np.zeros(end_gaps.size1())
    b.uh, b.uh_e = np.full(gaps.size1(), 1e4), np.full(end_gaps.size1(), 1e4)
    AcadosOcpSolver.generate(ocp)


def human():
    ocp = problem("traction", c.N, 6, 4, 5)
    m, b = ocp.model, ocp.constraints
    h, z = m.x[:2], m.x[2:]  # magnitude, force bearing, rope length, robot yaw
    f, a, length, yaw = ca.vertsplit(z)
    df, da, dl, dy = ca.vertsplit(m.u)
    q, alpha, beta = ca.vertsplit(m.p[:3])
    err = h - m.p[3:5]
    # Eq. 4d uses the force, length and yaw at k for the position at k+1.
    hn = h + c.T * q * (alpha * f + beta) * e(a)
    dn = hn + length * e(a) + c.attachment * e(yaw)
    m.disc_dyn_expr = ca.vertcat(hn, z + m.u)
    # C++ branches on Eq. 2 and tightens the F and dF intervals per branch.
    b.idxbx = b.idxbx_e = np.array([2, 4])
    b.lbx = b.lbx_e = np.array([c.Fmin, c.lmin])
    b.ubx = b.ubx_e = np.array([c.Fmax, c.lmax])
    b.idxbu = np.arange(4)
    b.ubu = np.array([c.Fmax - c.Fmin, c.phiF, c.lmax - c.lmin, np.pi])
    b.lbu = -b.ubu
    aligned = ca.cos(a - yaw) - np.cos(c.phiTheta)
    # Eqs. (4j,k) at the human and robot positions from (4c,d).
    gaps = ca.vertcat(aligned, distance(m.p[5:], hn, dn, yaw))
    # The squared unit-vector difference is twice (1-cos(dyaw)).
    residual = ca.vertcat(
        err, (f + df) * e(a + da) - f * e(a), e(yaw + dy) - e(yaw), c.K * dl - df
    )
    finish(
        ocp,
        residual,
        [c.Qh] * 2 + [c.QF] * 2 + [c.wtheta / 2] * 2 + [c.wl],
        err,
        [c.Qht] * 2,
        gaps,
        aligned,
    )


def robot():
    ocp = problem("tracker", c.M, 3, 3, 4)
    m, b = ocp.model, ocp.constraints
    yaw = m.x[2]
    v = ca.vertcat(m.u[0] * e(yaw) + m.u[1] * e(yaw + np.pi / 2), m.u[2])
    d = 1 + m.p[0] * (ca.DM(c.discount) - 1)
    m.disc_dyn_expr = m.x + d * v * (c.T / c.ticks)
    # The human forecast is exogenous here, checked in C++ before tracking.
    ocp.solver_options.levenberg_marquardt = 0.2
    ocp.solver_options.nlp_solver_max_iter = 90
    gaps = distance(m.p[4:], None, m.x[:2], yaw, False)
    finish(
        ocp, ca.vertcat(m.x - m.p[1:4], m.u), c.Qd + c.Rd, m.x, [0.0] * 3, gaps, gaps
    )


def generate():
    human()
    robot()
