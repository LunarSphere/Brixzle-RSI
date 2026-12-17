"""The MIP gripper as a kinematic graph, and its printed force equations (#249, gripper 2).

Source: Hsiao, Sun, Zhang, Zhao, "A Mechanically Intelligent and Passive Gripper for Aerial Perching and Grasping",
IEEE/ASME Transactions on Mechatronics 2022 (https://par.nsf.gov/servlets/purl/10338705), read in full. Equation
numbers and Table II values below are the paper's. Nothing here is copied geometry: it is the paper's topology,
states and numbers, written down so the synthesis can be checked against them.
"""
from dataclasses import dataclass
import math

import numpy as np

from g2_graph import Contact, Graph, Joint, Link, Spring, Transition

# Table II (mm, deg, N/m, N m/rad)
TABLE_II = dict(phi0_deg=100., phi_e_deg=28., theta_e0_deg=93., d_J3J2_mm=.5, l_el_mm=34., d_lef_mm=23.4, l_f_mm=31.5,
                l_t_mm=3.6, l_h_mm=14.6, w_sp_mm=30., k_b=650., l_cb_mm=31., k_theta=.01647, k_s1=.0036, k_s2=.0036)
# Fig. 11 and Fig. 12 peaks, and the design bounds on k_b the paper states
PUBLISHED_FD_PEAK_N = {25: .87, 28: .65, 31: .42}          # closing force, by carbon beam length l_cb (mm)
PUBLISHED_FU_PEAK_N = {25: 3.03, 28: 2.78, 31: 2.53}       # holding switch force
KB_OF_LCB = lambda l_cb_mm: (47.5 - l_cb_mm)/0.025         # the paper's trend line, N/m
KB_WINDOW_593G_260G = (420.7, 661.2)                       # N/m, for the 593 g drone and a 260 g object landing to grasp


def mip_graph() -> Graph:
    """The MIP gripper's half, as joints, links, springs, contacts, states and transitions (Fig. 3, Fig. 4)."""
    P = TABLE_II
    joints = [Joint("base", "ground"), Joint("J3", "revolute"),     # J3 sits on the beam head; the beam bends against k_b
              
              Joint("J1", "revolute"), Joint("J2", "revolute"), Joint("CJ", "compliant"),
              Joint("pad", "prismatic", slide=((0., 0.), (0., 1.)))]
    links = [Link("beam", "base", "J3"), Link("finger", "J3", "CJ", P["l_f_mm"] + P["l_t_mm"]), Link("handle", "CJ", "pad", P["l_h_mm"]),
             Link("intermediate", "J1", "J2", P["l_el_mm"]), Link("finger_to_J1", "J3", "J1"), Link("extended_finger", "J2", "CJ", P["d_lef_mm"])]
    springs = [Spring("k_b", "linear", ("base", "J3"), P["k_b"], 0.), Spring("k_theta", "torsion", ("J3", "CJ", "pad"), P["k_theta"], 0.),
               Spring("k_s1", "torsion", ("J3", "J1", "J2"), P["k_s1"], 0.), Spring("k_s2", "torsion", ("J1", "J2", "CJ"), P["k_s2"], 0.)]
    contacts = [Contact("latch", "latch", "extended_finger", "extended_finger", "grids on the right upper finger, a protrusion on the left: engages only under load"),
                Contact("impact_pad_stop", "stop", "pad", "extended_finger", "the pad blocks the lower extended fingers while they are loaded")]
    states = ["open", "closed", "holding"]
    transitions = [Transition("P_oc", "open", "closed", "push", threshold_N=.42), Transition("P_ch", "closed", "holding", "load", threshold_N=2.53),
                   Transition("P_ho", "holding", "open", "unload")]
    return Graph("MIP gripper (Hsiao et al. 2022)", joints, links, springs, contacts, states, transitions).validate()


def finger_geometry(theta0, gamma, l_f_mm=TABLE_II["l_f_mm"], l_t_mm=TABLE_II["l_t_mm"]):
    """H and L0 in metres: (l_f + gamma l_t) sin and cos theta0 (paper, below eq. 2)."""
    ell = (l_f_mm + gamma*l_t_mm)*1e-3
    return ell*math.sin(theta0), ell*math.cos(theta0)


def downward_force(d, k_b, theta0, gamma, k_theta=TABLE_II["k_theta"]):
    """Eq. (8): F_d(d) = 2/(L0 + d_b) [k_d d_b (H - d) - k_theta (theta_1 - theta_0)], N, d in metres.
    d_b = sqrt(L0^2 + 2 H d - d^2) - L0 and theta_1 = arctan((H - d)/(L0 + d_b)) (eqs. 2 and 3)."""
    d = np.asarray(d, float); H, L0 = finger_geometry(theta0, gamma)
    d_b = np.sqrt(L0**2 + 2*H*d - d**2) - L0; th1 = np.arctan((H - d)/(L0 + d_b))
    return 2/(L0 + d_b)*(k_b*d_b*(H - d) - k_theta*(th1 - theta0))


def beam_and_tube_energy(d, k_b, theta0, gamma, k_theta=TABLE_II["k_theta"]):
    """E_b + E_t of eqs. (2) and (3): k_d d_b^2 + k_theta (theta_1 - theta_0)^2, J."""
    d = np.asarray(d, float); H, L0 = finger_geometry(theta0, gamma)
    d_b = np.sqrt(L0**2 + 2*H*d - d**2) - L0; th1 = np.arctan((H - d)/(L0 + d_b))
    return k_b*d_b**2 + k_theta*(th1 - theta0)**2
