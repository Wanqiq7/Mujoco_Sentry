#pragma once

// Fixed-size analytic contact arithmetic shared by the native MuJoCo session.
// MuJoCo state arrays use their native flat layouts; bodies and dofs each have
// four entries identifying the wheel bodies and rotational degrees of freedom.
// p: radius, mu_long, mu_lat, stiffness, damping, slip_eps, rolling_resistance,
//    ramp_start, ramp_y, width, gentle_length, main_length, platform_length,
//    gentle_slope, main_slope.
// out: total force[3], torque about chassis COM[3], wheel reactions[4],
//      slip[4], normal[4], longitudinal force[4].
// p contains 15 parameters; out must have space for 22 doubles.
extern "C" void contact_forces(const double* xmat, const double* xpos, const double* xipos,
                               const double* subtree_com, const double* cvel, const double* qvel,
                               const int* bodies, const int* dofs, int chassis, const double* p,
                               double* out);

// Per-wheel surface: world height at the axle XY, followed by unit normal XYZ.
extern "C" void contact_forces_on_surfaces(const double* xmat, const double* xpos,
                                           const double* xipos, const double* subtree_com,
                                           const double* cvel, const double* qvel,
                                           const int* bodies, const int* dofs, int chassis,
                                           const double* p, const double* surfaces, double* out);
