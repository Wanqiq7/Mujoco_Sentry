# CAD source

Copied on 2026-12-09 from the user's `sentry_real` model at
`Sentry/navi_minco_bit_jazzy/src/nav-simulation/sentry_simulation/resource/models/sentry_real`.
The URDF and original/simplified STL files are bundled here so the installed
simulator never reads the source checkout. The source directory did not supply
an asset-specific license file; this record does not assign a new license.

URDF inertial values and assembly transforms are authoritative. The wheel radius
0.06298 m is the CAD wheel radius; wheel center distance is read from the wheel
joint origin (0.24189809 m). The virtual 0.01 kg free-base inertial in the old simulation has been removed:
the free frame is massless, so total mass equals the URDF sum 17.73711361 kg.
Numerical joint armatures are retained but excluded from controller rigid-body
inertias; the CAD correction is documented in the validation report.
