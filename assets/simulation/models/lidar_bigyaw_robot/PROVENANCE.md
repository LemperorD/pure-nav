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
inertias.

The fold controller uses the inertia of the coupled linkage, evaluated at the
startup pose. The template's two linear mimic constraints impose
`q3 = q2` and `q4 = q2` for `yaw_joint2/3/4`. Its inertia is therefore
`a^T M a`, with unit entries for these three joint velocities, excluding all
three numerical armatures. This includes the payload on the `yaw_joint4`
branch and the mass-matrix cross terms. The default unfolded pose gives about
`0.0375699 kg*m^2`; the `yaw_joint2` diagonal alone is only
`0.000008765 kg*m^2` and does not represent the coupled load.

Run `python3 scripts/check-fold-hold` after building to check unfolded startup
under gravity for 12 simulation seconds, including the default gimbal patrol.
The check requires peak fold error below the existing `0.1 rad` endpoint
tolerance and error after 2 seconds below `0.05 rad`.

The posture sequencer uses the bundled URDF's `0..1.6 rad` range for
`yaw_joint5`. The unfolded horizontal pose already sits at `1.6 rad`.
All scenes use the template's simulation envelopes: `yaw_joint2` spans
`-1.65..0.05 rad` and `yaw_joint5` spans `-0.05..2.25 rad`. These envelopes
allow dynamic Pitch travel and fold endpoint tolerance. They describe the
simulation model. Hardware stops require physical measurement.
