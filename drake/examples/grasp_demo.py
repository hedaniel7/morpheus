"""Run the 6-DOF reBot B601-RS + 5-finger Aero Hand hydroelastic grasp-and-lift in Drake."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from morpheus_drake.grasp_scene import run_cylinder_grasp, run_mug_grasp
from morpheus_drake.rebot_arm import EFFORT_LIMITS_NM


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--object", choices=["cylinder", "mug"], default="cylinder")
    parser.add_argument("--mass", type=float, default=None, help="Object mass in kg")
    parser.add_argument("--friction", type=float, default=None, help="Coulomb friction mu")
    parser.add_argument("--dx-mm", type=float, default=0.0, help="Unplanned X offset in mm")
    parser.add_argument("--dy-mm", type=float, default=0.0, help="Unplanned Y offset in mm")
    parser.add_argument("--video", type=Path, default=None, help="Output MP4 path")
    parser.add_argument("--sheet", type=Path, default=None, help="Output 3x3 contact sheet PNG")
    args = parser.parse_args()

    offset = (args.dx_mm / 1000.0, args.dy_mm / 1000.0)
    if args.object == "mug":
        res = run_mug_grasp(
            object_offset_xy=offset,
            mass=0.35 if args.mass is None else args.mass,
            friction=0.60 if args.friction is None else args.friction,
            video_path=args.video,
            contact_sheet_path=args.sheet,
        )
    else:
        res = run_cylinder_grasp(
            object_offset_xy=offset,
            mass=0.30 if args.mass is None else args.mass,
            friction=0.50 if args.friction is None else args.friction,
            video_path=args.video,
            contact_sheet_path=args.sheet,
        )

    for line in res.phase_log:
        print(line)

    ratios = res.peak_arm_torques_nm / EFFORT_LIMITS_NM * 100.0
    print(f"\n=== Drake Hydroelastic Grasp Summary ({args.object}) ===")
    print(f"Lift height       : {res.lift_cm:+.1f} cm")
    print(f"Carry sideways dy : {res.carry_dy_cm:+.1f} cm")
    print(f"Final tilt        : {res.tilt_deg:.1f} deg")
    print(f"Max penetration   : {res.max_penetration_mm:.2f} mm")
    print(f"Peak contact force: {res.peak_contact_force_n:.1f} N")
    print(f"Peak hydro area   : {res.peak_contact_area_mm2:.0f} mm^2 (samples: {res.hydroelastic_contacts_seen})")
    print(f"Carry contacts    : {res.fingers_in_contact}")
    print(f"Peak arm torques  : {np.round(res.peak_arm_torques_nm, 2)} N·m")
    print(f"Torque usage (%)  : {np.round(ratios, 1)} %")
    if args.video:
        print(f"Video saved       : {args.video}")
    if args.sheet:
        print(f"Sheet saved       : {args.sheet}")


if __name__ == "__main__":
    main()
