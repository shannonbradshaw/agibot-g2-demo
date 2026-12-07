#!/usr/bin/env python3
"""Build motiondemo/data/g2_crsb_omnipicker.limits.json from the G2 model listing.

Usage: build_limits.py <path to agibot-g2-sim checkout> <its commit sha>

The listing is g2sim/data/g2_crsb_omnipicker.model.json in
shannonbradshaw/agibot-g2-sim, which a script there read out of AgiBot's
G2_crsB_omnipicker USD. The output is a set of numbers from AgiBot's files and
is under CC BY-NC-SA 4.0 (see NOTICE.md).
"""
import json
import pathlib
import sys

LIMBS = {
    "torso": ["idx0%d_body_joint%d" % (i, i) for i in range(1, 6)],
    "head": ["idx1%d_head_joint%d" % (i, i) for i in range(1, 4)],
    "left_arm": ["idx2%d_arm_l_joint%d" % (i, i) for i in range(1, 8)],
    "right_arm": ["idx6%d_arm_r_joint%d" % (i, i) for i in range(1, 8)],
}

# Range-of-motion windows for joints that cannot sweep their whole range alone
# from the upright home pose. These are this repository's own numbers, not
# AgiBot's: measured on the simulated G2 on 2026-12-07 (evidence/live/README.md).
# Torso joint 2 (the knee) alone put the robot on the floor at 124 degrees and
# was held without trouble at 75. Torso joint 3 alone was held at -60 and +56.
SWEEP_DEG = {
    "torso": [
        None,
        {"min_deg": 0.0, "max_deg": 75.0},
        {"min_deg": -60.0, "max_deg": 56.0},
        None,
        None,
    ]
}


def main() -> None:
    checkout, sha = pathlib.Path(sys.argv[1]), sys.argv[2]
    listing = json.loads((checkout / "g2sim/data/g2_crsb_omnipicker.model.json").read_text())
    limbs = {}
    for limb, names in LIMBS.items():
        joints = []
        for name in names:
            joint = listing["joints"][name]
            if joint["type"] != "revolute" or joint["lower_deg"] is None or joint["upper_deg"] is None:
                raise SystemExit(f"{name}: not a limited revolute joint")
            joints.append({"name": name, "min_deg": joint["lower_deg"], "max_deg": joint["upper_deg"]})
        limbs[limb] = joints
    out = {
        "model": "g2_crsb_omnipicker",
        "license": "CC-BY-NC-SA-4.0",
        "credit": "Joint names and limits from AgiBot's G2_crsB_omnipicker robot files "
        "(Hugging Face agibot-world/GenieSimAssets at 34e5a838eaf4a1fa69d947c395bc8f44bc0cda56), "
        "read by shannonbradshaw/agibot-g2-sim.",
        "source": f"shannonbradshaw/agibot-g2-sim@{sha}:g2sim/data/g2_crsb_omnipicker.model.json",
        "limbs": limbs,
        "sweep_deg": SWEEP_DEG,
    }
    target = pathlib.Path(__file__).resolve().parent.parent / "motiondemo/data/g2_crsb_omnipicker.limits.json"
    target.write_text(json.dumps(out, indent=2) + "\n")
    print(f"wrote {target}")


if __name__ == "__main__":
    main()
