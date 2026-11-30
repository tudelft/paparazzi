#!/usr/bin/env python3
"""
Check the C forward pass of the nn_avoid module against the test vectors of an exported policy.

    test_nn_policy.py <export dir> [<export dir> ...]

Each export folder holds policy.npz, policy.json and test_vectors.npz (one closed-loop episode).
The weight header is generated in a temporary folder, nothing is written in the source tree.
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PPRZ = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(PPRZ, "sw", "tools", "generators"))
import gen_nn_policy  # noqa: E402

SRC = os.path.join(PPRZ, "sw", "airborne", "modules", "computer_vision", "nn_avoid")


def check(export_dir):
    tv = dict(np.load(os.path.join(export_dir, "test_vectors.npz")))
    with tempfile.TemporaryDirectory() as tmp:
        gen_nn_policy.generate(export_dir, os.path.join(tmp, "nn_policy_weights.h"))
        for k in ["image", "proprio", "action"]:
            tv[k].astype(np.float32).tofile(os.path.join(tmp, k + ".f32"))
        exe = os.path.join(tmp, "test_nn_policy")
        subprocess.check_call(["gcc", "-O2", "-Wall", "-Wextra", "-std=c99", "-I", tmp, "-I", SRC,
                               os.path.join(HERE, "test_nn_policy.c"), os.path.join(SRC, "nn_policy.c"),
                               "-lm", "-o", exe])
        return subprocess.call([exe, tmp, str(tv["action"].shape[0])]) == 0


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    ok = all([check(d) for d in sys.argv[1:]])
    sys.exit(0 if ok else 1)
