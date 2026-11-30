#!/usr/bin/env python3
"""Small synthetic checks for exact tests, world pairing, and partial batches."""
import json
import tempfile
from pathlib import Path

from x5_stats import cp_upper, load_runs, mcnemar, pair_rows, parse_tag


def main():
    # These reference values catch tail direction and two-sided conventions.
    assert abs(mcnemar([True] * 8 + [False], [False] * 8 + [True])[2] - 0.0390625) < 1e-10
    assert abs(cp_upper(0, 50) - 0.058155) < 0.00001
    assert abs(cp_upper(1, 100) - 0.04656) < 0.00002

    assert parse_tag("x5a_w2__lowbox_s0", "x5a") == ("w2", "lowbox", "lowbox_s0")
    assert parse_tag("x5a_boff__cage20_k3", "x5a") == ("boff", "cage20", "cage20_k3")
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        for tag, value in [("x5a_ref__lowbox_s1", 10), ("x5a_arm__lowbox_s1", 12),
                           ("x5a_ref__cage20_k1", 20), ("x5a_arm__cage20_k1", 22)]:
            folder = root / tag
            folder.mkdir()
            (folder / "run.json").write_text(json.dumps({"path_m": value}), encoding="utf-8")
        tags = ["x5a_ref__lowbox_s1", "x5a_arm__lowbox_s1", "x5a_ref__cage20_k1",
                "x5a_arm__cage20_k1", "x5a_arm__lowbox_s_missing"]
        rows, missing = load_runs(tags, "x5a", root)
        pairs = pair_rows(rows, "arm", "ref")
        assert len(rows) == 4 and missing == ["x5a_arm__lowbox_s_missing"]
        assert {r[0]["world"] for r in pairs} == {"lowbox_s1", "cage20_k1"}
        assert all(a["world"] == b["world"] for a, b in pairs)
    print("PASS: McNemar 8:1 p=0.0390625; CP upper limits; world-key pairing; missing run tolerated")


if __name__ == "__main__":
    main()
