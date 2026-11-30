#!/usr/bin/env python3
"""Summarize paired Gazebo flight batches using run.json metrics only."""
import argparse
import csv
import glob
import json
import math
import os
import random
import statistics
import sys
from collections import defaultdict
from pathlib import Path

from scipy.stats import beta, binomtest, wilcoxon

RUN_ROOT = Path.home() / "sim" / "runs"
METRICS = ["min_clearance_m", "coverage", "path_m", "ekf_err_xy_max_m", "shield_clamp_ticks"]
SUMMARY = METRICS + ["escapes", "over_box_s"]
SCENARIOS = ["lowbox", "cage20", "both"]


def parse_tag(tag, prefix):
    """Split only the first double underscore because it defines pairing."""
    marker = prefix + "_"
    if not tag.startswith(marker) or "__" not in tag:
        return None
    left, world = tag.split("__", 1)
    if not left.startswith(marker) or not world:
        return None
    arm = left[len(marker):]
    scenario = "lowbox" if world.startswith("lowbox") else "cage20" if world.startswith("cage20") else "other"
    return arm, scenario, world


def expected_tags(prefix, queue):
    if queue:
        queue_path = Path(queue)
        if not queue_path.exists() and not queue_path.suffix:
            queue_path = queue_path.with_suffix(".txt")
        if not queue_path.is_absolute() and not queue_path.exists():
            queue_path = Path(__file__).resolve().parent / queue_path
        tags = []
        with queue_path.open(encoding="utf-8") as f:
            for line in f:
                fields = line.split()
                if fields and not fields[0].startswith("#") and fields[0].startswith(prefix + "_"):
                    tags.append(fields[0])
        return list(dict.fromkeys(tags))
    # Directory names remain visible even while their run.json is being written.
    return sorted(Path(p).name for p in glob.glob(str(RUN_ROOT / (prefix + "_*__*"))) if os.path.isdir(p))


def load_runs(tags, prefix, root=RUN_ROOT):
    rows = []
    missing = []
    for tag in tags:
        parsed = parse_tag(tag, prefix)
        if not parsed:
            continue
        arm, scenario, world = parsed
        path = root / tag / "run.json"
        try:
            with path.open(encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                raise ValueError("run.json is not an object")
            rows.append({"tag": tag, "arm": arm, "scenario": scenario, "world": world, "data": data})
        except (OSError, ValueError, json.JSONDecodeError):
            missing.append(tag)
    return rows, missing


def scalar(value):
    return value is None or isinstance(value, (str, int, float, bool))


def write_csv(path, rows, missing):
    metrics = sorted({k for row in rows for k, v in row["data"].items() if scalar(v)})
    # Keep parsed batch metadata unambiguous while retaining colliding JSON keys.
    metric_columns = {k: ("run_" + k if k in {"tag", "arm", "scenario", "world_key"} else k) for k in metrics}
    columns = ["tag", "arm", "scenario", "world_key"] + list(metric_columns.values())
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            out = {"tag": row["tag"], "arm": row["arm"], "scenario": row["scenario"], "world_key": row["world"]}
            out.update({metric_columns[k]: v for k, v in row["data"].items() if k in metric_columns})
            writer.writerow(out)
        # Expected flights without a readable result still get a traceable CSV row.
        for tag in missing:
            arm, scenario, world = parse_tag(tag, PREFIX)
            writer.writerow({"tag": tag, "arm": arm, "scenario": scenario, "world_key": world})


def number(row, key):
    value = row["data"].get(key)
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def cp_upper(k, n):
    """One-sided exact 95% binomial upper limit, including boundary cases."""
    if n == 0 or k == n:
        return 1.0 if n else float("nan")
    return float(beta.ppf(0.95, k + 1, n - k))


def med_iqr(values):
    if not values:
        return "NA"
    q1, med, q3 = (float(x) for x in __import__("numpy").percentile(values, [25, 50, 75]))
    return f"{med:.3g} [{q1:.3g}, {q3:.3g}]"


def table_rows(rows, missing, arms):
    result = []
    for arm in arms:
        for scenario in SCENARIOS:
            chosen = [r for r in rows if r["arm"] == arm and (scenario == "both" or r["scenario"] == scenario)]
            miss = [t for t in missing if (p := parse_tag(t, PREFIX))[0] == arm and (scenario == "both" or p[1] == scenario)]
            n = len(chosen)
            contacts = sum((number(r, "contact_episodes") or 0) > 0 for r in chosen)
            near = sum((number(r, "near_miss_episodes") or 0) > 0 for r in chosen)
            csum = sum(number(r, "contact_episodes") or 0 for r in chosen)
            pathsum = sum(number(r, "path_m") or 0 for r in chosen)
            rate = f"{csum / pathsum * 100:.3g}" if pathsum > 0 else "NA"
            out = {"Arm": arm, "Scenario": scenario, "Runs": n, "Missing": len(miss),
                   "Contact runs (95% upper)": f"{contacts}/{n} ({cp_upper(contacts,n):.4f})" if n else "0/0 (NA)",
                   "Near-miss runs": f"{near}/{n}" if n else "0/0", "Contacts/100m": rate}
            for key in SUMMARY:
                vals = [x for r in chosen if (x := number(r, key)) is not None]
                out[key] = med_iqr(vals)
            result.append(out)
    return result


def pair_rows(rows, arm, ref, scenario="both"):
    by = defaultdict(dict)
    for r in rows:
        if r["arm"] in (arm, ref) and (scenario == "both" or r["scenario"] == scenario):
            by[r["world"]][r["arm"]] = r
    return [(items[ref], items[arm]) for items in by.values() if ref in items and arm in items]


def mcnemar(ref_flags, arm_flags):
    ro = sum(a and not b for a, b in zip(ref_flags, arm_flags))
    ao = sum(b and not a for a, b in zip(ref_flags, arm_flags))
    d = ro + ao
    p = float(binomtest(min(ro, ao), d, 0.5, alternative="two-sided").pvalue) if d else 1.0
    return ro, ao, p


def paired_numeric(pairs, metric):
    # a metric missing in either run of a pair (e.g. no shield in v4) drops that pair
    vals = [(number(r, metric), number(a, metric)) for r, a in pairs]
    diffs = [y - x for x, y in vals if x is not None and y is not None]
    n = len(diffs)
    if not n:
        return n, None, None, "no data"
    med = statistics.median(diffs)
    if all(d == 0 for d in diffs):
        return n, med, (med, med), "all differences zero"
    if n < 6:
        return n, med, bootstrap_ci(diffs), "fewer than 6 pairs; p not computed"
    p = float(wilcoxon(diffs, alternative="two-sided", zero_method="wilcox", method="auto").pvalue)
    return n, med, bootstrap_ci(diffs), p


def bootstrap_ci(diffs, seed=20261124, reps=10000):
    """Resample paired differences, keeping a reproducible percentile interval."""
    rng = random.Random(seed)
    n = len(diffs)
    samples = sorted(statistics.median([diffs[rng.randrange(n)] for _ in range(n)]) for _ in range(reps))
    return samples[int(0.025 * reps)], samples[min(reps - 1, int(0.975 * reps))]


def holm(pvalues):
    valid = sorted((p, i) for i, p in enumerate(pvalues) if p is not None)
    adjusted = [None] * len(pvalues)
    running = 0.0
    m = len(valid)
    for rank, (p, i) in enumerate(valid):
        running = max(running, min(1.0, (m - rank) * p))
        adjusted[i] = running
    return adjusted


def format_table(headers, records):
    widths = [max(len(h), *(len(str(r.get(h, ""))) for r in records)) for h in headers]
    line = " | ".join(h.ljust(w) for h, w in zip(headers, widths))
    sep = "-+-".join("-" * w for w in widths)
    body = [" | ".join(str(r.get(h, "")).ljust(w) for h, w in zip(headers, widths)) for r in records]
    return "\n".join([line, sep] + body)


def markdown_table(headers, records):
    clean = lambda s: str(s).replace("|", "\\|")
    return "\n".join(["| " + " | ".join(map(clean, headers)) + " |",
                      "| " + " | ".join("---" for _ in headers) + " |"] +
                     ["| " + " | ".join(clean(r.get(h, "")) for h in headers) + " |" for r in records])


PREFIX = ""


def report(prefix, ref, arms_arg, rows, missing):
    arms = arms_arg or sorted({r["arm"] for r in rows} | {parse_tag(t, prefix)[0] for t in missing})
    if ref not in arms:
        arms.insert(0, ref)
    records = table_rows(rows, missing, arms)
    output = [f"# Gazebo batch statistics: {prefix}", f"Expected tags: {len(rows) + len(missing)}; loaded: {len(rows)}; missing/unreadable: {len(missing)}"]
    output.extend(["", "## Per-arm summaries", format_table(list(records[0]) if records else [], records) if records else "No runs"])
    output.extend(["", "## Paired comparisons vs " + ref])
    comparisons = []
    # Keep p-values metric-specific so Holm correction spans all compared arms.
    numeric_by_metric = {m: [] for m in METRICS}
    for arm in arms:
        if arm == ref:
            continue
        pairs = pair_rows(rows, arm, ref)
        if not pairs:
            comparisons.append({"Arm": arm, "Pairs": 0, "Contact ref/arm only": "NA", "Contact p": "NA",
                                "Near ref/arm only": "NA", "Near p": "NA"})
            for m in METRICS:
                numeric_by_metric[m].append((arm, None, "NA", "NA", "no shared worlds"))
            continue
        rf = [(number(r, "contact_episodes") or 0) > 0 for r, _ in pairs]
        af = [(number(a, "contact_episodes") or 0) > 0 for _, a in pairs]
        nr, na, pc = mcnemar(rf, af)
        rf2 = [(number(r, "near_miss_episodes") or 0) > 0 for r, _ in pairs]
        af2 = [(number(a, "near_miss_episodes") or 0) > 0 for _, a in pairs]
        nr2, na2, pn = mcnemar(rf2, af2)
        comparisons.append({"Arm": arm, "Pairs": len(pairs), "Contact ref/arm only": f"{nr}/{na}", "Contact p": f"{pc:.4g}",
                            "Near ref/arm only": f"{nr2}/{na2}", "Near p": f"{pn:.4g}"})
        for m in METRICS:
            n, med, ci, p = paired_numeric(pairs, m)
            numeric_by_metric[m].append((arm, p if isinstance(p, float) else None, med, ci, p))
    output.append(format_table(list(comparisons[0]) if comparisons else [], comparisons) if comparisons else "No comparison arms")
    output.extend(["", "## Paired continuous metrics (difference = arm - ref)"])
    cont = []
    for metric, values in numeric_by_metric.items():
        adjusted = holm([v[1] for v in values])
        for (arm, p, med, ci, note), hp in zip(values, adjusted):
            ci_text = f"[{ci[0]:.4g}, {ci[1]:.4g}]" if isinstance(ci, tuple) else "NA"
            cont.append({"Metric": metric, "Arm": arm, "n": "NA" if note == "no shared worlds" else len(pair_rows(rows, arm, ref)),
                         "Median difference": f"{med:.4g}" if isinstance(med, (int, float)) else "NA", "Bootstrap 95% CI": ci_text,
                         "Wilcoxon p": f"{p:.4g}" if p is not None else str(note), "Holm p": f"{hp:.4g}" if hp is not None else "NA"})
    output.append(format_table(list(cont[0]) if cont else [], cont) if cont else "No numeric comparisons")
    output.extend(["", "## Data quality"])
    quality = []
    for arm in arms:
        subset = [r for r in rows if r["arm"] == arm]
        early = [r["tag"] for r in subset if number(r, "sim_s") is not None and number(r, "sim_s") < 115]
        landed = [r["tag"] for r in subset if r["data"].get("fc_land") is True]
        quality.append({"Arm": arm, "sim_s < 115": f"{len(early)}: {', '.join(early[:10]) or '—'}",
                        "fc_land true": f"{len(landed)}: {', '.join(landed[:10]) or '—'}"})
    output.append(format_table(list(quality[0]) if quality else [], quality))
    if missing:
        output.extend(["", "## Missing or unreadable tags", ", ".join(missing)])
    return output, records, comparisons, cont, quality


def render_markdown(parts):
    output, records, comparisons, cont, quality = parts
    # Replace plain text tables with equivalent GitHub tables for saved reports.
    sections = ["# " + output[0].split(": ", 1)[1], "\n" + output[1], "\n## Per-arm summaries", markdown_table(list(records[0]), records) if records else "No runs",
               "\n## Paired comparisons vs " + output[6].split(" vs ", 1)[1], markdown_table(list(comparisons[0]), comparisons) if comparisons else "No comparison arms",
               "\n## Paired continuous metrics (difference = arm - ref)", markdown_table(list(cont[0]), cont) if cont else "No numeric comparisons",
               "\n## Data quality", markdown_table(list(quality[0]), quality) if quality else "No data"]
    if "## Missing or unreadable tags" in output:
        sections.extend(["\n## Missing or unreadable tags", output[-1]])
    return "\n\n".join(sections)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", required=True)
    parser.add_argument("--ref", required=True)
    parser.add_argument("--queue")
    parser.add_argument("--arms", help="comma-separated arms to include")
    parser.add_argument("--md", help="write the same report as GitHub markdown")
    parser.add_argument("--csv", help="write one row per loaded run")
    args = parser.parse_args()
    global PREFIX
    PREFIX = args.prefix
    tags = expected_tags(args.prefix, args.queue)
    rows, missing = load_runs(tags, args.prefix)
    arms = [a for a in args.arms.split(",") if a] if args.arms else None
    parts = report(args.prefix, args.ref, arms, rows, missing)
    print("\n\n".join(parts[0]))
    if args.csv:
        write_csv(args.csv, rows, missing)
    if args.md:
        Path(args.md).write_text(render_markdown(parts), encoding="utf-8")


if __name__ == "__main__":
    main()
