#!/usr/bin/env python3
"""
summarize_progression.py

The progression counterpart of summarize_ablation.py. Scans
output_progression/problem*/ for each problem's own
<problem>_<merge>_summary.json (written by progression.py at the end of
every successful run) and builds tables with the same layout as the
ablation ones: rows = map/size suffix (L/M/S/...), columns = problem
number, both discovered from the directory names via
^problem(\\d+)([A-Za-z]*)$. A cell is "-" when that problem has no
summary for the chosen --merge mode (never run, or the run failed).

Output, in output_progression/ (or --output-dir):
  - progression_time_tables.txt         total, search and evaluation time (s)
  - progression_graph_tables.txt        nodes, edges, final states, leaf steps
  - progression_probability_tables.txt  P(goal), P(plan_outcome(true))
  - progression_summary.csv             one row per problem, every column above

    python3 summarize_progression.py [--merge auto|none] [--output-dir DIR]
"""

import argparse
import csv
import glob
import json
import os
import re

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_DEFAULT_OUTPUT_DIR = os.path.join(_THIS_DIR, "output_progression")
_PROBLEM_DIR_RE = re.compile(r"^problem(\d+)([A-Za-z]*)$")

# (column, title, formatter). Each column is read from the summary JSON by
# _row() below.
_COLUMNS = {
    "total_s": ("Total time (s): load + search + evaluate", "{:.1f}"),
    "search_s": ("Search time (s)", "{:.1f}"),
    "evaluate_s": ("Final-state evaluation time (s)", "{:.1f}"),
    "nodes": ("Graph nodes (configurations)", "{:d}"),
    "edges": ("Graph edges", "{:d}"),
    "final_states": ("Final states", "{:d}"),
    "leaf_steps": ("Leaf expansions", "{:d}"),
    "p_goal": ("P(goal formula) (%)", "{:.2f}"),
    "p_plan_true": ("P(plan_outcome(true)) (%)", "{:.2f}"),
}
_REPORTS = [
    ("progression_time_tables.txt", ["total_s", "search_s", "evaluate_s"]),
    ("progression_graph_tables.txt", ["nodes", "edges", "final_states", "leaf_steps"]),
    ("progression_probability_tables.txt", ["p_goal", "p_plan_true"]),
]


def _row(summary):
    probabilities = summary.get("probabilities", {})
    load = summary.get("load_seconds", 0.0)
    search = summary.get("search_seconds", 0.0)
    evaluate = summary.get("evaluate_seconds", 0.0)
    return {
        "total_s": load + search + evaluate,
        "search_s": search,
        "evaluate_s": evaluate,
        "nodes": summary.get("nodes"),
        "edges": summary.get("edges"),
        "final_states": summary.get("final_states"),
        "leaf_steps": summary.get("leaf_steps"),
        "p_goal": 100.0 * probabilities.get("verify_goal_formula", 0.0),
        "p_plan_true": 100.0 * probabilities.get("plan_outcome(true)", 0.0),
    }


def load_rows(output_dir, merge):
    """{(number, suffix): row} for every problem with a summary."""
    data = {}
    for problem_dir in sorted(glob.glob(os.path.join(output_dir, "problem*"))):
        name = os.path.basename(problem_dir)
        match = _PROBLEM_DIR_RE.match(name)
        if not match or not os.path.isdir(problem_dir):
            continue
        path = os.path.join(problem_dir, f"{name}_{merge}_summary.json")
        if not os.path.exists(path):
            print(f"[warn] no {merge} summary for {name}")
            continue
        with open(path) as f:
            data[(int(match.group(1)), match.group(2))] = _row(json.load(f))
    return data


def format_table(title, data, column, numbers, suffixes):
    fmt = _COLUMNS[column][1]

    def cell(key):
        value = data.get(key, {}).get(column)
        return "-" if value is None else fmt.format(value)

    cells = {s: [cell((n, s)) for n in numbers] for s in suffixes}
    col_w = max([len(f"problem{n}") for n in numbers]
                + [len(c) for row in cells.values() for c in row] + [7]) + 2
    label_w = max(max((len(s) for s in suffixes), default=4) + 2, 6)
    lines = [title, " " * label_w + "".join(f"problem{n}".rjust(col_w) for n in numbers)]
    for suffix in suffixes:
        label = suffix if suffix else "(none)"
        lines.append(f"{label:<{label_w}}" + "".join(c.rjust(col_w) for c in cells[suffix]))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--merge", choices=("auto", "none"), default="auto",
                    help="which progression.py --merge mode's summaries to read")
    ap.add_argument("--output-dir", default=_DEFAULT_OUTPUT_DIR)
    args = ap.parse_args()

    data = load_rows(args.output_dir, args.merge)
    if not data:
        raise SystemExit(f"no *_{args.merge}_summary.json found under {args.output_dir}")
    numbers = sorted({n for n, _ in data})
    suffixes = sorted({s for _, s in data})

    for filename, columns in _REPORTS:
        path = os.path.join(args.output_dir, filename)
        tables = [format_table(f"{_COLUMNS[c][0]}  [--merge {args.merge}]",
                               data, c, numbers, suffixes) for c in columns]
        with open(path, "w") as f:
            f.write("\n\n".join(tables) + "\n")
        print(f"wrote {path}")

    path = os.path.join(args.output_dir, "progression_summary.csv")
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["problem", "merge"] + list(_COLUMNS))
        for (n, s), row in sorted(data.items()):
            writer.writerow([f"problem{n}{s}", args.merge] + [row[c] for c in _COLUMNS])
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
