"""
Print tables comparing derivative approximation error across key-point methods.

Reads the CSV files written by derivative_error_analysis:
    <results_folder>/<task>_<horizon>_<iterations>/<method>.csv

Usage (from the project root):
    python3 DerivativeErrorData_claude/error_table.py                        # this folder, all tasks
    python3 DerivativeErrorData_claude/error_table.py DerivativeErrorData    # the original results
    python3 DerivativeErrorData_claude/error_table.py --metric "Cost Reduction"
    python3 DerivativeErrorData_claude/error_table.py --tasks box_sweep walker
    python3 DerivativeErrorData_claude/error_table.py --markdown             # paste-able tables

Output:
    1. One table per task: every method with % derivatives and each error metric (mean ± 95% CI),
       plus two comparisons against the fixed interval (SI) curve of that task:
         ErrVsFI  = method error / FI error at the same % derivatives   (< 1: lower error, same cost)
         FIcost   = % derivatives FI needs for the same error / method's % derivatives
                    (> 1: same error at lower cost)
       FI values are interpolated log-log between the SI methods; "-" means outside the SI range.
    2. A summary table: methods as rows, tasks as columns, showing one metric (default EMSE)
       next to the % derivatives used, so methods can be compared across tasks at a glance.
    3. Summary tables of ErrVsFI and FIcost across tasks, with the geometric mean over tasks.

No third-party packages are needed.
"""
import argparse
import csv
import math
import os
import statistics

# Columns written by derivative_error_analysis, with short display names.
METRICS = [
    ("% Derivatives", "%Derivs"),
    ("Elementnorm Error", "EMSE"),
    ("MSE", "MSE"),
    ("Frobenius Error", "Frobenius"),
    ("Max Error (rel)", "MaxErr(rel)"),
    ("Cost Reduction", "CostRed"),
]

# Methods are listed in this order; any other method found is appended alphabetically.
METHOD_ORDER = [
    "SI2", "SI5", "SI10", "SI20", "SI100", "SI200", "SI500", "SI1000",
    "contact_change", "contact_change_no_debounce",
    "contact_change_dyn", "contact_change_dyn_no_debounce",
    "contact_change_maxN", "contact_change_maxN_no_debounce",
]


def mean_ci(values):
    """Mean and 95% confidence interval half-width."""
    m = statistics.mean(values)
    ci = 1.96 * statistics.stdev(values) / math.sqrt(len(values)) if len(values) > 1 else 0.0
    return m, ci


def load_task(task_dir):
    """Return {method: {column: (mean, ci)}, ...} plus the sample count."""
    results = {}
    n = 0
    for filename in os.listdir(task_dir):
        if not filename.endswith(".csv"):
            continue
        with open(os.path.join(task_dir, filename)) as f:
            rows = list(csv.DictReader(f))
        if not rows:
            continue
        n = len(rows)
        method = os.path.splitext(filename)[0]
        results[method] = {col: mean_ci([float(r[col]) for r in rows]) for col, _ in METRICS if col in rows[0]}
    return results, n


def ordered(methods):
    known = [m for m in METHOD_ORDER if m in methods]
    return known + sorted(m for m in methods if m not in METHOD_ORDER)


def fi_curve(results, metric):
    """Fixed interval curve for a task: sorted (log % derivs, log error) points from the SI methods."""
    points = {}
    for method, r in results.items():
        if method.startswith("SI") and metric in r and r[metric][0] > 0:
            d = r["% Derivatives"][0]
            points.setdefault(round(d, 6), r[metric][0])   # duplicates (e.g. horizon < interval) collapse
    return sorted((math.log(d), math.log(e)) for d, e in points.items())


def interp(x, xs, ys):
    """Linear interpolation, None outside the range."""
    if not xs or x < xs[0] or x > xs[-1]:
        return None
    for i in range(1, len(xs)):
        if x <= xs[i]:
            if xs[i] == xs[i - 1]:
                return ys[i]
            w = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + w * (ys[i] - ys[i - 1])
    return ys[-1]


def compare_to_fi(results, metric):
    """{method: (error ratio vs FI at same cost, FI cost ratio at same error)}"""
    curve = fi_curve(results, metric)
    if len(curve) < 2:
        return {}
    log_d = [p[0] for p in curve]
    log_e = [p[1] for p in curve]
    # FI error decreases with % derivs; for inverse interpolation use points sorted by error
    inv = sorted(zip(log_e, log_d))
    out = {}
    for method, r in results.items():
        if metric not in r or r[metric][0] <= 0:
            continue
        d, e = r["% Derivatives"][0], r[metric][0]
        fi_e = interp(math.log(d), log_d, log_e)
        fi_d = interp(math.log(e), [p[0] for p in inv], [p[1] for p in inv])
        err_ratio = e / math.exp(fi_e) if fi_e is not None else None
        cost_ratio = math.exp(fi_d) / d if fi_d is not None else None
        out[method] = (err_ratio, cost_ratio)
    return out


def fmt(value, ci=None, show_ci=True):
    if abs(value) >= 1000 or (value != 0 and abs(value) < 1e-3):
        s = f"{value:.3e}"
    else:
        s = f"{value:.4f}"
    if show_ci and ci is not None:
        s += f" ±{ci:.2g}"
    return s


def print_table(headers, rows, markdown):
    widths = [max(len(str(x)) for x in col) for col in zip(headers, *rows)]
    if markdown:
        print("| " + " | ".join(h.ljust(w) for h, w in zip(headers, widths)) + " |")
        print("|" + "|".join("-" * (w + 2) for w in widths) + "|")
        for r in rows:
            print("| " + " | ".join(str(c).ljust(w) for c, w in zip(r, widths)) + " |")
    else:
        print("  ".join(h.ljust(w) for h, w in zip(headers, widths)))
        print("  ".join("-" * w for w in widths))
        for r in rows:
            print("  ".join(str(c).ljust(w) for c, w in zip(r, widths)))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", nargs="?", default=here, help="results folder (default: this script's folder)")
    parser.add_argument("--metric", default="Elementnorm Error",
                        help="metric for the summary table, e.g. 'Elementnorm Error', 'MSE', 'Cost Reduction'")
    parser.add_argument("--tasks", nargs="*", help="only show task folders whose name contains one of these")
    parser.add_argument("--markdown", action="store_true", help="print markdown tables")
    parser.add_argument("--no-ci", action="store_true", help="hide 95%% confidence intervals")
    args = parser.parse_args()

    task_dirs = sorted(d for d in os.listdir(args.folder) if os.path.isdir(os.path.join(args.folder, d)))
    if args.tasks:
        task_dirs = [d for d in task_dirs if any(t in d for t in args.tasks)]

    all_results = {}
    all_vs_fi = {}
    for task in task_dirs:
        results, n = load_task(os.path.join(args.folder, task))
        if not results:
            continue
        all_results[task] = results

        print(f"\n=== {task}  ({n} samples per method, mean ± 95% CI) ===")
        cols = [c for c, _ in METRICS if any(c in r for r in results.values())]
        headers = ["Method"] + [short for c, short in METRICS if c in cols] + ["ErrVsFI", "FIcost"]
        vs_fi = compare_to_fi(results, args.metric)
        all_vs_fi[task] = vs_fi
        rows = []
        for method in ordered(results):
            row = [method]
            for col in cols:
                m, ci = results[method].get(col, (float("nan"), 0))
                row.append(f"{m:.1f}" if col == "% Derivatives" else fmt(m, ci, not args.no_ci))
            er, cr = vs_fi.get(method, (None, None))
            row.append("-" if er is None else f"{er:.2f}")
            row.append("-" if cr is None else f"{cr:.2f}")
            rows.append(row)
        print_table(headers, rows, args.markdown)

    if not all_results:
        print(f"No results found in {args.folder}")
        return

    # Summary: one metric across all tasks
    short = dict(METRICS).get(args.metric, args.metric)
    print(f"\n=== Summary: {short} (and % derivatives) per task ===")
    tasks = list(all_results)
    methods = ordered(set().union(*all_results.values()))
    headers = ["Method"] + tasks
    rows = []
    for method in methods:
        row = [method]
        for task in tasks:
            r = all_results[task].get(method)
            if r is None or args.metric not in r:
                row.append("-")
            else:
                row.append(f"{fmt(r[args.metric][0], show_ci=False)} ({r['% Derivatives'][0]:.1f}%)")
        rows.append(row)
    print_table(headers, rows, args.markdown)

    # Summaries of the comparison against fixed interval
    for idx, title in ((0, "ErrVsFI: error / FI error at the same % derivatives  (< 1 is better)"),
                       (1, "FIcost: % derivatives FI needs for the same error / method's  (> 1 is better)")):
        print(f"\n=== Summary {title} ===")
        headers = ["Method"] + tasks + ["GeoMean"]
        rows = []
        for method in methods:
            if method.startswith("SI"):
                continue
            row = [method]
            vals = []
            for task in tasks:
                v = all_vs_fi.get(task, {}).get(method, (None, None))[idx]
                row.append("-" if v is None else f"{v:.2f}")
                if v is not None:
                    vals.append(v)
            gm = math.exp(sum(math.log(v) for v in vals) / len(vals)) if vals else None
            row.append("-" if gm is None else f"{gm:.2f} (n={len(vals)})")
            rows.append(row)
        print_table(headers, rows, args.markdown)


if __name__ == "__main__":
    main()
