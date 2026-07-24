"""Rolling-baseline regression gate for the VIO lane (§6/§7).

Reads an evo metrics.json (produced by record_and_eval.sh) and asserts the VIO
ATE/RPE RMSE has not regressed beyond a tolerance band vs a stored baseline.
Determinism note (§6): pixels aren't bit-stable on UE5, so we gate on a RELATIVE
band against a rolling baseline, never an absolute constant.

Usage:
    python vio_gate.py <metrics.json> [--baseline baseline.json] [--tol 0.10]
    python vio_gate.py <metrics.json> --update-baseline   # accept a new/better run

Exit 0 = pass, 1 = regression.
"""
import argparse
import json
import sys
from pathlib import Path

DEFAULT_TOL = 0.10  # 10% allowed regression vs rolling baseline


def load(p):
    return json.loads(Path(p).read_text())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("metrics")
    ap.add_argument("--baseline", default=str(Path(__file__).parent / "baseline.json"))
    ap.add_argument("--tol", type=float, default=DEFAULT_TOL)
    ap.add_argument("--update-baseline", action="store_true")
    args = ap.parse_args()

    m = load(args.metrics)
    ate, rpe = m["ate_rmse_m"], m["rpe_rmse_m"]
    print(f"current:  ATE={ate:.4f} m  RPE={rpe:.4f} m/m")

    bpath = Path(args.baseline)
    if args.update_baseline or not bpath.exists():
        bpath.write_text(json.dumps({"ate_rmse_m": ate, "rpe_rmse_m": rpe}, indent=2))
        print(f"baseline {'updated' if bpath.exists() else 'created'}: {bpath}")
        return 0

    b = load(bpath)
    print(f"baseline: ATE={b['ate_rmse_m']:.4f} m  RPE={b['rpe_rmse_m']:.4f} m/m  (tol {args.tol:.0%})")
    fails = []
    for key, label in (("ate_rmse_m", "ATE"), ("rpe_rmse_m", "RPE")):
        limit = b[key] * (1 + args.tol)
        if m[key] > limit:
            fails.append(f"{label} regressed: {m[key]:.4f} > {limit:.4f} (baseline {b[key]:.4f} +{args.tol:.0%})")
    if fails:
        print("VIO GATE: FAIL")
        for f in fails:
            print("  " + f)
        return 1
    print("VIO GATE: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
