"""Runs the BlimpSwarm control code against the simulated blimp and checks the results.

The blimp, its sensors and the camera are a stand-in written for the replication; the paper's
results (Fig. 7 and the delivery test) come from real blimps and are not reproduced here.

Pass criteria, fixed before the first run:
  P1 allocation  rms error of fx, fz <= 0.02 and of tau_x, tau_z <= 0.002 (command units)
  P2 steps       five height/yaw steps, 40 s each: from 20 s on within 0.25 m and 10 degrees,
                 overshoot <= 25 %; nominal blimp, and at least 18 of 20 perturbed blimps
  P3 pickup      one balloon, 300 s: at least one pickup in at least 15 of 20 runs
The simulated wiring was changed after these runs: see "Wiring" in docker/REPLICATION_LOG.md.
WIRING=numbers pairs motor i with servo i by the numbers in RawBicopter.cpp; the default follows
the labels printed on the board.
"""
import argparse
import concurrent.futures
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def run(binary, *args):
    env = dict(os.environ, PREFERENCES=os.environ.get("PREFERENCES", os.path.join(HERE, "preferences.txt")))
    out = subprocess.run([binary, *map(str, args)], env=env, capture_output=True, text=True, check=True)
    return [line.split(",") for line in out.stdout.splitlines()]


def many(jobs, workers):
    with concurrent.futures.ThreadPoolExecutor(workers) as pool:
        return list(pool.map(lambda j: run(*j), jobs))


def fields(row, start):
    return {row[i]: float(row[i + 1]) for i in range(start, len(row) - 1, 2)}


def allocation(bins):
    limits = {"fx": 0.02, "fz": 0.02, "tau_x": 0.002, "tau_z": 0.002}
    ok = True
    for row in run(os.path.join(bins, "mixer")):
        print("[sitl]  ", " ".join(row[1:]))
        if row[1] in limits:
            ok = ok and float(row[3]) <= limits[row[1]]
    return ok


def step_ok(row):
    z, yaw = row[2:10], row[11:19]
    good = float(z[3]) <= 20 and float(z[5]) <= 0.25 and abs(float(z[7])) <= 0.25
    return good and float(yaw[3]) <= 20 and float(yaw[5]) <= 0.25 and abs(float(yaw[7])) <= 10


def steps(bins, seeds, workers):
    binary = os.path.join(bins, "Bicopter4full")
    nominal = run(binary, "steps", "--time", 40)
    for row in nominal:
        print("[sitl]  ", " ".join(row[1:]))
    nominal_ok = all(step_ok(r) for r in nominal)
    jobs = [(binary, "steps", "--time", 40, "--seed", s, "--perturb", 1) for s in range(seeds)]
    good = 0
    for seed, rows in enumerate(many(jobs, workers)):
        ok = all(step_ok(r) for r in rows)
        good += ok
        print(f"[sitl]   perturbed blimp {seed:2d}: {'ok  ' if ok else 'FAIL'}"
              f" settle z {max(float(r[5]) for r in rows):5.1f} s, yaw {max(float(r[14]) for r in rows):5.1f} s,"
              f" overshoot z {max(float(r[7]) for r in rows):.2f}, yaw {max(float(r[16]) for r in rows):.2f},"
              f" offset z {max(abs(float(r[9])) for r in rows):.2f} m, yaw {max(abs(float(r[18])) for r in rows):.1f} deg")
    print(f"[sitl]   nominal {'ok' if nominal_ok else 'FAIL'}, perturbed {good}/{seeds}")
    return nominal_ok and good >= 0.9 * seeds


def pickup(bins, seeds, workers, sketch="MultiRobotBicopter", balloons=1, extra=(), verbose=True):
    binary = os.path.join(bins, sketch)
    jobs = [(binary, "pickup", "--time", 300, "--seed", s, "--balloons", balloons, *extra) for s in range(seeds)]
    rows = [fields(r[-1], 1) for r in many(jobs, workers)]
    if verbose:
        for r in rows:
            print("[sitl]  ", " ".join(f"{k} {v:g}" for k, v in r.items()))
    some = sum(r["pickups"] > 0 for r in rows)
    print(f"[sitl]   {sketch} {' '.join(map(str, extra))} {balloons} balloon(s): pickup in {some}/{seeds} runs,"
          f" mean attempts {sum(r['attempts'] for r in rows) / seeds:.2f},"
          f" mean pickups {sum(r['pickups'] for r in rows) / seeds:.2f}")
    return some >= 0.75 * seeds


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bins", default=os.environ.get("SITL_BIN", "/opt/sitl"))
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--sweep", action="store_true", help="also 1 to 6 balloons, wind and DiffController (reported only)")
    parser.add_argument("--pickup-only", action="store_true", help="only one-balloon pickups, both sketches (reported only)")
    args = parser.parse_args()
    if args.pickup_only:
        pickup(args.bins, args.seeds, args.workers, verbose=False)
        pickup(args.bins, args.seeds, args.workers, sketch="DiffController", extra=("--differential", 1), verbose=False)
        return 0
    results = {}
    print("[sitl] P1 control allocation of FullBicopter against equations (4)-(5)")
    results["P1 allocation"] = allocation(args.bins)
    print("[sitl] P2 height and yaw steps, sketch Bicopter4full, simulated blimp (stand-in)")
    results["P2 steps"] = steps(args.bins, args.seeds, args.workers)
    print("[sitl] P3 autonomous pickup, sketch MultiRobotBicopter, simulated blimp and camera (stand-in)")
    results["P3 pickup"] = pickup(args.bins, args.seeds, args.workers)
    if args.sweep:
        print("[sitl] reported only, not part of the result")
        for n in range(2, 7):
            pickup(args.bins, args.seeds, args.workers, balloons=n, verbose=False)
        pickup(args.bins, args.seeds, args.workers, extra=("--wind", 0.15), verbose=False)
        pickup(args.bins, args.seeds, args.workers, sketch="DiffController", extra=("--differential", 1), verbose=False)
    for name, ok in results.items():
        print(f"[sitl] {name}: {'PASS' if ok else 'FAIL'}")
    passed = all(results.values())
    print("[demo] RESULT: " + ("PASS" if passed else "FAIL")
          + " (control code on a simulated blimp; the paper's flight results need the robots)")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
