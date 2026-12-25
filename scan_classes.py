"""
Quick class-code check for a delivery of LAS/LAZ files.

    python scan_classes.py "D:\\Deliveries\\ClientX"            # whole-folder summary
    python scan_classes.py "D:\\Deliveries\\ClientX" --per-file # also one line per file

Samples ~6 x 300k points per file (header-seek, so it takes seconds even for
multi-GB tiles) and prints each class code with its share of the sample, so you
can pick the ground class and fallback classes (e.g. road = 11) from what the
client actually delivered.  Rare classes can be missed: it is a sample, not a count.
"""
import argparse, glob, os
from collections import Counter

import laspy
import numpy as np

NAMES = {0: "Never classified", 1: "Unclassified", 2: "Ground", 3: "Low vegetation",
         4: "Medium vegetation", 5: "High vegetation", 6: "Building", 7: "Low point (noise)",
         8: "Reserved / Model key", 9: "Water", 10: "Rail", 11: "Road surface",
         12: "Reserved / Overlap", 13: "Wire - guard", 14: "Wire - conductor",
         15: "Transmission tower", 16: "Wire connector", 17: "Bridge deck", 18: "High noise"}


def sample_file(path, windows=6, per_window=300_000):
    counts = Counter()
    with laspy.open(path) as f:
        n = f.header.point_count
        for k in range(windows):
            f.seek(int(n * k / windows))
            pts = f.read_points(min(per_window, n))
            u, c = np.unique(pts.classification, return_counts=True)
            counts.update(dict(zip(u.tolist(), c.tolist())))
    return counts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--per-file", action="store_true")
    a = ap.parse_args()
    files = sorted({os.path.normcase(p): p for p in
                    glob.glob(os.path.join(a.folder, "*.la[sz]")) +
                    glob.glob(os.path.join(a.folder, "*.LA[SZ]"))}.values())
    if not files:
        raise SystemExit("No LAS/LAZ files found.")
    total = Counter()
    for p in files:
        c = sample_file(p)
        total.update(c)
        if a.per_file:
            s = sum(c.values())
            print(f"{os.path.basename(p)}: " +
                  ", ".join(f"{k}={v / s * 100:.0f}%" for k, v in sorted(c.items())))
    s = sum(total.values())
    print(f"\n{len(files)} file(s) sampled.  Class codes present:")
    for k in sorted(total):
        print(f"  {k:>3}  {NAMES.get(k, 'User defined'):<22} {total[k] / s * 100:6.2f}%")


if __name__ == "__main__":
    main()
