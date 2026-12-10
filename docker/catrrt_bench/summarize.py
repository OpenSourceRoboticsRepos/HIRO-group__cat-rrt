"""Summarise catrrt_bench CSV like Table II of the paper and print the result line."""
import sys
import pandas as pd

cols = ["planner", "objective", "scene", "trial", "success", "time", "pl", "n"] + [f"L{i}" for i in range(1, 9)]
df = pd.read_csv(sys.argv[1], names=cols)
pd.set_option("display.width", 200)
rows = []
for (sc, pl), g in df.groupby(["scene", "planner"], sort=False):
    ok = g[g.success == 1]
    r = {"scene": sc, "planner": pl, "S": f"{len(ok)}/{len(g)}",
         "T_s": round(ok.time.mean(), 1) if len(ok) else None,
         "PL_m": round(ok.pl.mean(), 2) if len(ok) else None}
    for i in range(1, 9):
        r[f"L{i}"] = round(ok[f"L{i}"].mean(), 1) if len(ok) else None
    rows.append(r)
t = pd.DataFrame(rows)
print("[demo] Summary (T, PL, per-link max penetration depth [mm] averaged over successful trials):")
print(t.to_string(index=False))
cat = df[df.planner == "ContactTRRTDuo"]
# PASS: CAT-RRT found at least one valid (exact) plan in every scene that was run
per_scene = cat.groupby("scene").success.sum()
ok = len(cat) > 0 and (per_scene > 0).all()
print(f"[demo] CAT-RRT successes: {int(cat.success.sum())}/{len(cat)} "
      + " ".join(f"scene{s}={int(v)}/{int((cat.scene == s).sum())}" for s, v in per_scene.items()))
print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
