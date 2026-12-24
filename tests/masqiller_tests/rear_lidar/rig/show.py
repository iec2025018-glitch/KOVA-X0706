import sys, json, subprocess
out = subprocess.run([sys.executable, 'analyse.py', sys.argv[1]], capture_output=True, text=True)
print(out.stderr[-500:]) if out.returncode else None
for l in out.stdout.splitlines():
    r = json.loads(l)
    print(f"{r['v']:9s} w{r['w']:+.3f} ret {r['returns_pct']:3d}% self {r['self_hits']:5d} filt {r['self_removed_by_box']:5d} leak {r['self_leak']:3d} "
          f"ring {r['ring_from_edge']} hits {r['hits']} clear {r['clear_m']}")
