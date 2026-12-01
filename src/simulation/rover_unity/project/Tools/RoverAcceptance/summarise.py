import json
import sys

d = json.load(open(sys.argv[1]))
for s in d["scenarios"]:
    bad = [
        f"{k}={v['v']:.3g} (lim {v['lim']})"
        for k, v in s.items()
        if isinstance(v, dict) and not v["ok"]
    ]
    print(f"{s['name']:18s} {'PASS' if s['pass'] else 'FAIL'}  " + "  ".join(bad))
