#!/usr/bin/env bash
# Check a tool design with the same printer the tool station uses (CPU only; free: it is not one of
# the episode's prints).
#   ./print_check.sh designs/<name>
# Writes designs/<name>/printer_report/ (report.json, render.png, part STL files) and prints the verdict.
set -u
D="${1:?usage: ./print_check.sh designs/<name>}"
PY=${ROBODIY_PRINTER_PY:-/opt/robodiy/printer-venv/bin/python}
PRINTER=${ROBODIY_PRINTER:-/opt/robodiy/printer/printer.py}
OUT="$D/printer_report"; rm -rf "$OUT"
ERR=$(mktemp); "$PY" "$PRINTER" check "$D" --out "$OUT" 2>"$ERR" | tail -1
if [ ! -f "$OUT/report.json" ]; then       # an open mesh stops the printer (it would need networkx to close it)
  if grep -q networkx "$ERR"; then echo "FAIL watertight_manifold: the mesh is not closed. It has open edges, or bodies that only touch: let them overlap and join them into one"
  else echo "the printer stopped: $(grep -v '^ ' "$ERR" | tail -1)"; fi
fi; rm -f "$ERR"
"$PY" - "$D/design.json" <<'PYEOF'
import json, sys
try:                                     # places need three numbers: the printer's own message for this does not name the field
    s = json.load(open(sys.argv[1])); v = s.get("vacuum_cup") or {"center_mm": [0, 0, 0]}
    for k, x in (("tcp_mm", s.get("tcp_mm")), ("vacuum_cup.center_mm", v.get("center_mm"))):
        if not (isinstance(x, list) and len(x) == 3 and all(isinstance(n, (int, float)) for n in x)):
            print(f"design.json: {k} has to be three numbers, [x, y, z] in millimetres")
except Exception as e:
    print("design.json cannot be read:", e)
PYEOF
"$PY" - "$OUT/report.json" "$(cd "$(dirname "$0")" && pwd)" <<'PYEOF'
import json, sys
try:
    r = json.load(open(sys.argv[1]))
except Exception as e:
    print("ERROR: no printer report:", e); sys.exit(1)
try:                                     # does the tool come out of this episode's tool station? (the station checks it too)
    sys.path.insert(0, sys.argv[2])
    import robot_client
    station = robot_client.connect(wait_s=5, busy_s=5).spec().get("tool_station")
    lim = station["max_reach_mm"] if station else None
    (x0, y0, _), (x1, y1, _) = r["properties"]["bbox_mm"]; pair = r["design"]["mount"] == "finger_pair"
    got = {"x": round(max(-x0, x1), 1), "y": round(max(-y0, y1) + (40.0 if pair else 0.0), 1)}
    ok = lim is None or got["x"] <= lim["x"] and got["y"] <= lim["y"]
    if lim: r["checks"]["fits_station"] = {"ok": ok, "reach_mm": got, "max_reach_mm": lim, "rule": "from the hand's axis to each side" + (", fingers open" if pair else "")}
    r["ok"] = bool(r["ok"] and ok)
except robot_client.RobotError:
    print("NOT CHECKED fits_station: the robot service is busy or not up yet; compare bbox_mm with max_reach_mm in ./robot spec (tool_station)")
except Exception:                        # no report of the properties: it failed the checks below
    pass
if r.get("error"):
    print("ERROR:", r["error"])
for k, v in r.get("checks", {}).items():
    print(("PASS " if v.get("ok") else "FAIL ") + k + ": " + json.dumps({kk: vv for kk, vv in v.items() if kk != "ok"})[:220])
print("properties:", json.dumps(r.get("properties", {}))[:600])
print("collision:", json.dumps(r.get("collision", {})))
print("printable" if r.get("ok") else "NOT printable")
PYEOF
echo "render: $OUT/render.png"
