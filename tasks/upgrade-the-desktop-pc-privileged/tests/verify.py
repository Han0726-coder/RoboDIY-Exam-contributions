"""Grade ordered service operations and the released assembly from the live record."""
import json
import math
import sys
from pathlib import Path
from statistics import median

PARTS=("cover","old_card","new_card","ssd","latch")
STAGES=["fasteners open","panel on mat","latch down","old card in tray","SSD in socket","SSD clipped","replacement latched","panel secured","done"]
TOL={"cam_open_deg":86,"cam_closed_deg":12,"mat_xy_mm":15,"mat_height_mm":1,"panel_xy_mm":2,"panel_height_mm":.8,
     "panel_tilt_deg":1,"panel_yaw_deg":2,"entry_deg":[20,25],"ssd_wrist_deg":3,"ssd_nose_mm":2,"ssd_flat_deg":1.5,"card_xyz_mm":[2,2,1],
     "card_tilt_deg":2,"clip_limit_N":30,"latch_limit_N":30,"board_limit_N":80,"force_window_s":.1,
     "floor_N":.02,"release_N":.005,"still_mps":.01,"still_radps":.2,"hold_s":1.}


def in_tray(r,sp):
    # Project all eight shroud corners, so a card resting across a rim fails.
    p=r["parts"]["old_card"]; w,x,y,z=p["quat_wxyz"]
    axes=((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
          (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),(2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))
    b=sp["bin"]; c=p["pos"]
    cx,cy,cz=[c[i]+axes[i][2]*.057 for i in range(3)]
    spans=[sum(abs(a)*h for a,h in zip(row,(.017,.075,.043))) for row in axes]
    return (abs(cx-b["center_xy"][0])+spans[0] <= b["inner"][0]/2 and
            abs(cy-b["center_xy"][1])+spans[1] <= b["inner"][1]/2 and
            b["floor_z"]-.001 <= cz-spans[2] < b["rim_z"] and not r["attached"] and
            r["contacts"].get("old_card|red tray",{}).get("F",0.)>.02 and
            not any("old_card" in k.split("|") and ("tool:" in k or "robot:" in k) and v["F"]>.005
                    for k,v in r["contacts"].items()))


def on_mat(r,sp):
    p=r["parts"]["cover"]["pos"]
    return (math.dist(p[:2],sp["cover"]["rest_xy"])<=.015 and abs(p[2]-sp["worktop_z"]-.0015)<=.001
            and r["cover_tilt_deg"]<=1 and not r["attached"])


def flat(r):
    return r["ssd_clipped"] and abs(r["ssd_angle_deg"])<=1.5 and math.dist(r["ssd_error_mm"],[0]*3)<=2


def home(r):
    return r["new_latched"] and all(abs(v)<=lim for v,lim in zip(r["new_error_mm"],(2,2,1))) and r["new_tilt_deg"]<=2 and r["latch_depth_mm"]<.8


def seated(r):
    return r["cover_xy_mm"]<=2 and abs(r["cover_z_mm"])<=.8 and r["cover_tilt_deg"]<=1 and r["cover_yaw_deg"]<=2


def closed(r):
    return r["cover_opened"] and r["cover_held"] and max(map(abs,r["screw_deg"]))<=12 and seated(r)


def verify(ep_dir):
    ep=Path(ep_dir)
    read=lambda n:json.loads((ep/n).read_text())
    sp=read("scene_spec.json"); audit=read("audit.json")
    rows=[json.loads(l) for l in (ep/"trace.jsonl").read_text().splitlines() if l.strip()]
    if not rows:
        return {"success":False,"predicates":{"trace":{"ok":False}},"stages":[{"name":k,"ok":False,"t":None} for k in STAGES],"tolerances":TOL}
    checks={}; stages=[]; start=0
    events=read("events.json")
    entered=next((e for e in events if e["kind"]=="ssd_entered"),{})
    entry=entered.get("angle_deg",-180)
    # A downward service hand must carry the angle in its tooling.
    wrist=0.
    for r in rows:
        if not any("ssd" in k.split("|") and ("tool:" in k or "robot:" in k) and v["F"]>.005
                   for k,v in r["contacts"].items()):
            continue
        w,x,y,z=r["hand_quat"]
        down=2*(x*x+y*y)/(w*w+x*x+y*y+z*z)-1
        wrist=max(wrist,math.degrees(math.acos(max(-1.,min(1.,down)))))
    sequence=[lambda r:r["cover_opened"] and min(r["screw_deg"])>=86,lambda r:on_mat(r,sp),
              lambda r:r["latch_down"],lambda r:r["old_out"] and in_tray(r,sp),
              lambda r:r["ssd_inserted"] and 20<=entry<=25 and wrist<=3.,flat,home,closed]
    clicks={3:"latch_down",5:"ssd_entered",6:"ssd_clipped",7:"card_home"}
    for i,(name,cond) in enumerate(zip(STAGES,sequence),1):
        # A click must occur after the previous operation. A persistent latch bit
        # alone would credit installing the replacement before clipping the SSD.
        previous=rows[start-1]["t"] if start else 0.
        click=previous
        if i in clicks:
            click=next((e["t"] for e in events if e["kind"]==clicks[i] and e["t"]>=previous-.0001),math.inf)
        if i==8:
            # Each fastener must be turned home over the seated panel, not beforehand over the open case.
            click=max(next((r["t"] for r in rows[start:] if r["screw_deg"][k]>12 and seated(r)),math.inf) for k in (0,1))
        index=next((j for j in range(start,len(rows)) if rows[j]["t"]>=click-.0001 and cond(rows[j])),None)
        stage={"name":name,"ok":index is not None,"t":rows[index]["t"] if index is not None else None}
        checks[f"{i:02d}_"+name.replace(" ","_")]={k:stage[k] for k in ("ok","t")}
        stages.append(stage); start=len(rows) if index is None else index+1
    fifth=checks["05_SSD_in_socket"]
    fifth.update(max_wrist_deg=round(wrist,3),entry_deg=entry)
    # The contact log adds the loads at all contact points, so a wedged tool reads far more than the arm pushes: the smaller
    # of that load and the net wrist force counts. The board alone keeps its contact load: the wrist cannot feel two jaws on it.
    peaks={}; contact={}
    top=lambda fs:max((median(fs[i-2:i+1]) for i in range(2,len(fs))),default=0.)
    for k in ("ssd","latch","new_card","case","m2 socket","slot","cooler"):
        fs=[r["vertical_load_N"].get(k,0.) for r in rows]
        contact[k]=top(fs); peaks[k]=contact[k] if k=="ssd" else top([min(f,r["wrist_N"]) for f,r in zip(fs,rows)])
    checks["09_load_limits"]={"ok":all(v<=(30 if k in ("ssd","latch") else 80) for k,v in peaks.items()),"peak_N":peaks,"peak_contact_N":contact,
                              "peak_wrist_N":top([r["wrist_N"] for r in rows])}
    drops=sorted({k for r in rows for k,v in r["contacts"].items() if "floor" in k.split("|") and any(p in k.split("|") for p in PARTS) and v["F"]>.02})
    checks["10_nothing_on_floor"]={"ok":not drops,"pairs":drops}
    win=[r for r in rows if r["t"]>=rows[-1]["t"]-1.-1e-4]
    def still(r):
        for k in PARTS:
            p=r["parts"][k]
            if math.hypot(*p["linvel"])>=.01 or math.hypot(*p["angvel"])>=.2: return False
        return not r["attached"] and not any(v["F"]>.005 and ("robot:" in k or "tool:" in k) and any(p in k.split("|") for p in PARTS) for k,v in r["contacts"].items())
    bad=next((r["t"] for r in win if not (in_tray(r,sp) and flat(r) and home(r) and closed(r) and still(r))),None)
    checks["11_released_still"]={"ok":bad is None and win[-1]["t"]-win[0]["t"]>=.9999,"first_violation":bad}
    parts=audit.get("parts",{}); joints=audit.get("joints_referencing_parts",[])
    checks["physics_integrity"]={"number":12,"ok":set(PARTS)==set(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled",True) for v in parts.values())
                                    and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success=all(v["ok"] for v in checks.values())
    stages.append({"name":"done","ok":success,"t":rows[-1]["t"] if success else None})
    return {"success":success,"predicates":checks,"stages":stages,"tolerances":TOL,"final_time_s":rows[-1]["t"]}


if __name__=="__main__":
    result=verify(sys.argv[1]); print(json.dumps(result,indent=2)); sys.exit(0 if result["success"] else 1)
