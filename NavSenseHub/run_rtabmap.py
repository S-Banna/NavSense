#!/usr/bin/env python3
"""
Run RTAB-Map offline on one NavSense session: replay RGB-D, wheel ticks, and IMU into ROS 2,
fuse wheel/gyro odometry, and let RTAB-Map build the map.

  py run_rtabmap.py --session <sessions>/20261129_101500 [--config hub_config.json]
  py run_rtabmap.py --session <s> --stop      # SIGINT the replay + RTAB-Map, wait for the db to be written, kill what is left
  py run_rtabmap.py --session <s> --viewer    # open the finished map in rtabmap-databaseViewer
  py run_rtabmap.py --session <s> --force     # run even if the pre-flight checks fail

From Windows it runs ROS 2 inside WSL (wsl.exe); on Linux/WSL it runs bash directly. No ROS imports here.
Output: <session>/slam/rtabmap/map.db (+ rtabmap.log). The manifest stage "rtabmap_offline" is updated.
Exit code: 0 = map saved, 130 = stopped by the user, anything else = failure.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import struct
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
IS_WINDOWS = os.name == "nt"
IMG_EXTS = {".jpg", ".jpeg", ".png"}
STAGE = "rtabmap_offline"
OUT_REL = Path("slam") / "rtabmap"                 # <session>/slam/rtabmap/{map.db, rtabmap.log, stop}
SHELL_SCRIPT = HERE / "run_rtabmap_offline.sh"
STRIP_CR = "tr -d '\\r'"                            # makes the .sh immune to CRLF line endings
ROS_DEFAULTS = {"wsl_distro": "", "setup": "/opt/ros/jazzy/setup.bash",
                "workspace": "$HOME/navsense_ws", "maps_dir": "$HOME/maps"}
RT_DEFAULTS = {
    "detection_rate": 2,
    "extra_args": "",
    "replay_args": "",
    "viz": True,
    "sync_yaml": True,
    "wheel_calibration": "",
}


def say(msg):
    print(msg, flush=True)


def read_json(p):
    try:
        return json.loads(Path(p).read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return None


def utc_now():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def load_cfg(path):
    raw = read_json(path) if path and Path(path).is_file() else None
    raw = raw if isinstance(raw, dict) else {}
    ros = {**ROS_DEFAULTS, **{k: v for k, v in (raw.get("ros2") or {}).items() if v not in (None, "") or k == "wsl_distro"}}
    rt = {**RT_DEFAULTS, **(raw.get("rtabmap") or {})}
    wheel_cal = rt.get("wheel_calibration") or str(
        HERE.parent / "NavSenseLogger" / "calibration" / "wheel.json"
    )
    wheel_path = Path(wheel_cal).expanduser()
    if not wheel_path.is_absolute():
        base = Path(path).resolve().parent if path else HERE
        wheel_path = base / wheel_path
    rt["wheel_calibration"] = str(wheel_path.resolve())
    return ros, rt


# ---------------------------------------------------------------------------------------------- WSL plumbing
def ros_path(p: Path) -> str:
    s = str(Path(p).resolve())
    if not IS_WINDOWS:
        return s
    m = re.match(r"^([A-Za-z]):[\\/](.*)$", s)
    if not m:
        raise SystemExit(f"cannot map {s} into WSL (only drive-letter paths are supported)")
    return f"/mnt/{m.group(1).lower()}/" + m.group(2).replace("\\", "/")


def ros_cmd(ros, inner):
    if IS_WINDOWS:
        return ["wsl.exe"] + (["-d", ros["wsl_distro"]] if ros["wsl_distro"] else []) + ["-e", "bash", "-lc", inner]
    return ["bash", "-lc", inner]


def run_inner(ros, rt, session):
    rate = rt.get("detection_rate")
    args = ((f"--Rtabmap/DetectionRate {rate} " if rate not in (None, "") else "") + str(rt.get("extra_args") or "")).strip()
    return (f'export NAVSENSE_SETUP={shlex.quote(ros["setup"])} NAVSENSE_WS="{ros["workspace"]}" '
            f'NAVSENSE_MAPS="{ros["maps_dir"]}" RTABMAP_ARGS={shlex.quote(args)} '
            f'NAVSENSE_WHEEL_CAL={shlex.quote(ros_path(Path(rt["wheel_calibration"])))} '
            f'RTABMAP_VIZ={"1" if rt.get("viz") else "0"} '
            f'REPLAY_ARGS={shlex.quote(str(rt.get("replay_args") or ""))}; '
            f'bash <({STRIP_CR} < {shlex.quote(ros_path(SHELL_SCRIPT))}) {shlex.quote(ros_path(session))}')


# ---------------------------------------------------------------------------------------------- pre-flight
def scan(d: Path, exts):
    try:
        with os.scandir(d) as it:
            names = sorted(e.name for e in it if e.is_file() and os.path.splitext(e.name)[1].lower() in exts)
    except OSError:
        return 0, None
    return len(names), (d / names[0] if names else None)


def image_size(p):
    try:
        with open(p, "rb") as f:
            b = f.read(131072)
    except OSError:
        return None
    if b[:8] == b"\x89PNG\r\n\x1a\n":
        return struct.unpack(">II", b[16:24])
    if b[:2] == b"\xff\xd8":
        i = 2
        while i + 9 < len(b):
            if b[i] != 0xFF:
                i += 1
                continue
            m = b[i + 1]
            if m == 0xFF:
                i += 1
            elif m in (0xC0, 0xC1, 0xC2):
                h, w = struct.unpack(">HH", b[i + 5:i + 9])
                return w, h
            elif m in (0xD8, 0x01) or 0xD0 <= m <= 0xD7:
                i += 2
            else:
                i += 2 + struct.unpack(">H", b[i + 2:i + 4])[0]
    return None


def yaml_num(txt, key):
    m = re.search(rf"^\s*{re.escape(key)}\s*:\s*([-+0-9.eE]+)", txt, re.M)
    return float(m.group(1)) if m else None


def preflight(s: Path, configured_wheel_calibration: Path):
    """Return (errors, warnings). Guards against the mistakes that silently ruin a map."""
    errs, warns = [], []
    if not isinstance(read_json(s / "manifest.json"), dict):
        errs.append("no readable manifest.json: run step 1 (Manifest) first")
    nf, first = scan(s / "mav0" / "cam0" / "data", IMG_EXTS)
    nd, _ = scan(s / "depth", {".png"})
    if nf == 0:
        errs.append("no RGB frames in mav0/cam0/data")
    if nd < nf:
        errs.append(f"depth incomplete ({nd}/{nf}): run DA3 first")
    if not (s / "encoder.csv").is_file():
        errs.append("missing encoder.csv: wheel/IMU fusion requires recorded wheel counts")
    if not (s / "mav0" / "imu0" / "data.csv").is_file():
        errs.append("missing mav0/imu0/data.csv: run Prepare/export first")

    ypath = s / "orbslam3_phone.yaml"
    if not ypath.is_file():
        errs.append("no orbslam3_phone.yaml in the session (the replay node takes its intrinsics from it)")
        return errs, warns
    txt = ypath.read_text(encoding="utf-8", errors="replace")
    fx, fy, w, h = (yaml_num(txt, k) for k in ("Camera1.fx", "Camera1.fy", "Camera.width", "Camera.height"))
    if None in (fx, fy, w, h):
        errs.append("orbslam3_phone.yaml is missing Camera1.fx/fy or Camera.width/height")
        return errs, warns
    for key in ("Camera.fps", "Camera.RGB"):
        if yaml_num(txt, key) is None:
            warns.append(f"orbslam3_phone.yaml has no {key} (the replay node may read it): put it back")
    focal = (fx + fy) / 2

    if first is not None:
        sz = image_size(first)
        if sz and (sz[0], sz[1]) != (int(w), int(h)):
            errs.append(f"frames are {sz[0]}x{sz[1]} but the yaml says {int(w)}x{int(h)} "
                        f"(old rotated session, or the yaml belongs to another recording)")

    cal = s / "calibration" / "camera_info.yaml"
    if cal.is_file():
        t = cal.read_text(encoding="utf-8", errors="replace")
        k = re.search(r"camera_matrix:.*?data:\s*\[([^\]]+)\]", t, re.S)
        if k:
            v = [float(x) for x in k.group(1).split(",")]
            cfocal = (v[0] + v[4]) / 2
            if abs(cfocal - focal) / cfocal > 0.01:
                errs.append(f"yaml focal {focal:.1f} px differs from the installed calibration {cfocal:.1f} px "
                            f"(RTAB-Map would use the wrong geometry)")
    else:
        errs.append("missing calibration/camera_info.yaml: calibrated intrinsics are required for session replay")

    meta = read_json(s / "depth" / "depth_meta.json") or {}
    df = meta.get("focal_px_used")
    if isinstance(df, (int, float)) and abs(df - focal) / focal > 0.02:
        errs.append(f"depth was made with focal {df:.1f} px but the yaml says {focal:.1f} px: rerun DA3 or fix the yaml")

    wheel_file = s / "calibration" / "wheel.json"
    if not wheel_file.is_file():
        wheel_file = configured_wheel_calibration
        warns.append(f"using configured wheel calibration outside this session: {wheel_file}")
        manifest = read_json(s / "manifest.json") or {}
        wheel_status = ((manifest.get("calibration") or {}).get("wheel") or {}).get("status")
        if wheel_status != "calibrated":
            warns.append(
                "wheel calibration is not marked calibrated in this session; "
                "the encoder scale and track width need a taped-distance/turn test"
            )
    if not wheel_file.is_file():
        errs.append(f"wheel calibration JSON not found: {wheel_file}")
    else:
        wheel = read_json(wheel_file)
        if not isinstance(wheel, dict):
            errs.append(f"wheel calibration is not valid JSON: {wheel_file}")
        else:
            for key in ("m_per_pulse", "track_width_m"):
                value = wheel.get(key)
                if not isinstance(value, (int, float)) or value <= 0:
                    errs.append(f"wheel calibration {wheel_file} needs a positive {key}")
    return errs, warns


# ---------------------------------------------------------------------------------------------- manifest
def set_stage(session: Path, status, **fields):
    mp = session / "manifest.json"
    m = read_json(mp)
    if not isinstance(m, dict):
        return
    stages = m.setdefault("stages", {})
    st = stages.setdefault(STAGE, {})
    st["status"] = status
    st.update(fields)
    tmp = mp.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(m, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, mp)


# ---------------------------------------------------------------------------------------------- actions
# Patterns use the [x] trick so the shell running this script never matches itself.
STOP_SH = r"""
OUT=@OUT@
PAT_LAUNCH='ros2 launch [r]tabmap_launch'
PAT_NODES='[r]tabmap_slam/rtabmap|[r]tabmap_odom/rgbd_odometry|[r]tabmap_viz/rtabmap_viz|[r]obot_localization/ekf_node'
PAT_REPLAY='navsense_fusion[ /]session_replay'
PAT_FUSION='navsense_fusion[ /]offline_localization'
ALL="$PAT_LAUNCH|$PAT_NODES|$PAT_REPLAY|$PAT_FUSION"
if ! pgrep -f "$ALL" >/dev/null; then echo "[stop] nothing is running"; exit 0; fi
mkdir -p "$OUT"; touch "$OUT/stop"
echo "[stop] SIGINT to replay, localization, and RTAB-Map (RTAB-Map writes the map database on shutdown)"
pkill -INT -f "$PAT_REPLAY"
pkill -INT -f "$PAT_FUSION"
pkill -INT -f "$PAT_LAUNCH"
for _ in $(seq 1 90); do pgrep -f "$ALL" >/dev/null || break; sleep 1; done
if pgrep -f "$ALL" >/dev/null; then
  echo "[stop] still alive after 90 s: killing what is left (the map may be incomplete)"
  pkill -KILL -f "$ALL"
fi
echo "[stop] done"
"""


def stop_inner(session: Path):
    return STOP_SH.replace("@OUT@", shlex.quote(ros_path(session / OUT_REL)))


def do_stop(session: Path, ros):
    """Stop every RTAB-Map / replay process (one job at a time, so no per-session matching), then wait."""
    return subprocess.run(ros_cmd(ros, stop_inner(session)), stdin=subprocess.DEVNULL).returncode


def read_calibration(p: Path):
    t = p.read_text(encoding="utf-8", errors="replace")
    w, h = re.search(r"image_width:\s*(\d+)", t), re.search(r"image_height:\s*(\d+)", t)
    k = re.search(r"camera_matrix:.*?data:\s*\[([^\]]+)\]", t, re.S)
    d = re.search(r"distortion_coefficients:.*?data:\s*\[([^\]]+)\]", t, re.S)
    if not (w and h and k):
        return None
    kv = [float(x) for x in k.group(1).split(",")]
    dv = [float(x) for x in d.group(1).split(",")] if d else [0.0] * 5
    return {"Camera.width": int(w.group(1)), "Camera.height": int(h.group(1)),
            "Camera1.fx": kv[0], "Camera1.fy": kv[4], "Camera1.cx": kv[2], "Camera1.cy": kv[5],
            "Camera1.k1": dv[0], "Camera1.k2": dv[1], "Camera1.p1": dv[2], "Camera1.p2": dv[3]}


def sync_yaml(session: Path):
    """The receiver writes orbslam3_phone.yaml with PLACEHOLDER intrinsics. Copy the installed calibration's values in
    (the original is kept once as orbslam3_phone.yaml.bak) so the replay node publishes the same geometry DA3 used."""
    cal, yml = session / "calibration" / "camera_info.yaml", session / "orbslam3_phone.yaml"
    if not (cal.is_file() and yml.is_file()):
        return
    want = read_calibration(cal)
    if not want:
        return
    txt = new = yml.read_text(encoding="utf-8", errors="replace")
    changed = []
    for key, val in want.items():
        m = re.search(rf"^(\s*{re.escape(key)}\s*:\s*)([-+0-9.eE]+)", new, re.M)
        if not m or abs(float(m.group(2)) - val) <= 1e-4:
            continue
        text = str(int(val)) if key.startswith("Camera.") else f"{val:.9g}"
        new = new[:m.start(2)] + text + new[m.end(2):]
        changed.append(key)
    if changed:
        bak = yml.with_name(yml.name + ".bak")
        if not bak.exists():
            bak.write_text(txt, encoding="utf-8")
        yml.write_text(new, encoding="utf-8")
        say(f"[prep] orbslam3_phone.yaml: updated {', '.join(changed)} from calibration/camera_info.yaml (original kept as {bak.name})")


def do_viewer(session: Path, ros):
    db = session / OUT_REL / "map.db"
    if not db.is_file():
        say(f"no map yet: {db}")
        return 2
    inner = f'source {shlex.quote(ros["setup"])} >/dev/null 2>&1; rtabmap-databaseViewer {shlex.quote(ros_path(db))}'
    subprocess.Popen(ros_cmd(ros, inner), stdin=subprocess.DEVNULL)
    return 0


def do_run(session: Path, ros, rt, force):
    if rt.get("sync_yaml", True):
        try:
            sync_yaml(session)
        except Exception as e:  # noqa: BLE001
            say(f"[prep] could not sync orbslam3_phone.yaml: {e}")
    wheel_calibration = session / "calibration" / "wheel.json"
    if not wheel_calibration.is_file():
        wheel_calibration = Path(rt["wheel_calibration"])
    errs, warns = preflight(session, wheel_calibration)
    for w in warns:
        say(f"[preflight] warning: {w}")
    for e in errs:
        say(f"[preflight] ERROR: {e}")
    if errs and not force:
        say("[preflight] not starting (use --force to override)")
        return 2
    if not SHELL_SCRIPT.is_file():
        say(f"missing {SHELL_SCRIPT}")
        return 2

    rt["wheel_calibration"] = str(wheel_calibration.resolve())
    cmd = ros_cmd(ros, run_inner(ros, rt, session))
    set_stage(
        session,
        "running",
        started_utc=utc_now(),
        finished_utc=None,
        error=None,
        params={
            "odometry": "robot_localization EKF (wheel velocity + IMU yaw rate)",
            "wheel_calibration": str(wheel_calibration),
        },
    )
    say("[rtabmap] launching in " + ("WSL" if IS_WINDOWS else "this Linux environment"))
    rc = subprocess.run(cmd, stdin=subprocess.DEVNULL).returncode
    # safety net: whatever happened above, leave no ROS processes behind
    subprocess.run(ros_cmd(ros, stop_inner(session)), stdin=subprocess.DEVNULL)

    db = session / OUT_REL / "map.db"
    if rc == 0 and db.is_file():
        set_stage(session, "done", finished_utc=utc_now(), error=None,
                  outputs={"db": "slam/rtabmap/map.db"}, db_bytes=db.stat().st_size,
                  params={
                      "odometry": "robot_localization EKF (wheel velocity + IMU yaw rate)",
                      "wheel_calibration": str(wheel_calibration),
                  })
    elif rc == 130:
        set_stage(session, "failed", finished_utc=utc_now(), error="cancelled from the hub",
                  outputs={"db": "slam/rtabmap/map.db"} if db.is_file() else {})
    else:
        set_stage(session, "failed", finished_utc=utc_now(), error=f"exit code {rc}")
    return rc


def main():
    ap = argparse.ArgumentParser(description="NavSense: RTAB-Map offline mapping for one session")
    ap.add_argument("--session", required=True, type=Path)
    ap.add_argument("--config", type=Path, default=HERE / "hub_config.json")
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    s = a.session.resolve()
    if not s.is_dir():
        say(f"no such session folder: {s}")
        return 2
    ros, rt = load_cfg(a.config)
    if a.stop:
        return do_stop(s, ros)
    if a.viewer:
        return do_viewer(s, ros)
    return do_run(s, ros, rt, a.force)


if __name__ == "__main__":
    sys.exit(main())