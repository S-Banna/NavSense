#!/usr/bin/env python3
"""
Run RTAB-Map offline on one NavSense session: replay RGB + depth into ROS 2 and let RTAB-Map build the map.

  py run_rtabmap.py --session <sessions>/20261129_101500 [--config hub_config.json]
  py run_rtabmap.py --session <s> --stop      # ask a running build to shut down cleanly (writes the db)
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
OUT_REL = Path("slam") / "rtabmap"                 # <session>/slam/rtabmap/{map.db, run.pid, rtabmap.log}
SHELL_SCRIPT = HERE / "run_rtabmap_offline.sh"
STRIP_CR = "tr -d '\\r'"                            # makes the .sh immune to CRLF line endings
ROS_DEFAULTS = {"wsl_distro": "", "setup": "/opt/ros/jazzy/setup.bash",
                "workspace": "$HOME/navsense_ws", "maps_dir": "$HOME/maps"}
RT_DEFAULTS = {"detection_rate": 2, "extra_args": "", "replay_args": ""}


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


def preflight(s: Path):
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
        warns.append("no calibration/camera_info.yaml installed: cannot cross-check the focal length")

    meta = read_json(s / "depth" / "depth_meta.json") or {}
    df = meta.get("focal_px_used")
    if isinstance(df, (int, float)) and abs(df - focal) / focal > 0.02:
        errs.append(f"depth was made with focal {df:.1f} px but the yaml says {focal:.1f} px: rerun DA3 or fix the yaml")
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
def do_stop(session: Path, ros):
    pidfile = shlex.quote(ros_path(session / OUT_REL / "run.pid"))
    inner = (f'P=$(cat {pidfile} 2>/dev/null); '
             f'if [ -n "$P" ] && tr "\\0" " " < /proc/$P/cmdline 2>/dev/null | grep -qF {shlex.quote(ros_path(session))}; '
             f'then kill -INT "$P" && echo "stop signal sent to $P"; else echo "no running build found for this session"; fi')
    return subprocess.run(ros_cmd(ros, inner)).returncode


def do_viewer(session: Path, ros):
    db = session / OUT_REL / "map.db"
    if not db.is_file():
        say(f"no map yet: {db}")
        return 2
    inner = f'source {shlex.quote(ros["setup"])} >/dev/null 2>&1; rtabmap-databaseViewer {shlex.quote(ros_path(db))}'
    subprocess.Popen(ros_cmd(ros, inner), stdin=subprocess.DEVNULL)
    return 0


def do_run(session: Path, ros, rt, force):
    errs, warns = preflight(session)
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

    cmd = ros_cmd(ros, run_inner(ros, rt, session))
    set_stage(session, "running", started_utc=utc_now(), finished_utc=None, error=None)
    say("[rtabmap] launching in " + ("WSL" if IS_WINDOWS else "this Linux environment"))
    rc = subprocess.run(cmd, stdin=subprocess.DEVNULL).returncode

    db = session / OUT_REL / "map.db"
    if rc == 0 and db.is_file():
        set_stage(session, "done", finished_utc=utc_now(), error=None,
                  outputs={"db": "slam/rtabmap/map.db"}, db_bytes=db.stat().st_size)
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