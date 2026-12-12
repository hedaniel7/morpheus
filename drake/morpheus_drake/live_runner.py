"""Frozen live robot daemon & CLI for blind LLM-in-the-loop experiments in Drake.

The daemon keeps `DrakeRobotSession` hot in RAM, records every physics frame into a
continuous MP4 video, and serves ONLY the 7 honest robot tools over `/tmp/morpheus_live`
so a blind LLM operator has zero access to simulator ground truth.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from .mcp_backend import DrakeRobotSession

DEFAULT_DIR = Path("/tmp/morpheus_live")


def _atomic_write_json(path: Path, payload: dict) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload), encoding="utf-8")
    tmp.replace(path)


def _serve(args: argparse.Namespace) -> None:
    ipc = Path(args.dir)
    ipc.mkdir(parents=True, exist_ok=True)
    for f in ("ready", "cmd.json", "res.json", "look.jpg"):
        (ipc / f).unlink(missing_ok=True)

    sess = DrakeRobotSession(
        object_kind=args.object,
        object_xy=(args.x, args.y),
        mass=args.mass,
        friction=args.friction,
        record=args.video is not None,
        label=args.label or f"DRAKE LIVE LLM ({args.object})",
    )
    (ipc / "ready").write_text("ready\n", encoding="utf-8")
    print(f"[live_runner] READY ({args.object}, video={args.video})", flush=True)

    cmd_path = ipc / "cmd.json"
    res_path = ipc / "res.json"
    img_path = ipc / "look.jpg"

    while True:
        if not cmd_path.exists():
            time.sleep(0.05)
            continue
        try:
            req = json.loads(cmd_path.read_text(encoding="utf-8"))
        except Exception:
            time.sleep(0.02)
            continue
        cmd_path.unlink(missing_ok=True)

        op = req.get("op")
        try:
            if op == "look":
                jpeg, report = sess.look()
                img_path.write_bytes(jpeg)
                out = {"ok": True, "text": f"image: {img_path}\n{report}"}
            elif op == "pixel_to_table":
                out = {"ok": True, "text": sess.pixel_to_table(req["u"], req["v"])}
            elif op == "move_hand":
                out = {
                    "ok": True,
                    "text": sess.move_hand(
                        req["x"],
                        req["y"],
                        req["z"],
                        yaw_deg=req.get("yaw", 0.0),
                        pitch_deg=req.get("pitch", 15.0),
                        roll_deg=req.get("roll", 0.0),
                        seconds=req.get("seconds", 1.2),
                    ),
                }
            elif op == "thumb_across":
                out = {"ok": True, "text": sess.thumb_across()}
            elif op == "close_hand":
                out = {"ok": True, "text": sess.close_hand(current_limit=req.get("limit", 600.0))}
            elif op == "open_hand":
                out = {"ok": True, "text": sess.open_hand()}
            elif op == "reset":
                out = {"ok": True, "text": sess.reset()}
            elif op == "stop":
                if args.video is not None:
                    sess.save_video(Path(args.video))
                metrics = sess.eval_hidden_metrics()
                _atomic_write_json(res_path, {"ok": True, "metrics": metrics})
                print(f"[live_runner] STOPPED metrics={metrics}", flush=True)
                return
            else:
                out = {"ok": False, "text": f"unknown op: {op}"}
        except Exception as exc:
            out = {"ok": False, "text": f"error: {exc}"}

        _atomic_write_json(res_path, out)


def _send(ipc: Path, payload: dict, timeout: float = 120.0) -> dict:
    res_path = ipc / "res.json"
    cmd_path = ipc / "cmd.json"
    res_path.unlink(missing_ok=True)
    _atomic_write_json(cmd_path, payload)
    deadline = time.time() + timeout
    while time.time() < deadline:
        if res_path.exists():
            data = json.loads(res_path.read_text(encoding="utf-8"))
            res_path.unlink(missing_ok=True)
            return data
        time.sleep(0.05)
    raise TimeoutError(f"live_runner timed out waiting for {payload.get('op')}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--dir", type=Path, default=DEFAULT_DIR)
    sub = p.add_subparsers(dest="cmd", required=True)

    srv = sub.add_parser("serve")
    srv.add_argument("--object", choices=["cylinder", "mug", "ramekin"], default="mug")
    srv.add_argument("--x", type=float, default=0.45)
    srv.add_argument("--y", type=float, default=0.0)
    srv.add_argument("--mass", type=float, default=None)
    srv.add_argument("--friction", type=float, default=None)
    srv.add_argument("--label", type=str, default="")
    srv.add_argument("--video", type=Path, default=None)

    sub.add_parser("look")
    pix = sub.add_parser("pixel_to_table")
    pix.add_argument("u", type=float)
    pix.add_argument("v", type=float)

    mv = sub.add_parser("move_hand")
    mv.add_argument("x", type=float)
    mv.add_argument("y", type=float)
    mv.add_argument("z", type=float)
    mv.add_argument("--yaw", type=float, default=0.0)
    mv.add_argument("--pitch", type=float, default=15.0)
    mv.add_argument("--roll", type=float, default=0.0)
    mv.add_argument("--seconds", type=float, default=1.2)

    sub.add_parser("thumb_across")
    cl = sub.add_parser("close_hand")
    cl.add_argument("--limit", type=float, default=600.0)
    sub.add_parser("open_hand")
    sub.add_parser("reset")
    sub.add_parser("stop")

    args = p.parse_args()
    if args.cmd == "serve":
        _serve(args)
        return

    req: dict = {"op": args.cmd}
    if args.cmd == "pixel_to_table":
        req.update(u=args.u, v=args.v)
    elif args.cmd == "move_hand":
        req.update(
            x=args.x, y=args.y, z=args.z,
            yaw=args.yaw, pitch=args.pitch, roll=args.roll, seconds=args.seconds,
        )
    elif args.cmd == "close_hand":
        req.update(limit=args.limit)

    res = _send(args.dir, req)
    if args.cmd == "stop":
        print(json.dumps(res.get("metrics", {}), indent=2))
    else:
        print(res.get("text", ""))
    if not res.get("ok", True):
        sys.exit(1)


if __name__ == "__main__":
    main()
