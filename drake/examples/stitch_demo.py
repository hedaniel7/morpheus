"""Stitch the live blind-LLM + Sim-to-Sim Drake experiment clips into one labeled MP4."""

from __future__ import annotations

import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

WIDTH, HEIGHT, FPS = 640, 534, 15


def _title_card_frames(title: str, subtitle: str, bullets: list[str], seconds: float = 2.5) -> list[np.ndarray]:
    img = Image.new("RGB", (WIDTH, HEIGHT), (16, 20, 28))
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, WIDTH, 6], fill=(46, 204, 113))
    draw.text((36, 90), title, fill=(245, 248, 255))
    draw.text((36, 125), subtitle, fill=(130, 215, 170))
    draw.line([(36, 155), (WIDTH - 36, 155)], fill=(55, 68, 86), width=2)
    y = 185
    for b in bullets:
        draw.text((40, y), f"- {b}", fill=(215, 224, 236))
        y += 32
    frame = np.asarray(img, dtype=np.uint8)
    return [frame] * int(round(seconds * FPS))


def _decode_mp4_frames(path: Path) -> list[np.ndarray]:
    cmd = [
        "ffmpeg", "-v", "error", "-i", str(path),
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-",
    ]
    raw = subprocess.check_output(cmd)
    n_bytes = WIDTH * HEIGHT * 3
    count = len(raw) // n_bytes
    return [
        np.frombuffer(raw[i * n_bytes : (i + 1) * n_bytes], dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
        for i in range(count)
    ]


def stitch_chapters(chapters: list[tuple[Path, str, str, list[str]]], out_mp4: Path, out_sheet: Path) -> None:
    all_frames: list[np.ndarray] = []
    sheet_tiles: list[Image.Image] = []

    for clip_path, title, subtitle, bullets in chapters:
        if not clip_path.is_file():
            continue
        all_frames.extend(_title_card_frames(title, subtitle, bullets))
        clip_frames = _decode_mp4_frames(clip_path)
        all_frames.extend(clip_frames)
        # Pick 3 representative frames per chapter (start, mid, final hold) for visual check.
        if len(clip_frames) >= 3:
            for idx in (len(clip_frames) // 5, len(clip_frames) * 3 // 5, len(clip_frames) - 1):
                sheet_tiles.append(Image.fromarray(clip_frames[idx]).resize((426, 356)))

    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        "ffmpeg", "-y", "-f", "rawvideo", "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24", "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS),
        "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", str(out_mp4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
    assert proc.stdin is not None
    for fr in all_frames:
        proc.stdin.write(fr.tobytes())
    proc.stdin.close()
    proc.wait()

    if sheet_tiles:
        cols = 3
        rows = (len(sheet_tiles) + cols - 1) // cols
        sheet = Image.new("RGB", (cols * 426, rows * 356), (16, 20, 28))
        for i, tile in enumerate(sheet_tiles):
            sheet.paste(tile, ((i % cols) * 426, (i // cols) * 356))
        sheet.save(out_sheet)
    print(f"Stitched {len(all_frames)} frames ({len(all_frames)/FPS:.1f}s) -> {out_mp4}")
    print(f"Contact sheet -> {out_sheet}")


if __name__ == "__main__":
    demos = Path(".demos")
    chapters = [
        (
            demos / "exp1a_blind_mug.mp4",
            "CHAPTER 1: BLIND LLM ON REAL SCANNED YELLOW MUG",
            "Zero ground truth  |  Camera RGB-D + Servo Currents ONLY",
            [
                "Frozen 7-tool CLI on 6-DOF reBot B601-RS + 5-finger Aero Hand",
                "Attempts 1-2 failed -> LLM measured its own palm with pixel_to_table",
                "Attempt 3: +11.2 cm lift, +10 cm carry, 17.6 deg tilt, 2.36 mm max pen",
            ],
        ),
        (
            demos / "exp1b_heavy_mug.mp4",
            "CHAPTER 2: HEAVY & SLIPPERY MUG (0.85 kg, mu = 0.22)",
            "Fresh blind LLM reads LEARNINGS.md  |  Starts gentle (--limit 500)",
            [
                "Attempts 1-2: fingers pushed slippery mug +3.1 cm (no +y backstop)",
                "LLM invented a -45 deg wrist roll so thumb acts as a backstop",
                "Attempt 3: +13.7 cm lift, 2.8 deg upright (!), 2.86 mm max pen",
            ],
        ),
        (
            demos / "exp2_blind_ramekin.mp4",
            "CHAPTER 3: 43 mm CERAMIC RAMEKIN (REAL 6-DOF ARM)",
            "Replaces old floating-hand 1-finger glitch with real overhead grasp",
            [
                "Attempt 1 (pitch=55, roll=-90): fingers curled +4.1 cm above low rim",
                "Attempt 2 (pitch=45, roll=-80): lowered thumb backstop + 3/4 fingers",
                "Result: +14.6 cm lift, +8 cm carry, 2.01 mm max pen (zero clipping)",
            ],
        ),
    ]
    if (demos / "exp3_sim2sim_claude.mp4").is_file():
        chapters.append(
            (
                demos / "exp3_sim2sim_claude.mp4",
                "CHAPTER 4: SIM-TO-SIM (MUJOCO 5-WORLD DREAM -> DRAKE)",
                "Zero-shot transfer of arm-mujoco CEM dream grasp (roll=-29.5 deg)",
                [
                    "Fragile 1-world MuJoCo grasp failed in Drake (-0.1 cm)",
                    "Robust 5-world MuJoCo dream transferred 1:1 to Drake hydroelastic!",
                    "Result: +16.3 cm lift, 16.1 deg tilt, 3.02 mm max pen (zero re-tuning)",
                ],
            )
        )
    stitch_chapters(
        chapters,
        demos / "live_llm_arm_experiments.mp4",
        demos / "live_llm_experiments_sheet.png",
    )
