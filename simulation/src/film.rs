//! Offscreen RGB rendering, PNG/MP4 export via `ffmpeg`, and a minimal
//! zero-dependency 5×7 bitmap HUD banner for simulation demos.

use std::io::Write;
use std::path::Path;
use std::process::{Command as Process, Stdio};

use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;

use crate::Hand;

/// Saves a single RGB24 frame as a PNG via `ffmpeg`.
pub fn save_png(rgb: &[u8], width: u32, height: u32, path: &Path) {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    let mut child = Process::new("ffmpeg")
        .args([
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            &format!("{width}x{height}"),
            "-i",
            "-",
            "-frames:v",
            "1",
            path.to_str().unwrap(),
        ])
        .stdin(Stdio::piped())
        .spawn()
        .expect("could not start ffmpeg to save PNG");
    child.stdin.take().unwrap().write_all(rgb).unwrap();
    let status = child.wait().unwrap();
    assert!(status.success(), "ffmpeg PNG export exited with {status}");
}

/// Encodes RGB24 frames into an MP4 video via `ffmpeg`.
pub fn save_mp4(frames: &[Vec<u8>], width: u32, height: u32, fps: usize, path: &Path) {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    let mut child = Process::new("ffmpeg")
        .args([
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            &format!("{width}x{height}"),
            "-framerate",
            &fps.to_string(),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            path.to_str().unwrap(),
        ])
        .stdin(Stdio::piped())
        .spawn()
        .expect("could not start ffmpeg to save MP4");
    {
        let mut stdin = child.stdin.take().unwrap();
        for f in frames {
            stdin.write_all(f).expect("ffmpeg pipe closed");
        }
    }
    let status = child.wait().unwrap();
    assert!(status.success(), "ffmpeg MP4 export exited with {status}");
}

/// Combines RGB frames of equal size side-by-side into one wide strip.
pub fn hstack_frames(frames: &[&[u8]], width: usize, height: usize) -> Vec<u8> {
    let total_w = width * frames.len();
    let mut out = vec![0u8; total_w * height * 3];
    for (k, frame) in frames.iter().enumerate() {
        for row in 0..height {
            let src = row * width * 3;
            let dst = (row * total_w + k * width) * 3;
            out[dst..dst + width * 3].copy_from_slice(&frame[src..src + width * 3]);
        }
    }
    out
}

/// Renders one clean RGB frame from `camera` (for visual inspection).
pub fn render_rgb(hand: &mut Hand, camera: &str, width: u32, height: u32) -> Vec<u8> {
    let model = hand.data().model();
    let cam_id = model
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, camera)
        .unwrap_or_else(|| panic!("scene has no camera '{camera}'"));
    let mut r = MjRenderer::builder()
        .width(width)
        .height(height)
        .num_visual_internal_geom(500)
        .rgb(true)
        .depth(false)
        .camera(MjvCamera::new_fixed(cam_id))
        .build(model)
        .expect("could not initialize RGB renderer");
    r.sync_data(hand.data_mut()).unwrap();
    r.render().unwrap();
    r.rgb_flat().unwrap().to_vec()
}

/// Stamps a solid dark HUD banner, colored status stripe, and crisp bitmap
/// text onto the top of an RGB24 frame.
pub fn stamp_hud(
    rgb: &mut [u8],
    width: usize,
    height: usize,
    stripe: [u8; 3],
    line1: &str,
    line2: &str,
) {
    let scale = if width >= 600 { 2 } else { 1 };
    let banner_h = (28 * scale).min(height);
    let stripe_h = (3 * scale).min(banner_h);

    for row in 0..banner_h {
        for col in 0..width {
            let idx = (row * width + col) * 3;
            if row < stripe_h {
                rgb[idx] = stripe[0];
                rgb[idx + 1] = stripe[1];
                rgb[idx + 2] = stripe[2];
            } else {
                // Solid dark bar so re-stamping an outcome banner never leaves ghost text.
                rgb[idx] = 16;
                rgb[idx + 1] = 20;
                rgb[idx + 2] = 28;
            }
        }
    }
    draw_text(
        rgb,
        (width, height),
        (6 * scale, 6 * scale),
        scale,
        [255, 255, 255],
        line1,
    );
    draw_text(
        rgb,
        (width, height),
        (6 * scale, 16 * scale),
        scale,
        [220, 232, 245],
        line2,
    );
}

/// Creates a solid dark title / diagnosis card frame for video chapters.
pub fn title_card(width: usize, height: usize, accent: [u8; 3], lines: &[&str]) -> Vec<u8> {
    let mut rgb = vec![0u8; width * height * 3];
    for px in rgb.as_chunks_mut::<3>().0 {
        px[0] = 20;
        px[1] = 24;
        px[2] = 32;
    }
    for row in 0..8.min(height) {
        for col in 0..width {
            let idx = (row * width + col) * 3;
            rgb[idx] = accent[0];
            rgb[idx + 1] = accent[1];
            rgb[idx + 2] = accent[2];
        }
    }
    let scale = if width >= 600 { 2 } else { 1 };
    let mut y = 36 * scale;
    for (i, line) in lines.iter().enumerate() {
        let color = if i == 0 { accent } else { [235, 240, 248] };
        draw_text(&mut rgb, (width, height), (18 * scale, y), scale, color, line);
        y += 14 * scale;
    }
    rgb
}

fn draw_text(
    rgb: &mut [u8],
    (width, height): (usize, usize),
    (x0, y0): (usize, usize),
    scale: usize,
    color: [u8; 3],
    text: &str,
) {
    let mut x = x0;
    for ch in text.chars() {
        let glyph = glyph_5x7(ch.to_ascii_uppercase());
        for (gy, &bits) in glyph.iter().enumerate() {
            for gx in 0..5 {
                if (bits >> (4 - gx)) & 1 == 1 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            let px = x + gx * scale + sx;
                            let py = y0 + gy * scale + sy;
                            if px < width && py < height {
                                let idx = (py * width + px) * 3;
                                rgb[idx] = color[0];
                                rgb[idx + 1] = color[1];
                                rgb[idx + 2] = color[2];
                            }
                        }
                    }
                }
            }
        }
        x += 6 * scale;
    }
}

/// Minimal 5×7 bitmap font (uppercase letters, digits, punctuation) for zero-dep HUD text.
fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '|' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        '%' => [0x19, 0x19, 0x02, 0x04, 0x08, 0x13, 0x13],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '>' => [0x10, 0x08, 0x04, 0x02, 0x04, 0x08, 0x10],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        _ => [0x00; 7],
    }
}
