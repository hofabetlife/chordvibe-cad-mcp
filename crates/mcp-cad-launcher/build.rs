//! Build script that embeds a crisp MCP-CAD Studio icon into the Windows executable
//! (dark rounded tile + cyan isometric 3D cube matching `index.html` favicon).
//! Zero external dependencies; gracefully skips on non-Windows or if `rc.exe` is unavailable.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    let ico_path = out_dir.join("app.ico");
    let rc_path = out_dir.join("app.rc");
    let res_path = out_dir.join("app.res");

    let ico_bytes = build_studio_ico();
    if fs::write(&ico_path, ico_bytes).is_err() {
        return;
    }

    let rc_content = "1 ICON \"app.ico\"\r\n";
    if fs::write(&rc_path, rc_content).is_err() {
        return;
    }

    let Some(rc_exe) = find_rc_exe() else {
        return;
    };

    let status = Command::new(rc_exe)
        .current_dir(&out_dir)
        .args(["/nologo", "/fo", "app.res", "app.rc"])
        .status();

    if let Ok(s) = status {
        if s.success() && res_path.exists() {
            println!("cargo:rustc-link-arg={}", res_path.display());
        }
    }
}

fn find_rc_exe() -> Option<PathBuf> {
    if let Ok(path) = env::var("RC_EXE") {
        let p = PathBuf::from(path);
        if p.is_file() {
            return Some(p);
        }
    }
    let kits_bin = Path::new(r"C:\Program Files (x86)\Windows Kits\10\bin");
    if let Ok(entries) = fs::read_dir(kits_bin) {
        let mut candidates: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path().join("x64").join("rc.exe"))
            .filter(|p| p.is_file())
            .collect();
        candidates.sort();
        if let Some(latest) = candidates.pop() {
            return Some(latest);
        }
    }
    // Fall back to PATH
    if Command::new("rc.exe").arg("/?").output().is_ok() {
        return Some(PathBuf::from("rc.exe"));
    }
    None
}

fn build_studio_ico() -> Vec<u8> {
    let png64 = encode_png(64, 64, &render_icon_rgba(64));
    let png32 = encode_png(32, 32, &render_icon_rgba(32));
    let images: [(u8, &[u8]); 2] = [(64, &png64), (32, &png32)];

    let mut ico = Vec::new();
    // ICONDIR (6 bytes)
    ico.extend_from_slice(&0u16.to_le_bytes()); // reserved
    ico.extend_from_slice(&1u16.to_le_bytes()); // type = icon
    ico.extend_from_slice(&(images.len() as u16).to_le_bytes());

    let mut offset = 6u32 + (images.len() as u32) * 16u32;
    for (dim, png) in &images {
        ico.push(*dim); // width
        ico.push(*dim); // height
        ico.push(0); // color count
        ico.push(0); // reserved
        ico.extend_from_slice(&1u16.to_le_bytes()); // color planes
        ico.extend_from_slice(&32u16.to_le_bytes()); // bits per pixel
        ico.extend_from_slice(&(png.len() as u32).to_le_bytes());
        ico.extend_from_slice(&offset.to_le_bytes());
        offset += png.len() as u32;
    }
    for (_, png) in &images {
        ico.extend_from_slice(png);
    }
    ico
}

fn render_icon_rgba(size: u32) -> Vec<u8> {
    let mut pixels = vec![0u8; (size * size * 4) as usize];
    let s = size as f32;

    for y in 0..size {
        for x in 0..size {
            // Normalized coordinates in [0, 1]
            let u = (x as f32 + 0.5) / s;
            let v = (y as f32 + 0.5) / s;

            // Rounded square SDF centered at (0.5, 0.5), half-size 0.45, radius 0.16
            let qx = (u - 0.5).abs() - 0.29;
            let qy = (v - 0.5).abs() - 0.29;
            let outside = (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt();
            let inside = qx.max(qy).min(0.0);
            let sd_bg = outside + inside - 0.16;

            let aa = 1.5 / s;
            let bg_alpha = smoothstep(aa, -aa, sd_bg);
            if bg_alpha <= 0.0 {
                continue;
            }

            // Deep slate gradient background (#0f172a -> #1e293b)
            let grad = ((1.0 - v) * 0.6 + (1.0 - u) * 0.4).clamp(0.0, 1.0);
            let mut r = 13.0 + grad * 20.0;
            let mut g = 21.0 + grad * 30.0;
            let mut b = 38.0 + grad * 46.0;

            // Subtle cyan rim highlight
            let border = (1.0 - (sd_bg.abs() / (0.025 + aa)).clamp(0.0, 1.0)) * 0.45;
            r = lerp(r, 56.0, border);
            g = lerp(g, 189.0, border);
            b = lerp(b, 248.0, border);

            // Isometric 3D cube vertices in [0, 1]^2
            let cx = 0.5;
            let cy = 0.5;
            let rad = 0.27;
            let dx = rad * 0.866;
            let dy = rad * 0.5;

            let top = (cx, cy - rad);
            let tr = (cx + dx, cy - dy);
            let br = (cx + dx, cy + dy);
            let bot = (cx, cy + rad);
            let bl = (cx - dx, cy + dy);
            let tl = (cx - dx, cy - dy);
            let mid = (cx, cy);

            // Fill 3 isometric cube faces with soft shading
            if point_in_quad((u, v), top, tr, mid, tl) {
                // Top face (bright sky cyan)
                r = lerp(r, 56.0, 0.32);
                g = lerp(g, 189.0, 0.32);
                b = lerp(b, 248.0, 0.32);
            } else if point_in_quad((u, v), tl, mid, bot, bl) {
                // Left face (medium blue)
                r = lerp(r, 14.0, 0.36);
                g = lerp(g, 165.0, 0.36);
                b = lerp(b, 233.0, 0.36);
            } else if point_in_quad((u, v), mid, tr, br, bot) {
                // Right face (deeper indigo-cyan)
                r = lerp(r, 2.0, 0.38);
                g = lerp(g, 132.0, 0.38);
                b = lerp(b, 199.0, 0.38);
            }

            // Crisp wireframe edges of the isometric cube
            let edges = [
                (top, tr),
                (tr, br),
                (br, bot),
                (bot, bl),
                (bl, tl),
                (tl, top),
                (tl, mid),
                (tr, mid),
                (mid, bot),
            ];
            let mut min_d = f32::MAX;
            for (p0, p1) in edges {
                min_d = min_d.min(dist_to_segment((u, v), p0, p1));
            }
            let stroke_w = 0.026;
            let line_alpha = smoothstep(stroke_w + aa, stroke_w - aa, min_d);
            if line_alpha > 0.0 {
                r = lerp(r, 125.0, line_alpha);
                g = lerp(g, 211.0, line_alpha);
                b = lerp(b, 252.0, line_alpha);
            }

            let idx = ((y * size + x) * 4) as usize;
            pixels[idx] = r.round().clamp(0.0, 255.0) as u8;
            pixels[idx + 1] = g.round().clamp(0.0, 255.0) as u8;
            pixels[idx + 2] = b.round().clamp(0.0, 255.0) as u8;
            pixels[idx + 3] = (bg_alpha * 255.0).round().clamp(0.0, 255.0) as u8;
        }
    }
    pixels
}

fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn dist_to_segment(p: (f32, f32), a: (f32, f32), b: (f32, f32)) -> f32 {
    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let apx = p.0 - a.0;
    let apy = p.1 - a.1;
    let len2 = abx * abx + aby * aby;
    let t = if len2 > 0.0 {
        ((apx * abx + apy * aby) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let cx = a.0 + abx * t;
    let cy = a.1 + aby * t;
    ((p.0 - cx).powi(2) + (p.1 - cy).powi(2)).sqrt()
}

fn cross(o: (f32, f32), a: (f32, f32), b: (f32, f32)) -> f32 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

fn point_in_quad(
    p: (f32, f32),
    a: (f32, f32),
    b: (f32, f32),
    c: (f32, f32),
    d: (f32, f32),
) -> bool {
    let c1 = cross(a, b, p);
    let c2 = cross(b, c, p);
    let c3 = cross(c, d, p);
    let c4 = cross(d, a, p);
    let has_neg = (c1 < 0.0) || (c2 < 0.0) || (c3 < 0.0) || (c4 < 0.0);
    let has_pos = (c1 > 0.0) || (c2 > 0.0) || (c3 > 0.0) || (c4 > 0.0);
    !(has_neg && has_pos)
}

fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]); // PNG signature

    // IHDR
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(6); // RGBA
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(0); // interlace
    write_png_chunk(&mut out, b"IHDR", &ihdr);

    // Raw scanlines (filter byte 0 per row)
    let stride = (width * 4) as usize;
    let mut raw = Vec::with_capacity((stride + 1) * height as usize);
    for y in 0..height as usize {
        raw.push(0);
        raw.extend_from_slice(&rgba[y * stride..(y + 1) * stride]);
    }

    // Valid zlib stream using uncompressed DEFLATE blocks (zero external deps)
    let mut zlib = Vec::with_capacity(raw.len() + 32);
    zlib.push(0x78); // CMF
    zlib.push(0x01); // FLG
    let mut pos = 0;
    while pos < raw.len() {
        let end = (pos + 65535).min(raw.len());
        let is_final = end == raw.len();
        let len = (end - pos) as u16;
        zlib.push(if is_final { 0x01 } else { 0x00 });
        zlib.extend_from_slice(&len.to_le_bytes());
        zlib.extend_from_slice(&(!len).to_le_bytes());
        zlib.extend_from_slice(&raw[pos..end]);
        pos = end;
    }
    zlib.extend_from_slice(&adler32(&raw).to_be_bytes());

    write_png_chunk(&mut out, b"IDAT", &zlib);
    write_png_chunk(&mut out, b"IEND", &[]);
    out
}

fn write_png_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let crc = crc32_two(kind, data);
    out.extend_from_slice(&crc.to_be_bytes());
}

fn crc32_two(a: &[u8], b: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in a.iter().chain(b.iter()) {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn adler32(data: &[u8]) -> u32 {
    let mut s1 = 1u32;
    let mut s2 = 0u32;
    for &b in data {
        s1 = (s1 + b as u32) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    (s2 << 16) | s1
}
