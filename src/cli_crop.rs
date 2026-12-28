//! Pure-Rust image cropping, upscaling, and normalized coordinate grid overlay
//! for `partup mcp` and `partup session` (`crop_image`, #269).
//!
//! Zero external runtime dependencies — decodes PNG, JPEG, and WebP in-process
//! and encodes output PNGs with safe bounds clamping and decompression-bomb limits.

use crate::cli_session::{InlineImage, SessionReply, validate_output_paths};
use crate::{diagnostics, output};
use base64::Engine as _;
use image::{
    DynamicImage, ImageDecoder, ImageEncoder, ImageFormat, ImageReader, Limits, Rgba, RgbaImage,
    codecs::png::PngEncoder, imageops::FilterType,
};
use serde_json::{Map, Value, json};
use std::{
    fs::File,
    io::{Cursor, Read},
    path::{Path, PathBuf},
};

const MAX_IMAGE_FILE_BYTES: u64 = 64 * 1024 * 1024;
const MAX_DECODE_DIM: u32 = 16_384;
const MAX_DECODE_ALLOC_BYTES: u64 = 256 * 1024 * 1024;
const MAX_OUTPUT_PIXELS: u64 = 16_000_000;
const MIN_SCALE: f64 = 0.25;
const MAX_SCALE: f64 = 4.0;

fn crop_usage(msg: impl Into<String>) -> SessionReply {
    SessionReply {
        payload: json!({
            "ok": false,
            "op": "crop_image",
            "warnings": [],
            "errors": [{
                "file": Value::Null,
                "code": "E_USAGE",
                "message": msg.into(),
                "line": Value::Null,
                "column": Value::Null,
            }],
        }),
        images: Vec::new(),
    }
}

fn crop_error(path: &Path, code: &str, msg: impl ToString) -> SessionReply {
    SessionReply {
        payload: json!({
            "ok": false,
            "op": "crop_image",
            "warnings": [],
            "errors": diagnostics::diagnostic(path, code, msg),
        }),
        images: Vec::new(),
    }
}

fn parse_opt_str<'a>(map: &'a Map<String, Value>, key: &str) -> Result<Option<&'a str>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.as_str())),
        Some(_) => Err(format!("'{key}' must be a string")),
    }
}

fn parse_opt_bool(map: &Map<String, Value>, key: &str) -> Result<Option<bool>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(b)) => Ok(Some(*b)),
        Some(_) => Err(format!("'{key}' must be a boolean")),
    }
}

fn parse_opt_f64(map: &Map<String, Value>, key: &str) -> Result<Option<f64>, String> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_f64()
            .filter(|n| n.is_finite())
            .map(Some)
            .ok_or_else(|| format!("'{key}' must be a finite number")),
    }
}

fn parse_box_f64(val: &Value, key: &str) -> Result<[f64; 4], String> {
    let Some(arr) = val.as_array() else {
        return Err(format!(
            "'{key}' must be a 4-element array [x0, y0, x1, y1]"
        ));
    };
    if arr.len() != 4 {
        return Err(format!(
            "'{key}' must have exactly 4 elements [x0, y0, x1, y1]"
        ));
    }
    let mut out = [0.0; 4];
    for (slot, item) in out.iter_mut().zip(arr) {
        let Some(v) = item.as_f64().filter(|n| n.is_finite()) else {
            return Err(format!("'{key}' elements must be finite numbers"));
        };
        *slot = v;
    }
    Ok(out)
}

fn parse_box_u32(val: &Value, key: &str) -> Result<[u32; 4], String> {
    let Some(arr) = val.as_array() else {
        return Err(format!(
            "'{key}' must be a 4-element integer array [x0, y0, x1, y1]"
        ));
    };
    if arr.len() != 4 {
        return Err(format!(
            "'{key}' must have exactly 4 elements [x0, y0, x1, y1]"
        ));
    }
    let mut out = [0u32; 4];
    for (slot, item) in out.iter_mut().zip(arr) {
        let Some(n) = item.as_u64().and_then(|v| u32::try_from(v).ok()) else {
            return Err(format!("'{key}' elements must be non-negative integers"));
        };
        *slot = n;
    }
    Ok(out)
}

fn read_bounded_bytes(path: &Path) -> Result<Vec<u8>, String> {
    // Check regular-file metadata BEFORE opening so a Unix FIFO / named pipe cannot block File::open.
    let pre_meta =
        std::fs::metadata(path).map_err(|e| format!("cannot stat '{}': {e}", path.display()))?;
    if !pre_meta.is_file() {
        return Err(format!("'{}' is not a regular file", path.display()));
    }
    if pre_meta.len() > MAX_IMAGE_FILE_BYTES {
        return Err(format!(
            "image '{}' is {} bytes, exceeding limit of {} bytes",
            path.display(),
            pre_meta.len(),
            MAX_IMAGE_FILE_BYTES
        ));
    }
    let file = File::open(path).map_err(|e| format!("cannot open '{}': {e}", path.display()))?;
    let meta = file
        .metadata()
        .map_err(|e| format!("cannot stat '{}': {e}", path.display()))?;
    if !meta.is_file() {
        return Err(format!("'{}' is not a regular file", path.display()));
    }
    if meta.len() > MAX_IMAGE_FILE_BYTES {
        return Err(format!(
            "image '{}' is {} bytes, exceeding limit of {} bytes",
            path.display(),
            meta.len(),
            MAX_IMAGE_FILE_BYTES
        ));
    }
    let mut buf = Vec::with_capacity((meta.len() as usize).min(1024 * 1024));
    file.take(MAX_IMAGE_FILE_BYTES + 1)
        .read_to_end(&mut buf)
        .map_err(|e| format!("cannot read '{}': {e}", path.display()))?;
    if buf.len() as u64 > MAX_IMAGE_FILE_BYTES {
        return Err(format!(
            "image '{}' exceeds limit of {} bytes",
            path.display(),
            MAX_IMAGE_FILE_BYTES
        ));
    }
    Ok(buf)
}

fn decode_image_bytes(bytes: &[u8]) -> Result<(DynamicImage, &'static str), String> {
    let reader = ImageReader::new(Cursor::new(bytes))
        .with_guessed_format()
        .map_err(|e| format!("failed to detect image format: {e}"))?;
    let format = reader.format().ok_or_else(|| {
        "unsupported or unrecognized image format (expected PNG, JPEG, or WebP)".to_owned()
    })?;
    let format_name = match format {
        ImageFormat::Png => "png",
        ImageFormat::Jpeg => "jpeg",
        ImageFormat::WebP => "webp",
        other => {
            return Err(format!(
                "unsupported image format '{other:?}' (expected PNG, JPEG, or WebP)"
            ));
        }
    };
    let mut limits = Limits::default();
    limits.max_image_width = Some(MAX_DECODE_DIM);
    limits.max_image_height = Some(MAX_DECODE_DIM);
    limits.max_alloc = Some(MAX_DECODE_ALLOC_BYTES);
    let mut reader = ImageReader::with_format(Cursor::new(bytes), format);
    reader.limits(limits);
    let decoder = reader
        .into_decoder()
        .map_err(|e| format!("failed to initialize {format_name} decoder: {e}"))?;
    let (w, h) = decoder.dimensions();
    if w == 0 || h == 0 {
        return Err("image has zero width or height".into());
    }
    if u64::from(w) * u64::from(h) > 64_000_000 {
        return Err(format!(
            "image dimensions {w}x{h} exceed maximum supported 64 megapixels"
        ));
    }
    let img = DynamicImage::from_decoder(decoder)
        .map_err(|e| format!("failed to decode {format_name} image: {e}"))?;
    Ok((img, format_name))
}

/// Resolve the crop rectangle `[x0, y0, x1, y1]` in pixel coordinates with safe bounds clamping.
fn resolve_crop_box(obj: &Map<String, Value>, src_w: u32, src_h: u32) -> Result<[u32; 4], String> {
    let has_norm = obj.get("box_norm").is_some_and(|v| !v.is_null());
    let has_px = obj.get("box_px").is_some_and(|v| !v.is_null());
    let has_quad = obj.get("quadrant").is_some_and(|v| !v.is_null());
    let selector_count = usize::from(has_norm) + usize::from(has_px) + usize::from(has_quad);
    if selector_count > 1 {
        return Err("specify at most one of 'box_norm', 'box_px', or 'quadrant'".into());
    }

    if has_norm {
        let [nx0, ny0, nx1, ny1] = parse_box_f64(&obj["box_norm"], "box_norm")?;
        if nx0 >= nx1 || ny0 >= ny1 {
            return Err("'box_norm' requires x0 < x1 and y0 < y1".into());
        }
        if nx1 <= 0.0 || ny1 <= 0.0 || nx0 >= 1.0 || ny0 >= 1.0 {
            return Err("'box_norm' must overlap [0.0, 1.0]".into());
        }
        let cx0 = nx0.clamp(0.0, 1.0);
        let cy0 = ny0.clamp(0.0, 1.0);
        let cx1 = nx1.clamp(0.0, 1.0);
        let cy1 = ny1.clamp(0.0, 1.0);
        let x0 = ((cx0 * src_w as f64).floor() as u32).min(src_w.saturating_sub(1));
        let y0 = ((cy0 * src_h as f64).floor() as u32).min(src_h.saturating_sub(1));
        let x1 = ((cx1 * src_w as f64).ceil() as u32)
            .max(x0.saturating_add(1))
            .min(src_w);
        let y1 = ((cy1 * src_h as f64).ceil() as u32)
            .max(y0.saturating_add(1))
            .min(src_h);
        return Ok([x0, y0, x1, y1]);
    }

    if has_px {
        let [px0, py0, px1, py1] = parse_box_u32(&obj["box_px"], "box_px")?;
        if px0 >= px1 || py0 >= py1 {
            return Err("'box_px' requires x0 < x1 and y0 < y1".into());
        }
        if px0 >= src_w || py0 >= src_h {
            return Err(format!(
                "'box_px' start ({px0}, {py0}) lies outside image bounds ({src_w}x{src_h})"
            ));
        }
        let x0 = px0;
        let y0 = py0;
        let x1 = px1.min(src_w).max(x0.saturating_add(1));
        let y1 = py1.min(src_h).max(y0.saturating_add(1));
        return Ok([x0, y0, x1, y1]);
    }

    if has_quad {
        let q = parse_opt_str(obj, "quadrant")?.unwrap_or_default();
        let [nx0, ny0, nx1, ny1] = match q {
            "top_left" => [0.0, 0.0, 0.5, 0.5],
            "top_right" => [0.5, 0.0, 1.0, 0.5],
            "bottom_left" => [0.0, 0.5, 0.5, 1.0],
            "bottom_right" => [0.5, 0.5, 1.0, 1.0],
            "center" => [0.25, 0.25, 0.75, 0.75],
            other => {
                return Err(format!(
                    "unknown quadrant '{other}'; expected top_left, top_right, bottom_left, bottom_right, or center"
                ));
            }
        };
        let x0 = ((nx0 * src_w as f64).floor() as u32).min(src_w.saturating_sub(1));
        let y0 = ((ny0 * src_h as f64).floor() as u32).min(src_h.saturating_sub(1));
        let x1 = ((nx1 * src_w as f64).ceil() as u32)
            .max(x0.saturating_add(1))
            .min(src_w);
        let y1 = ((ny1 * src_h as f64).ceil() as u32)
            .max(y0.saturating_add(1))
            .min(src_h);
        return Ok([x0, y0, x1, y1]);
    }

    Ok([0, 0, src_w, src_h])
}

/// Compact 5x7 bitmap glyph rows (MSB = leftmost pixel of 5 columns) for digits and '.'.
fn glyph_5x7(ch: char) -> Option<[u8; 7]> {
    Some(match ch {
        '0' => [
            0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111,
        ],
        '3' => [
            0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        '4' => [
            0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110,
        ],
        '6' => [
            0b01110, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100,
        ],
        _ => return None,
    })
}

fn blend_pixel(img: &mut RgbaImage, x: u32, y: u32, color: Rgba<u8>) {
    if x >= img.width() || y >= img.height() {
        return;
    }
    let dst = img.get_pixel(x, y).0;
    let sa = u32::from(color.0[3]);
    let da = u32::from(dst[3]);
    let inv_sa = 255 - sa;
    // Porter-Duff source-over compositing so transparent PNG backgrounds stay clean.
    let out_a_255 = sa * 255 + da * inv_sa;
    if out_a_255 == 0 {
        return;
    }
    let composite = |sc: u8, dc: u8| -> u8 {
        ((u32::from(sc) * sa * 255 + u32::from(dc) * da * inv_sa + out_a_255 / 2) / out_a_255)
            .min(255) as u8
    };
    let out = Rgba([
        composite(color.0[0], dst[0]),
        composite(color.0[1], dst[1]),
        composite(color.0[2], dst[2]),
        ((out_a_255 + 127) / 255).min(255) as u8,
    ]);
    img.put_pixel(x, y, out);
}

fn draw_label_box(img: &mut RgbaImage, x0: u32, y0: u32, text: &str, scale: u32) {
    let chars: Vec<[u8; 7]> = text.chars().filter_map(glyph_5x7).collect();
    if chars.is_empty() {
        return;
    }
    let pad = scale.max(1);
    let text_w = (chars.len() as u32 * 6).saturating_sub(1) * scale;
    let text_h = 7 * scale;
    let box_w = text_w + 2 * pad;
    let box_h = text_h + 2 * pad;
    let bx = x0.min(img.width().saturating_sub(box_w));
    let by = y0.min(img.height().saturating_sub(box_h));
    let bg = Rgba([20, 28, 42, 195]);
    let fg = Rgba([255, 255, 255, 255]);
    for dy in 0..box_h {
        for dx in 0..box_w {
            blend_pixel(img, bx + dx, by + dy, bg);
        }
    }
    let mut cx = bx + pad;
    let cy = by + pad;
    for glyph in chars {
        for (row_idx, bits) in glyph.iter().enumerate() {
            for col in 0..5u32 {
                if (bits >> (4 - col)) & 1 == 1 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            blend_pixel(
                                img,
                                cx + col * scale + sx,
                                cy + (row_idx as u32) * scale + sy,
                                fg,
                            );
                        }
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}

/// Overlay a normalized `[0.0, 1.0]` coordinate grid (in the original image's frame)
/// with legible tick labels so vision models can pick exact `box_norm` crops in one turn.
fn draw_normalized_grid(img: &mut RgbaImage, crop_norm: [f64; 4]) {
    let w = img.width();
    let h = img.height();
    if w < 16 || h < 16 {
        return;
    }
    let [nx0, ny0, nx1, ny1] = crop_norm;
    let span_x = (nx1 - nx0).max(1e-9);
    let span_y = (ny1 - ny0).max(1e-9);
    let font_scale = if w.min(h) >= 900 { 2 } else { 1 };
    let minor = Rgba([0, 145, 225, 105]);
    let major = Rgba([220, 48, 48, 145]);

    // Choose adaptive normalized increments (in thousandths of the full image)
    // so both full-sheet views and deep close-up zooms display clean labeled grid lines.
    let min_span = span_x.min(span_y);
    let step_milli: i32 = if min_span <= 0.006 {
        1 // 0.001
    } else if min_span <= 0.015 {
        2 // 0.002
    } else if min_span <= 0.035 {
        5 // 0.005
    } else if min_span <= 0.08 {
        10 // 0.01
    } else if min_span <= 0.18 {
        20 // 0.02
    } else if min_span <= 0.40 {
        50 // 0.05
    } else {
        100 // 0.10
    };

    let format_tick = |m: i32| -> String {
        if m % 100 == 0 {
            format!("0.{}", m / 100)
        } else if m % 10 == 0 {
            format!("0.{:02}", m / 10)
        } else {
            format!("0.{m:03}")
        }
    };

    let start_x = (((nx0 * 1000.0).floor() as i32 / step_milli) + 1).max(1) * step_milli;
    let mut mx = start_x;
    while mx < 1000 {
        let t = f64::from(mx) / 1000.0;
        if t >= nx1 {
            break;
        }
        if t > nx0 {
            let is_major = mx == 500 || (step_milli < 50 && mx % 100 == 0);
            let color = if is_major { major } else { minor };
            let label = format_tick(mx);
            let x = (((t - nx0) / span_x) * (w as f64)).round() as u32;
            if x < w {
                for y in 0..h {
                    blend_pixel(img, x, y, color);
                    if is_major && x + 1 < w {
                        blend_pixel(img, x + 1, y, color);
                    }
                }
                draw_label_box(img, x.saturating_add(2), 2, &label, font_scale);
            }
        }
        mx += step_milli;
    }

    let start_y = (((ny0 * 1000.0).floor() as i32 / step_milli) + 1).max(1) * step_milli;
    let mut my = start_y;
    while my < 1000 {
        let t = f64::from(my) / 1000.0;
        if t >= ny1 {
            break;
        }
        if t > ny0 {
            let is_major = my == 500 || (step_milli < 50 && my % 100 == 0);
            let color = if is_major { major } else { minor };
            let label = format_tick(my);
            let y = (((t - ny0) / span_y) * (h as f64)).round() as u32;
            if y < h {
                for x in 0..w {
                    blend_pixel(img, x, y, color);
                    if is_major && y + 1 < h {
                        blend_pixel(img, x, y + 1, color);
                    }
                }
                draw_label_box(img, 2, y.saturating_add(2), &label, font_scale);
            }
        }
        my += step_milli;
    }
}

fn encode_rgba_png(img: &RgbaImage) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let encoder = PngEncoder::new(&mut out);
    encoder
        .write_image(
            img.as_raw(),
            img.width(),
            img.height(),
            image::ExtendedColorType::Rgba8,
        )
        .map_err(|e| format!("failed to encode PNG: {e}"))?;
    Ok(out)
}

/// Execute the `crop_image` MCP / session operation (#269).
pub fn op_crop_image(params: &Value) -> SessionReply {
    let Some(obj) = params.as_object() else {
        return crop_usage("params must be a JSON object");
    };
    let path_str = match parse_opt_str(obj, "path") {
        Ok(Some(s)) if !s.trim().is_empty() => s,
        Ok(_) => return crop_usage("expected non-empty string 'path'"),
        Err(e) => return crop_usage(e),
    };
    let input_path = PathBuf::from(path_str);

    let output_path = match parse_opt_str(obj, "output") {
        Ok(Some(s)) if !s.trim().is_empty() => Some(PathBuf::from(s)),
        Ok(Some(_)) => return crop_usage("'output' must be non-empty when specified"),
        Ok(None) => None,
        Err(e) => return crop_usage(e),
    };
    let force = match parse_opt_bool(obj, "force") {
        Ok(v) => v.unwrap_or(false),
        Err(e) => return crop_usage(e),
    };
    let grid_overlay = match parse_opt_bool(obj, "grid_overlay") {
        Ok(v) => v.unwrap_or(false),
        Err(e) => return crop_usage(e),
    };
    let inline_base64 = match parse_opt_bool(obj, "inline_base64") {
        Ok(v) => v.unwrap_or(output_path.is_none()),
        Err(e) => return crop_usage(e),
    };
    let scale = match parse_opt_f64(obj, "scale") {
        Ok(Some(s)) => {
            if !(MIN_SCALE..=MAX_SCALE).contains(&s) {
                return crop_usage(format!(
                    "'scale' must be between {MIN_SCALE} and {MAX_SCALE} (got {s})"
                ));
            }
            s
        }
        Ok(None) => 1.0,
        Err(e) => return crop_usage(e),
    };

    let pending_out = if let Some(ref out_p) = output_path {
        if let Err((code, err_path, msg)) =
            validate_output_paths(&[(out_p.as_path(), force)], &[input_path.as_path()])
        {
            if let Some(p) = err_path {
                return crop_error(p, code, msg);
            }
            return crop_usage(msg);
        }
        match output::Pending::new(out_p, &input_path, force) {
            Ok(p) => Some(p),
            Err(errs) => {
                return SessionReply {
                    payload: json!({
                        "ok": false,
                        "op": "crop_image",
                        "warnings": [],
                        "errors": errs,
                    }),
                    images: Vec::new(),
                };
            }
        }
    } else {
        None
    };

    let raw_bytes = match read_bounded_bytes(&input_path) {
        Ok(b) => b,
        Err(e) => return crop_error(&input_path, "E_INPUT", e),
    };
    let (decoded, format_name) = match decode_image_bytes(&raw_bytes) {
        Ok(v) => v,
        Err(e) => return crop_error(&input_path, "E_INPUT", e),
    };
    // Free raw compressed input buffer immediately before cropping/resizing/encoding.
    drop(raw_bytes);
    let src_w = decoded.width();
    let src_h = decoded.height();

    let [x0, y0, x1, y1] = match resolve_crop_box(obj, src_w, src_h) {
        Ok(b) => b,
        Err(e) => return crop_usage(e),
    };
    let crop_w = x1 - x0;
    let crop_h = y1 - y0;
    let crop_norm = [
        f64::from(x0) / f64::from(src_w),
        f64::from(y0) / f64::from(src_h),
        f64::from(x1) / f64::from(src_w),
        f64::from(y1) / f64::from(src_h),
    ];

    let out_w = ((f64::from(crop_w) * scale).round() as u32).max(1);
    let out_h = ((f64::from(crop_h) * scale).round() as u32).max(1);
    if u64::from(out_w) * u64::from(out_h) > MAX_OUTPUT_PIXELS {
        return crop_usage(format!(
            "scaled output dimensions {out_w}x{out_h} exceed maximum {} megapixels (reduce 'scale' or crop region)",
            MAX_OUTPUT_PIXELS / 1_000_000
        ));
    }

    let cropped = if x0 == 0 && y0 == 0 && crop_w == src_w && crop_h == src_h {
        decoded
    } else {
        let sub = decoded.crop_imm(x0, y0, crop_w, crop_h);
        drop(decoded);
        sub
    };
    let mut rgba: RgbaImage = if out_w != crop_w || out_h != crop_h {
        let filter = if scale > 1.0 {
            FilterType::CatmullRom
        } else {
            FilterType::Lanczos3
        };
        let resized = cropped.resize_exact(out_w, out_h, filter);
        drop(cropped);
        resized.into_rgba8()
    } else {
        cropped.into_rgba8()
    };

    if grid_overlay {
        draw_normalized_grid(&mut rgba, crop_norm);
    }

    let png_bytes = match encode_rgba_png(&rgba) {
        Ok(b) => b,
        Err(e) => return crop_error(&input_path, "E_RENDER", e),
    };
    drop(rgba);

    if let Some(mut pending) = pending_out {
        if let Err(errs) = pending.stage(&png_bytes) {
            return SessionReply {
                payload: json!({
                    "ok": false,
                    "op": "crop_image",
                    "warnings": [],
                    "errors": errs,
                }),
                images: Vec::new(),
            };
        }
        if let Err(errs) = pending.commit() {
            return SessionReply {
                payload: json!({
                    "ok": false,
                    "op": "crop_image",
                    "warnings": [],
                    "errors": errs,
                }),
                images: Vec::new(),
            };
        }
    }

    let mut images = Vec::new();
    if inline_base64 {
        let encoded = base64::engine::general_purpose::STANDARD.encode(&png_bytes);
        images.push(InlineImage {
            label: "crop_image".into(),
            png_base64: encoded,
        });
    }

    let mut payload = json!({
        "ok": true,
        "op": "crop_image",
        "path": input_path.display().to_string(),
        "format": format_name,
        "src_width": src_w,
        "src_height": src_h,
        "crop_px": [x0, y0, x1, y1],
        "crop_norm": crop_norm,
        "out_width": out_w,
        "out_height": out_h,
        "scale": scale,
        "grid_overlay": grid_overlay,
        "png_bytes": png_bytes.len(),
        "warnings": [],
    });
    if let Some(ref out_p) = output_path {
        payload
            .as_object_mut()
            .unwrap()
            .insert("output".into(), json!(out_p.display().to_string()));
    }
    SessionReply { payload, images }
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::{ImageBuffer, Rgb};
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    struct TempDir(PathBuf);

    impl TempDir {
        fn new(tag: &str) -> Self {
            let n = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
            let dir =
                std::env::temp_dir().join(format!("partup-crop-{tag}-{}-{n}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            Self(dir)
        }
        fn path(&self) -> &Path {
            &self.0
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    fn make_test_rgb(w: u32, h: u32) -> ImageBuffer<Rgb<u8>, Vec<u8>> {
        ImageBuffer::from_fn(w, h, |x, y| {
            let r = if x < w / 2 { 220 } else { 40 };
            let g = if y < h / 2 { 200 } else { 60 };
            Rgb([r, g, 128])
        })
    }

    #[test]
    fn crop_png_jpeg_and_webp_with_box_norm_box_px_quadrant_grid_and_scale() {
        let dir = TempDir::new("formats");
        let img = make_test_rgb(120, 80);

        let png_path = dir.path().join("drawing.png");
        img.save_with_format(&png_path, ImageFormat::Png).unwrap();

        let jpg_path = dir.path().join("drawing.jpg");
        img.save_with_format(&jpg_path, ImageFormat::Jpeg).unwrap();

        let webp_path = dir.path().join("drawing.webp");
        img.save_with_format(&webp_path, ImageFormat::WebP).unwrap();

        // 1. box_norm + scale on PNG -> inline base64 PNG
        let r1 = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "box_norm": [0.0, 0.0, 0.5, 0.5],
            "scale": 2.0,
        }));
        assert_eq!(r1.payload["ok"], true, "r1={}", r1.payload);
        assert_eq!(r1.payload["format"], "png");
        assert_eq!(r1.payload["src_width"], 120);
        assert_eq!(r1.payload["src_height"], 80);
        assert_eq!(r1.payload["crop_px"], json!([0, 0, 60, 40]));
        assert_eq!(r1.payload["out_width"], 120);
        assert_eq!(r1.payload["out_height"], 80);
        assert_eq!(r1.images.len(), 1);
        let decoded1 = base64::engine::general_purpose::STANDARD
            .decode(&r1.images[0].png_base64)
            .unwrap();
        assert!(decoded1.starts_with(b"\x89PNG\r\n\x1a\n"));

        // 2. quadrant + grid_overlay on JPEG -> writes output PNG
        let out_png = dir.path().join("cropped_quad.png");
        let r2 = op_crop_image(&json!({
            "path": jpg_path.to_str().unwrap(),
            "quadrant": "bottom_right",
            "grid_overlay": true,
            "output": out_png.to_str().unwrap(),
        }));
        assert_eq!(r2.payload["ok"], true, "r2={}", r2.payload);
        assert_eq!(r2.payload["format"], "jpeg");
        assert_eq!(r2.payload["crop_px"], json!([60, 40, 120, 80]));
        assert_eq!(r2.payload["grid_overlay"], true);
        assert!(out_png.exists());
        assert!(r2.images.is_empty());

        // 3. box_px + grid_overlay on WebP
        let r3 = op_crop_image(&json!({
            "path": webp_path.to_str().unwrap(),
            "box_px": [10, 10, 70, 50],
            "grid_overlay": true,
        }));
        assert_eq!(r3.payload["ok"], true, "r3={}", r3.payload);
        assert_eq!(r3.payload["format"], "webp");
        assert_eq!(r3.payload["out_width"], 60);
        assert_eq!(r3.payload["out_height"], 40);
        assert_eq!(r3.images.len(), 1);

        // 4. Negative controls: conflicting selectors, bad bounds, bad scale, overwrite input blocked.
        let bad_conflict = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "box_norm": [0.0, 0.0, 0.5, 0.5],
            "quadrant": "center",
        }));
        assert_eq!(bad_conflict.payload["ok"], false);
        assert_eq!(bad_conflict.payload["errors"][0]["code"], "E_USAGE");

        let bad_scale = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "scale": 10.0,
        }));
        assert_eq!(bad_scale.payload["ok"], false);
        assert_eq!(bad_scale.payload["errors"][0]["code"], "E_USAGE");

        let bad_overwrite = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "output": png_path.to_str().unwrap(),
            "force": true,
        }));
        assert_eq!(bad_overwrite.payload["ok"], false);
        assert_eq!(bad_overwrite.payload["errors"][0]["code"], "E_USAGE");
    }

    #[test]
    fn crop_edge_cases_bounds_errors_deep_zoom_and_output_guards() {
        let dir = TempDir::new("edges");
        let img = make_test_rgb(100, 100);
        let png_path = dir.path().join("src.png");
        img.save_with_format(&png_path, ImageFormat::Png).unwrap();

        // Non-image text file -> E_INPUT
        let txt_path = dir.path().join("notes.txt");
        std::fs::write(&txt_path, b"not an image").unwrap();
        let r_txt = op_crop_image(&json!({ "path": txt_path.to_str().unwrap() }));
        assert_eq!(r_txt.payload["ok"], false);
        assert_eq!(r_txt.payload["errors"][0]["code"], "E_INPUT");

        // Corrupted/truncated PNG header -> E_INPUT
        let corrupt_path = dir.path().join("corrupt.png");
        let full_png = std::fs::read(&png_path).unwrap();
        std::fs::write(&corrupt_path, &full_png[..24.min(full_png.len())]).unwrap();
        let r_corrupt = op_crop_image(&json!({ "path": corrupt_path.to_str().unwrap() }));
        assert_eq!(r_corrupt.payload["ok"], false);
        assert_eq!(r_corrupt.payload["errors"][0]["code"], "E_INPUT");

        // Missing file and directory -> E_INPUT
        let r_missing =
            op_crop_image(&json!({ "path": dir.path().join("missing.png").to_str().unwrap() }));
        assert_eq!(r_missing.payload["errors"][0]["code"], "E_INPUT");
        let r_dir = op_crop_image(&json!({ "path": dir.path().to_str().unwrap() }));
        assert_eq!(r_dir.payload["errors"][0]["code"], "E_INPUT");

        // Zero-area, inverted, and disjoint box_norm -> E_USAGE
        for bad_box in [
            json!([0.5, 0.0, 0.5, 1.0]),
            json!([0.8, 0.0, 0.2, 1.0]),
            json!([-0.5, 0.0, 0.0, 1.0]),
            json!([1.0, 0.0, 1.5, 1.0]),
        ] {
            let r = op_crop_image(&json!({
                "path": png_path.to_str().unwrap(),
                "box_norm": bad_box,
            }));
            assert_eq!(r.payload["ok"], false, "expected failure for {bad_box}");
            assert_eq!(r.payload["errors"][0]["code"], "E_USAGE");
        }

        // Partial-overlap box_norm clamps cleanly to [0, 0, 50, 50]
        let r_clamp_norm = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "box_norm": [-0.2, -0.2, 0.5, 0.5],
        }));
        assert_eq!(r_clamp_norm.payload["ok"], true);
        assert_eq!(r_clamp_norm.payload["crop_px"], json!([0, 0, 50, 50]));

        // box_px clamping and error cases
        let r_clamp_px = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "box_px": [50, 50, 999, 999],
        }));
        assert_eq!(r_clamp_px.payload["ok"], true);
        assert_eq!(r_clamp_px.payload["crop_px"], json!([50, 50, 100, 100]));

        for bad_px in [
            json!([100, 0, 120, 50]),
            json!([50, 50, 50, 80]),
            json!([-1, 0, 50, 50]),
            json!([1.5, 0, 50, 50]),
        ] {
            let r = op_crop_image(&json!({
                "path": png_path.to_str().unwrap(),
                "box_px": bad_px,
            }));
            assert_eq!(r.payload["ok"], false, "expected failure for {bad_px}");
            assert_eq!(r.payload["errors"][0]["code"], "E_USAGE");
        }

        // Scale boundaries (0.25 and 4.0 succeed; 0.0, -1.0, 0.24, 4.01 fail) and unknown quadrant
        for ok_scale in [0.25, 4.0] {
            let r = op_crop_image(&json!({
                "path": png_path.to_str().unwrap(),
                "scale": ok_scale,
                "inline_base64": false,
            }));
            assert_eq!(r.payload["ok"], true, "scale {ok_scale}: {}", r.payload);
            assert!(r.images.is_empty());
        }
        for bad_scale in [0.0, -1.0, 0.24, 4.01] {
            let r = op_crop_image(&json!({
                "path": png_path.to_str().unwrap(),
                "scale": bad_scale,
            }));
            assert_eq!(r.payload["errors"][0]["code"], "E_USAGE");
        }
        let r_bad_quad = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "quadrant": "northwest",
        }));
        assert_eq!(r_bad_quad.payload["errors"][0]["code"], "E_USAGE");

        // Output guards: E_EXISTS without force, overwrite with force + inline_base64: true,
        // forbidden .part extension -> E_OUTPUT, and symlink blocked even with force: true.
        let out_file = dir.path().join("out.png");
        let r_write = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "output": out_file.to_str().unwrap(),
            "inline_base64": true,
        }));
        assert_eq!(r_write.payload["ok"], true);
        assert_eq!(r_write.images.len(), 1);

        let r_exists = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "output": out_file.to_str().unwrap(),
        }));
        assert_eq!(r_exists.payload["errors"][0]["code"], "E_EXISTS");

        let r_force = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "output": out_file.to_str().unwrap(),
            "force": true,
        }));
        assert_eq!(r_force.payload["ok"], true);

        let bad_part = dir.path().join("bad.part");
        let r_part = op_crop_image(&json!({
            "path": png_path.to_str().unwrap(),
            "output": bad_part.to_str().unwrap(),
        }));
        assert_eq!(r_part.payload["errors"][0]["code"], "E_OUTPUT");

        #[cfg(unix)]
        {
            let target = dir.path().join("real.png");
            std::fs::write(&target, b"keep").unwrap();
            let link = dir.path().join("link.png");
            std::os::unix::fs::symlink(&target, &link).unwrap();
            let r_link = op_crop_image(&json!({
                "path": png_path.to_str().unwrap(),
                "output": link.to_str().unwrap(),
                "force": true,
            }));
            assert_eq!(r_link.payload["ok"], false);
            assert_eq!(r_link.payload["errors"][0]["code"], "E_OUTPUT");
            assert_eq!(std::fs::read(&target).unwrap(), b"keep");
        }

        // Tiny 1x1 image and deep-zoom grid overlay (must draw grid pixels even on 0.03 span)
        let tiny_path = dir.path().join("tiny.png");
        make_test_rgb(1, 1)
            .save_with_format(&tiny_path, ImageFormat::Png)
            .unwrap();
        let r_tiny = op_crop_image(&json!({
            "path": tiny_path.to_str().unwrap(),
            "grid_overlay": true,
        }));
        assert_eq!(r_tiny.payload["ok"], true);
        assert_eq!(r_tiny.payload["out_width"], 1);
        assert_eq!(r_tiny.payload["out_height"], 1);

        let mut flat = RgbaImage::from_pixel(128, 128, Rgba([240, 240, 240, 255]));
        draw_normalized_grid(&mut flat, [0.21, 0.21, 0.24, 0.24]);
        let changed = flat
            .pixels()
            .filter(|p| p.0 != [240, 240, 240, 255])
            .count();
        assert!(
            changed > 100,
            "deep-zoom grid overlay must draw adaptive ticks, changed {changed} pixels"
        );

        // MAX_OUTPUT_PIXELS rejection (3000x3000 scaled by 2.0 = 36 MP > 16 MP)
        let big_path = dir.path().join("big.png");
        ImageBuffer::from_pixel(3000, 3000, Rgb([10u8, 20, 30]))
            .save_with_format(&big_path, ImageFormat::Png)
            .unwrap();
        let r_big = op_crop_image(&json!({
            "path": big_path.to_str().unwrap(),
            "scale": 2.0,
        }));
        assert_eq!(r_big.payload["ok"], false);
        assert_eq!(r_big.payload["errors"][0]["code"], "E_USAGE");
    }
}
