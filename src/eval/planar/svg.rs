//! Minimal pure-Rust SVG 2D profile importer for Partdown sketches.
//!
//! Converts closed geometric SVG elements (`<rect>`, `<circle>`, `<ellipse>`,
//! `<polygon>`, `<polyline>`, `<path>`) into exact `springrep::profile::region::Region`
//! contours (preserving exact lines and circular arcs under uniform scaling and
//! adaptively flattening ellipses/Beziers in physical sketch millimetres).
//! Unsupported drawable elements (`<text>`, `<image>`, `<use>`, nested `<svg>`)
//! are rejected explicitly rather than silently dropped.

use super::{angle, combine, outline, polar, union};
use crate::{Error, Result as R};
use springrep::{
    math::Vec2 as V,
    profile::region::{Geom, Op as Bool, Region},
};
use std::f64::consts::{FRAC_PI_2, TAU};

const MAX_XML_DEPTH: usize = 64;
const MAX_SVG_ELEMENTS: usize = 4096;
const MAX_SVG_SEGMENTS: usize = 8192;
const FLATNESS_MM: f64 = 0.005;
const MAX_BEZIER_DEPTH: usize = 10;

/// 2D affine matrix mapping `(x, y) -> (a*x + c*y + e, b*x + d*y + f)`.
#[derive(Debug, Clone, Copy)]
struct Affine2 {
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
}

impl Affine2 {
    const IDENTITY: Self = Self {
        a: 1.,
        b: 0.,
        c: 0.,
        d: 1.,
        e: 0.,
        f: 0.,
    };

    fn mul(self, rhs: Self) -> Self {
        Self {
            a: self.a * rhs.a + self.c * rhs.b,
            b: self.b * rhs.a + self.d * rhs.b,
            c: self.a * rhs.c + self.c * rhs.d,
            d: self.b * rhs.c + self.d * rhs.d,
            e: self.a * rhs.e + self.c * rhs.f + self.e,
            f: self.b * rhs.e + self.d * rhs.f + self.f,
        }
    }

    fn apply(self, p: V) -> V {
        V::new(
            self.a * p.x + self.c * p.y + self.e,
            self.b * p.x + self.d * p.y + self.f,
        )
    }

    fn det(self) -> f64 {
        self.a * self.d - self.b * self.c
    }

    /// Returns `Some(scale)` when the linear part is a conformal similarity
    /// (rotation/reflection + uniform positive scale), so circles stay exact circles.
    fn similarity_scale(self) -> Option<f64> {
        let s1 = self.a * self.a + self.b * self.b;
        let s2 = self.c * self.c + self.d * self.d;
        let dot = self.a * self.c + self.b * self.d;
        let max_s = s1.max(s2);
        if max_s <= 1e-18 {
            return None;
        }
        if (s1 - s2).abs() <= 1e-7 * max_s && dot.abs() <= 1e-7 * max_s {
            Some(s1.sqrt())
        } else {
            None
        }
    }

    fn translate(tx: f64, ty: f64) -> Self {
        Self {
            e: tx,
            f: ty,
            ..Self::IDENTITY
        }
    }

    fn scale(sx: f64, sy: f64) -> Self {
        Self {
            a: sx,
            d: sy,
            ..Self::IDENTITY
        }
    }

    fn rotate(rad: f64) -> Self {
        let (s, c) = rad.sin_cos();
        Self {
            a: c,
            b: s,
            c: -s,
            d: c,
            e: 0.,
            f: 0.,
        }
    }
}

#[derive(Debug, Clone)]
enum RawSeg {
    Line(V, V),
    Quad(V, V, V),
    Cubic(V, V, V, V),
    Arc {
        from: V,
        to: V,
        rx: f64,
        ry: f64,
        x_rot_rad: f64,
        large_arc: bool,
        sweep: bool,
    },
    Circle {
        center: V,
        radius: f64,
    },
}

#[derive(Debug, Clone)]
struct RawSubpath {
    segs: Vec<RawSeg>,
}

#[derive(Debug, Clone)]
struct RawElement {
    transform: Affine2,
    even_odd: bool,
    subpaths: Vec<RawSubpath>,
}

#[derive(Debug, Clone)]
struct GroupState {
    tag: String,
    transform: Affine2,
    skip_subtree: bool,
    hidden: bool,
    fill_none: bool,
    even_odd: bool,
}

fn contains_ascii_case_insensitive(haystack: &str, needle: &str) -> bool {
    let h = haystack.as_bytes();
    let n = needle.as_bytes();
    if n.is_empty() || n.len() > h.len() {
        return false;
    }
    h.windows(n.len()).any(|w| w.eq_ignore_ascii_case(n))
}

/// Parse an SVG document and convert its closed shapes into a sketch `Region`
/// scaled to `width`/`height`, centered at `at`, rotated by `turn` radians,
/// and flipped from SVG's Y-down coordinates into sketch Y-up coordinates.
pub(super) fn import_svg(
    xml: &str,
    width: Option<f64>,
    height: Option<f64>,
    at: V,
    turn: f64,
) -> R<Region> {
    if contains_ascii_case_insensitive(xml, "<!entity") {
        return Err(Error::model("SVG entity declarations are not allowed"));
    }

    let (view_box, svg_wh_user, svg_wh_mm, elements) = parse_svg_document(xml)?;
    if elements.is_empty() {
        return Err(Error::model("SVG contains no closed profiles"));
    }

    let (ref_min, ref_max) = if let Some((x, y, w, h)) = view_box {
        (V::new(x, y), V::new(x + w, y + h))
    } else if let Some((w, h)) = svg_wh_user {
        (V::ZERO, V::new(w, h))
    } else {
        raw_elements_bbox(&elements)
            .ok_or_else(|| Error::model("SVG contains no closed profiles"))?
    };

    let ref_w = ref_max.x - ref_min.x;
    let ref_h = ref_max.y - ref_min.y;
    if !ref_w.is_finite() || !ref_h.is_finite() || ref_w <= 1e-9 || ref_h <= 1e-9 {
        return Err(Error::model("SVG has zero or invalid bounding box"));
    }

    let (sx, sy) = match (width, height) {
        (Some(w), None) => {
            let s = w / ref_w;
            (s, s)
        }
        (None, Some(h)) => {
            let s = h / ref_h;
            (s, s)
        }
        (Some(w), Some(h)) => (w / ref_w, h / ref_h),
        (None, None) => {
            if let Some((w_mm, h_mm)) = svg_wh_mm {
                (w_mm / ref_w, h_mm / ref_h)
            } else {
                (1., 1.)
            }
        }
    };
    if !sx.is_finite() || !sy.is_finite() || sx <= 0. || sy <= 0. {
        return Err(Error::model("invalid SVG scale"));
    }

    let ref_mid = (ref_min + ref_max) * 0.5;
    let to_sketch = Affine2::translate(at.x, at.y)
        .mul(Affine2::rotate(turn))
        .mul(Affine2::scale(sx, -sy))
        .mul(Affine2::translate(-ref_mid.x, -ref_mid.y));

    let mut total_segs = 0usize;
    let mut regions = Vec::new();
    for elem in &elements {
        let xf = to_sketch.mul(elem.transform);
        if xf.det().abs() <= 1e-18 {
            continue;
        }
        if let Some(r) = build_element_region(elem, xf, &mut total_segs)?
            && !r.loops.is_empty()
        {
            regions.push(r);
        }
    }

    if regions.is_empty() {
        return Err(Error::model("SVG contains no closed profiles"));
    }
    let merged = union(regions)?.merged();
    if merged.loops.is_empty() {
        return Err(Error::model("SVG contains no closed profiles"));
    }
    merged.check_simple().map_err(super::error)?;
    Ok(merged)
}

type ParsedSvg = (
    Option<(f64, f64, f64, f64)>,
    Option<(f64, f64)>,
    Option<(f64, f64)>,
    Vec<RawElement>,
);

fn skip_doctype_or_decl(xml: &str, start: usize) -> R<usize> {
    let bytes = xml.as_bytes();
    let mut i = start + 2;
    let mut in_subset = false;
    let mut quote: Option<u8> = None;
    while i < bytes.len() {
        let b = bytes[i];
        if let Some(q) = quote {
            if b == q {
                quote = None;
            }
        } else {
            match b {
                b'"' | b'\'' => quote = Some(b),
                b'[' => in_subset = true,
                b']' if in_subset => in_subset = false,
                b'>' if !in_subset => return Ok(i + 1),
                _ => {}
            }
        }
        i += 1;
    }
    Err(Error::model("unterminated XML declaration"))
}

fn parse_svg_document(xml: &str) -> R<ParsedSvg> {
    let bytes = xml.as_bytes();
    let mut pos = 0usize;
    let mut stack: Vec<GroupState> = Vec::new();
    let mut seen_svg = false;
    let mut view_box = None;
    let mut svg_wh_user = None;
    let mut svg_wh_mm = None;
    let mut elements = Vec::new();
    let mut element_count = 0usize;
    let mut raw_seg_count = 0usize;

    while pos < bytes.len() {
        let Some(lt) = xml[pos..].find('<') else {
            break;
        };
        pos += lt;
        if xml[pos..].starts_with("<!--") {
            let end = xml[pos + 4..]
                .find("-->")
                .ok_or_else(|| Error::model("unterminated SVG comment"))?;
            pos += 4 + end + 3;
            continue;
        }
        if xml[pos..].starts_with("<![CDATA[") {
            let end = xml[pos + 9..]
                .find("]]>")
                .ok_or_else(|| Error::model("unterminated SVG CDATA"))?;
            pos += 9 + end + 3;
            continue;
        }
        if xml[pos..].starts_with("<?") {
            let end = xml[pos + 2..]
                .find("?>")
                .ok_or_else(|| Error::model("unterminated XML processing instruction"))?;
            pos += 2 + end + 2;
            continue;
        }
        if xml[pos..].starts_with("<!") {
            pos = skip_doctype_or_decl(xml, pos)?;
            continue;
        }

        // Closing tag `</name>`
        if xml[pos..].starts_with("</") {
            let end = xml[pos + 2..]
                .find('>')
                .ok_or_else(|| Error::model("unterminated SVG closing tag"))?;
            let raw_name = xml[pos + 2..pos + 2 + end].trim();
            let local = strip_ns(raw_name);
            pos += 2 + end + 1;
            let Some(top) = stack.pop() else {
                return Err(Error::model(format!(
                    "unexpected SVG closing tag </{local}>"
                )));
            };
            if top.tag != local {
                return Err(Error::model(format!(
                    "mismatched SVG closing tag </{local}>"
                )));
            }
            continue;
        }

        // Opening or self-closing tag `<name attrs... /?>`
        let (tag_raw, attrs, self_closing, next_pos) = parse_open_tag(xml, pos)?;
        pos = next_pos;
        let tag = strip_ns(tag_raw);
        element_count += 1;
        if element_count > MAX_SVG_ELEMENTS {
            return Err(Error::model("SVG complexity limit exceeded"));
        }

        let parent = stack.last();
        let parent_skip = parent.is_some_and(|g| g.skip_subtree);
        let parent_hidden = parent.is_some_and(|g| g.hidden);
        let parent_fill_none = parent.is_some_and(|g| g.fill_none);
        let parent_even_odd = parent.is_some_and(|g| g.even_odd);
        let parent_xf = parent.map_or(Affine2::IDENTITY, |g| g.transform);

        let is_non_rendering = matches!(
            tag,
            "defs"
                | "clipPath"
                | "mask"
                | "pattern"
                | "marker"
                | "symbol"
                | "style"
                | "metadata"
                | "title"
                | "desc"
                | "linearGradient"
                | "radialGradient"
                | "filter"
                | "namedview"
        );
        let skip_subtree = parent_skip || is_non_rendering;

        let local_xf = if let Some(t) = attr(&attrs, "transform") {
            parse_transform(t)?
        } else {
            Affine2::IDENTITY
        };
        let transform = parent_xf.mul(local_xf);

        // Inline `style="..."` overrides presentation attributes (per SVG/CSS cascade).
        let style = attr(&attrs, "style").unwrap_or("");
        let display = style_prop(style, "display").or_else(|| attr(&attrs, "display"));
        let visibility = style_prop(style, "visibility").or_else(|| attr(&attrs, "visibility"));
        let hidden = parent_hidden
            || display.is_some_and(|v| v.trim().eq_ignore_ascii_case("none"))
            || visibility.is_some_and(|v| {
                let t = v.trim();
                t.eq_ignore_ascii_case("hidden") || t.eq_ignore_ascii_case("collapse")
            });

        let fill = style_prop(style, "fill").or_else(|| attr(&attrs, "fill"));
        let fill_none = match fill {
            Some(v) => {
                let t = v.trim();
                t.eq_ignore_ascii_case("none") || t.eq_ignore_ascii_case("transparent")
            }
            None => parent_fill_none,
        };

        let fill_rule = style_prop(style, "fill-rule").or_else(|| attr(&attrs, "fill-rule"));
        let even_odd = match fill_rule {
            Some(v) => v.trim().eq_ignore_ascii_case("evenodd"),
            None => parent_even_odd,
        };

        if tag == "svg" {
            if seen_svg && !skip_subtree && !hidden {
                return Err(Error::model("unsupported nested <svg> element"));
            }
            if !seen_svg {
                seen_svg = true;
                if let Some(vb) = attr(&attrs, "viewBox") {
                    view_box = Some(parse_view_box(vb)?);
                }
                if let (Some(w_s), Some(h_s)) = (attr(&attrs, "width"), attr(&attrs, "height")) {
                    if let (Some(w), Some(h)) =
                        (parse_svg_user_length(w_s), parse_svg_user_length(h_s))
                        && w > 0.
                        && h > 0.
                    {
                        svg_wh_user = Some((w, h));
                    }
                    if let (Some(w), Some(h)) =
                        (parse_svg_physical_mm(w_s), parse_svg_physical_mm(h_s))
                        && w > 0.
                        && h > 0.
                    {
                        svg_wh_mm = Some((w, h));
                    }
                }
            }
        }

        if !skip_subtree && !hidden {
            match tag {
                "svg" | "g" | "a" | "switch" => {}
                "text" | "tspan" | "image" | "use" => {
                    return Err(Error::model(format!("unsupported SVG element <{tag}>")));
                }
                "line" => {
                    if !fill_none {
                        return Err(Error::model("unsupported open SVG element <line>"));
                    }
                }
                "rect" => {
                    if !fill_none && let Some(sub) = parse_rect(&attrs)? {
                        add_raw_segs(&mut raw_seg_count, sub.segs.len())?;
                        elements.push(RawElement {
                            transform,
                            even_odd,
                            subpaths: vec![sub],
                        });
                    }
                }
                "circle" => {
                    if !fill_none && let Some(sub) = parse_circle(&attrs)? {
                        add_raw_segs(&mut raw_seg_count, sub.segs.len())?;
                        elements.push(RawElement {
                            transform,
                            even_odd,
                            subpaths: vec![sub],
                        });
                    }
                }
                "ellipse" => {
                    if !fill_none && let Some(sub) = parse_ellipse(&attrs)? {
                        add_raw_segs(&mut raw_seg_count, sub.segs.len())?;
                        elements.push(RawElement {
                            transform,
                            even_odd,
                            subpaths: vec![sub],
                        });
                    }
                }
                "polygon" => {
                    if !fill_none && let Some(sub) = parse_points(&attrs, true)? {
                        add_raw_segs(&mut raw_seg_count, sub.segs.len())?;
                        elements.push(RawElement {
                            transform,
                            even_odd,
                            subpaths: vec![sub],
                        });
                    }
                }
                "polyline" => {
                    if !fill_none && let Some(sub) = parse_points(&attrs, false)? {
                        add_raw_segs(&mut raw_seg_count, sub.segs.len())?;
                        elements.push(RawElement {
                            transform,
                            even_odd,
                            subpaths: vec![sub],
                        });
                    }
                }
                "path" => {
                    if !fill_none && let Some(d) = attr(&attrs, "d") {
                        let subpaths = parse_path_data(d, &mut raw_seg_count)?;
                        if !subpaths.is_empty() {
                            elements.push(RawElement {
                                transform,
                                even_odd,
                                subpaths,
                            });
                        }
                    }
                }
                _ => {}
            }
        }

        if !self_closing {
            if stack.len() >= MAX_XML_DEPTH {
                return Err(Error::model("SVG nesting depth limit exceeded"));
            }
            stack.push(GroupState {
                tag: tag.to_owned(),
                transform,
                skip_subtree,
                hidden,
                fill_none,
                even_odd,
            });
        }
    }

    if !seen_svg {
        return Err(Error::model("expected root <svg> element"));
    }
    if let Some(unclosed) = stack.last() {
        return Err(Error::model(format!(
            "unclosed SVG element <{}>",
            unclosed.tag
        )));
    }
    Ok((view_box, svg_wh_user, svg_wh_mm, elements))
}

fn add_raw_segs(count: &mut usize, delta: usize) -> R<()> {
    *count = count.saturating_add(delta);
    if *count > MAX_SVG_SEGMENTS {
        return Err(Error::model("SVG complexity limit exceeded"));
    }
    Ok(())
}

fn strip_ns(name: &str) -> &str {
    name.rsplit_once(':').map_or(name, |(_, local)| local)
}

type OpenTag<'a> = (&'a str, Vec<(String, String)>, bool, usize);

fn parse_open_tag(xml: &str, start: usize) -> R<OpenTag<'_>> {
    let bytes = xml.as_bytes();
    let mut i = start + 1;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    let name_start = i;
    while i < bytes.len() && !bytes[i].is_ascii_whitespace() && bytes[i] != b'>' && bytes[i] != b'/'
    {
        i += 1;
    }
    if i == name_start {
        return Err(Error::model("malformed SVG tag"));
    }
    let tag_name = &xml[name_start..i];
    let mut attrs = Vec::new();
    loop {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(Error::model("unterminated SVG opening tag"));
        }
        if bytes[i] == b'>' {
            return Ok((tag_name, attrs, false, i + 1));
        }
        if bytes[i] == b'/' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'>' {
                return Ok((tag_name, attrs, true, i + 2));
            }
            return Err(Error::model("malformed self-closing SVG tag"));
        }
        let k_start = i;
        while i < bytes.len()
            && !bytes[i].is_ascii_whitespace()
            && bytes[i] != b'='
            && bytes[i] != b'>'
            && bytes[i] != b'/'
        {
            i += 1;
        }
        let key = &xml[k_start..i];
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            return Err(Error::model("expected '=' in SVG attribute"));
        }
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || (bytes[i] != b'"' && bytes[i] != b'\'') {
            return Err(Error::model("expected quoted SVG attribute value"));
        }
        let quote = bytes[i];
        i += 1;
        let v_start = i;
        while i < bytes.len() && bytes[i] != quote {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(Error::model("unterminated SVG attribute value"));
        }
        let val = decode_xml_entities(&xml[v_start..i]);
        i += 1;
        // Preserve foreign namespace prefixes (e.g. `inkscape:width`) so they never shadow
        // real SVG attributes (`width`, `cx`, `fill`).
        let norm_key = key.strip_prefix("svg:").unwrap_or(key);
        attrs.push((norm_key.to_owned(), val));
    }
}

/// Single-pass XML entity decoder supporting predefined entities and numeric character
/// references (`&#NNN;`, `&#xHHH;`) without double-unescaping `&amp;lt;`.
fn decode_xml_entities(s: &str) -> String {
    if !s.contains('&') {
        return s.to_owned();
    }
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        rest = &rest[amp..];
        let Some(semi) = rest.find(';') else {
            out.push_str(rest);
            return out;
        };
        let ent = &rest[1..semi];
        let decoded = match ent {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ if ent.starts_with("#x") || ent.starts_with("#X") => {
                u32::from_str_radix(&ent[2..], 16)
                    .ok()
                    .and_then(char::from_u32)
            }
            _ if ent.starts_with('#') => ent[1..].parse::<u32>().ok().and_then(char::from_u32),
            _ => None,
        };
        if let Some(ch) = decoded {
            out.push(ch);
        } else {
            out.push_str(&rest[..=semi]);
        }
        rest = &rest[semi + 1..];
    }
    out.push_str(rest);
    out
}

fn attr<'a>(attrs: &'a [(String, String)], key: &str) -> Option<&'a str> {
    attrs
        .iter()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v.as_str())
}

fn style_prop<'a>(style: &'a str, key: &str) -> Option<&'a str> {
    let mut found = None;
    for decl in style.split(';') {
        if let Some((k, v)) = decl.split_once(':')
            && k.trim().eq_ignore_ascii_case(key)
        {
            found = Some(v.trim());
        }
    }
    found
}

fn parse_view_box(s: &str) -> R<(f64, f64, f64, f64)> {
    let nums = parse_number_list(s)?;
    let [x, y, w, h] = nums.as_slice() else {
        return Err(Error::model("invalid SVG viewBox"));
    };
    if !x.is_finite() || !y.is_finite() || !w.is_finite() || !h.is_finite() || *w <= 0. || *h <= 0.
    {
        return Err(Error::model("invalid SVG viewBox dimensions"));
    }
    Ok((*x, *y, *w, *h))
}

/// Convert an SVG length into CSS user units (96 px = 1 in = 25.4 mm).
fn parse_svg_user_length(s: &str) -> Option<f64> {
    let s = s.trim();
    if s.ends_with('%') {
        return None;
    }
    let (num_str, factor) = if let Some(n) = s.strip_suffix("mm") {
        (n, 96.0 / 25.4)
    } else if let Some(n) = s.strip_suffix("cm") {
        (n, 96.0 / 2.54)
    } else if let Some(n) = s.strip_suffix("in") {
        (n, 96.0)
    } else if let Some(n) = s.strip_suffix("pt") {
        (n, 96.0 / 72.0)
    } else if let Some(n) = s.strip_suffix("pc") {
        (n, 96.0 / 6.0)
    } else if let Some(n) = s.strip_suffix("px") {
        (n, 1.0)
    } else {
        (s, 1.0)
    };
    let v: f64 = num_str.trim().parse().ok()?;
    v.is_finite().then_some(v * factor)
}

/// Parse an explicit physical unit (`mm`/`cm`/`in`/`pt`/`pc`) into millimetres.
/// Returns `None` for unitless or `px` values so bare user units stay 1 unit = 1 mm.
fn parse_svg_physical_mm(s: &str) -> Option<f64> {
    let s = s.trim();
    let (num_str, factor) = if let Some(n) = s.strip_suffix("mm") {
        (n, 1.0)
    } else if let Some(n) = s.strip_suffix("cm") {
        (n, 10.0)
    } else if let Some(n) = s.strip_suffix("in") {
        (n, 25.4)
    } else if let Some(n) = s.strip_suffix("pt") {
        (n, 25.4 / 72.0)
    } else {
        let n = s.strip_suffix("pc")?;
        (n, 25.4 / 6.0)
    };
    let v: f64 = num_str.trim().parse().ok()?;
    v.is_finite().then_some(v * factor)
}

fn parse_opt_num(attrs: &[(String, String)], key: &str) -> R<Option<f64>> {
    match attr(attrs, key) {
        None => Ok(None),
        Some(s) => {
            let v = parse_svg_user_length(s)
                .ok_or_else(|| Error::model(format!("invalid SVG number for {key}")))?;
            Ok(Some(v))
        }
    }
}

fn parse_number_list(s: &str) -> R<Vec<f64>> {
    let mut lex = PathLexer::new(s);
    let mut out = Vec::new();
    while let Some(v) = lex.next_number()? {
        out.push(v);
    }
    lex.skip_ws_comma();
    if lex.pos < lex.bytes.len() {
        return Err(Error::model("unexpected trailing token in SVG number list"));
    }
    Ok(out)
}

fn parse_transform(s: &str) -> R<Affine2> {
    let mut xf = Affine2::IDENTITY;
    let mut rest = s.trim();
    while !rest.is_empty() {
        rest = rest.trim_start_matches(|c: char| c.is_ascii_whitespace() || c == ',');
        if rest.is_empty() {
            break;
        }
        let open = rest
            .find('(')
            .ok_or_else(|| Error::model("malformed SVG transform"))?;
        let close = rest[open + 1..]
            .find(')')
            .ok_or_else(|| Error::model("unterminated SVG transform"))?;
        let name = rest[..open].trim();
        let args = parse_number_list(&rest[open + 1..open + 1 + close])?;
        rest = &rest[open + 1 + close + 1..];

        let m = match (name, args.as_slice()) {
            ("matrix", &[a, b, c, d, e, f]) => Affine2 { a, b, c, d, e, f },
            ("translate", &[tx]) => Affine2::translate(tx, 0.),
            ("translate", &[tx, ty]) => Affine2::translate(tx, ty),
            ("scale", &[sx]) => Affine2::scale(sx, sx),
            ("scale", &[sx, sy]) => Affine2::scale(sx, sy),
            ("rotate", &[deg]) => Affine2::rotate(deg.to_radians()),
            ("rotate", &[deg, cx, cy]) => Affine2::translate(cx, cy)
                .mul(Affine2::rotate(deg.to_radians()))
                .mul(Affine2::translate(-cx, -cy)),
            ("skewX", &[deg]) => Affine2 {
                c: deg.to_radians().tan(),
                ..Affine2::IDENTITY
            },
            ("skewY", &[deg]) => Affine2 {
                b: deg.to_radians().tan(),
                ..Affine2::IDENTITY
            },
            _ => {
                return Err(Error::model(format!("unsupported SVG transform {name}")));
            }
        };
        xf = xf.mul(m);
    }
    Ok(xf)
}

fn parse_rect(attrs: &[(String, String)]) -> R<Option<RawSubpath>> {
    let x = parse_opt_num(attrs, "x")?.unwrap_or(0.);
    let y = parse_opt_num(attrs, "y")?.unwrap_or(0.);
    let w = parse_opt_num(attrs, "width")?.unwrap_or(0.);
    let h = parse_opt_num(attrs, "height")?.unwrap_or(0.);
    if w <= 0. || h <= 0. {
        return Ok(None);
    }
    let rx_opt = parse_opt_num(attrs, "rx")?;
    let ry_opt = parse_opt_num(attrs, "ry")?;
    let (mut rx, mut ry) = match (rx_opt, ry_opt) {
        (Some(a), Some(b)) => (a, b),
        (Some(a), None) => (a, a),
        (None, Some(b)) => (b, b),
        (None, None) => (0., 0.),
    };
    if rx < 0. || ry < 0. {
        return Err(Error::model("negative SVG rect corner radius"));
    }
    rx = rx.min(w * 0.5);
    ry = ry.min(h * 0.5);
    if rx <= 1e-9 || ry <= 1e-9 {
        let p0 = V::new(x, y);
        let p1 = V::new(x + w, y);
        let p2 = V::new(x + w, y + h);
        let p3 = V::new(x, y + h);
        return Ok(Some(RawSubpath {
            segs: vec![
                RawSeg::Line(p0, p1),
                RawSeg::Line(p1, p2),
                RawSeg::Line(p2, p3),
                RawSeg::Line(p3, p0),
            ],
        }));
    }
    let mut segs = Vec::with_capacity(8);
    let push_line = |segs: &mut Vec<RawSeg>, a: V, b: V| {
        if a.dist(b) > 1e-9 {
            segs.push(RawSeg::Line(a, b));
        }
    };
    let push_arc = |segs: &mut Vec<RawSeg>, from: V, to: V| {
        segs.push(RawSeg::Arc {
            from,
            to,
            rx,
            ry,
            x_rot_rad: 0.,
            large_arc: false,
            sweep: true,
        });
    };
    push_line(&mut segs, V::new(x + rx, y), V::new(x + w - rx, y));
    push_arc(&mut segs, V::new(x + w - rx, y), V::new(x + w, y + ry));
    push_line(&mut segs, V::new(x + w, y + ry), V::new(x + w, y + h - ry));
    push_arc(
        &mut segs,
        V::new(x + w, y + h - ry),
        V::new(x + w - rx, y + h),
    );
    push_line(&mut segs, V::new(x + w - rx, y + h), V::new(x + rx, y + h));
    push_arc(&mut segs, V::new(x + rx, y + h), V::new(x, y + h - ry));
    push_line(&mut segs, V::new(x, y + h - ry), V::new(x, y + ry));
    push_arc(&mut segs, V::new(x, y + ry), V::new(x + rx, y));
    Ok(Some(RawSubpath { segs }))
}

fn parse_circle(attrs: &[(String, String)]) -> R<Option<RawSubpath>> {
    let cx = parse_opt_num(attrs, "cx")?.unwrap_or(0.);
    let cy = parse_opt_num(attrs, "cy")?.unwrap_or(0.);
    let r = parse_opt_num(attrs, "r")?.unwrap_or(0.);
    if r <= 0. {
        return Ok(None);
    }
    Ok(Some(RawSubpath {
        segs: vec![RawSeg::Circle {
            center: V::new(cx, cy),
            radius: r,
        }],
    }))
}

fn parse_ellipse(attrs: &[(String, String)]) -> R<Option<RawSubpath>> {
    let cx = parse_opt_num(attrs, "cx")?.unwrap_or(0.);
    let cy = parse_opt_num(attrs, "cy")?.unwrap_or(0.);
    let rx = parse_opt_num(attrs, "rx")?.unwrap_or(0.);
    let ry = parse_opt_num(attrs, "ry")?.unwrap_or(0.);
    if rx <= 0. || ry <= 0. {
        return Ok(None);
    }
    if (rx - ry).abs() <= 1e-9 * rx.max(ry) {
        return Ok(Some(RawSubpath {
            segs: vec![RawSeg::Circle {
                center: V::new(cx, cy),
                radius: rx,
            }],
        }));
    }
    let left = V::new(cx - rx, cy);
    let right = V::new(cx + rx, cy);
    Ok(Some(RawSubpath {
        segs: vec![
            RawSeg::Arc {
                from: left,
                to: right,
                rx,
                ry,
                x_rot_rad: 0.,
                large_arc: false,
                sweep: true,
            },
            RawSeg::Arc {
                from: right,
                to: left,
                rx,
                ry,
                x_rot_rad: 0.,
                large_arc: false,
                sweep: true,
            },
        ],
    }))
}

fn parse_points(attrs: &[(String, String)], closed: bool) -> R<Option<RawSubpath>> {
    let Some(pts_str) = attr(attrs, "points") else {
        return Ok(None);
    };
    let nums = parse_number_list(pts_str)?;
    if nums.len() % 2 != 0 {
        return Err(Error::model("odd coordinate count in SVG points"));
    }
    let pts: Vec<V> = nums
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| V::new(c[0], c[1]))
        .collect();
    if !closed && pts.len() >= 2 && pts.first().unwrap().dist(*pts.last().unwrap()) > 1e-5 {
        return Err(Error::model("SVG polyline is not closed"));
    }
    if pts.len() < 3 {
        return Ok(None);
    }
    let mut segs = Vec::with_capacity(pts.len());
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        if a.dist(b) > 1e-9 {
            segs.push(RawSeg::Line(a, b));
        }
    }
    Ok((!segs.is_empty()).then_some(RawSubpath { segs }))
}

struct PathLexer<'a> {
    bytes: &'a [u8],
    src: &'a str,
    pos: usize,
}

impl<'a> PathLexer<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            bytes: src.as_bytes(),
            src,
            pos: 0,
        }
    }

    fn skip_ws_comma(&mut self) {
        while self.pos < self.bytes.len()
            && (self.bytes[self.pos].is_ascii_whitespace() || self.bytes[self.pos] == b',')
        {
            self.pos += 1;
        }
    }

    fn peek_command(&mut self) -> Option<u8> {
        self.skip_ws_comma();
        let b = *self.bytes.get(self.pos)?;
        if b.is_ascii_alphabetic() {
            Some(b)
        } else {
            None
        }
    }

    fn next_flag(&mut self) -> R<bool> {
        self.skip_ws_comma();
        let b = *self
            .bytes
            .get(self.pos)
            .ok_or_else(|| Error::model("expected SVG arc flag"))?;
        self.pos += 1;
        match b {
            b'0' => Ok(false),
            b'1' => Ok(true),
            _ => Err(Error::model("invalid SVG arc flag")),
        }
    }

    fn next_number(&mut self) -> R<Option<f64>> {
        self.skip_ws_comma();
        if self.pos >= self.bytes.len() {
            return Ok(None);
        }
        let b = self.bytes[self.pos];
        if !(b.is_ascii_digit() || b == b'+' || b == b'-' || b == b'.') {
            return Ok(None);
        }
        let start = self.pos;
        if b == b'+' || b == b'-' {
            self.pos += 1;
        }
        let mut has_digits = false;
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.pos += 1;
            has_digits = true;
        }
        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'.' {
            self.pos += 1;
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
                has_digits = true;
            }
        }
        if !has_digits {
            return Err(Error::model("invalid number in SVG path"));
        }
        if self.pos < self.bytes.len()
            && (self.bytes[self.pos] == b'e' || self.bytes[self.pos] == b'E')
        {
            let exp_start = self.pos;
            self.pos += 1;
            if self.pos < self.bytes.len()
                && (self.bytes[self.pos] == b'+' || self.bytes[self.pos] == b'-')
            {
                self.pos += 1;
            }
            let digits_start = self.pos;
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
            if self.pos == digits_start {
                self.pos = exp_start;
            }
        }
        let val: f64 = self.src[start..self.pos]
            .parse()
            .map_err(|_| Error::model("invalid float in SVG path"))?;
        if !val.is_finite() {
            return Err(Error::model("non-finite number in SVG path"));
        }
        Ok(Some(val))
    }

    fn req_number(&mut self) -> R<f64> {
        self.next_number()?
            .ok_or_else(|| Error::model("expected coordinate in SVG path"))
    }
}

fn parse_path_data(d: &str, raw_seg_count: &mut usize) -> R<Vec<RawSubpath>> {
    let mut lex = PathLexer::new(d);
    let mut subpaths: Vec<RawSubpath> = Vec::new();
    let mut cur_segs: Vec<RawSeg> = Vec::new();
    let mut cur = V::ZERO;
    let mut start = V::ZERO;
    let mut last_cubic_ctrl: Option<V> = None;
    let mut last_quad_ctrl: Option<V> = None;
    let mut cmd: Option<u8> = None;

    let flush = |cur_segs: &mut Vec<RawSeg>,
                 cur: V,
                 start: V,
                 subpaths: &mut Vec<RawSubpath>,
                 raw_seg_count: &mut usize|
     -> R<()> {
        if !cur_segs.is_empty() {
            if cur.dist(start) > 1e-9 {
                cur_segs.push(RawSeg::Line(cur, start));
                add_raw_segs(raw_seg_count, 1)?;
            }
            subpaths.push(RawSubpath {
                segs: std::mem::take(cur_segs),
            });
        }
        Ok(())
    };

    loop {
        if let Some(c) = lex.peek_command() {
            lex.pos += 1;
            cmd = Some(c);
        } else {
            lex.skip_ws_comma();
            if lex.pos >= lex.bytes.len() {
                break;
            }
            if cmd.is_none() {
                return Err(Error::model("expected SVG path command"));
            }
        }
        let active = cmd.unwrap();
        let before_len = cur_segs.len();
        match active {
            b'M' | b'm' => {
                flush(&mut cur_segs, cur, start, &mut subpaths, raw_seg_count)?;
                let x = lex.req_number()?;
                let y = lex.req_number()?;
                cur = if active == b'm' {
                    cur + V::new(x, y)
                } else {
                    V::new(x, y)
                };
                start = cur;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                cmd = Some(if active == b'm' { b'l' } else { b'L' });
                continue;
            }
            b'L' | b'l' => {
                let x = lex.req_number()?;
                let y = lex.req_number()?;
                let to = if active == b'l' {
                    cur + V::new(x, y)
                } else {
                    V::new(x, y)
                };
                if cur.dist(to) > 1e-9 {
                    cur_segs.push(RawSeg::Line(cur, to));
                }
                cur = to;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'H' | b'h' => {
                let x = lex.req_number()?;
                let to = if active == b'h' {
                    V::new(cur.x + x, cur.y)
                } else {
                    V::new(x, cur.y)
                };
                if cur.dist(to) > 1e-9 {
                    cur_segs.push(RawSeg::Line(cur, to));
                }
                cur = to;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'V' | b'v' => {
                let y = lex.req_number()?;
                let to = if active == b'v' {
                    V::new(cur.x, cur.y + y)
                } else {
                    V::new(cur.x, y)
                };
                if cur.dist(to) > 1e-9 {
                    cur_segs.push(RawSeg::Line(cur, to));
                }
                cur = to;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'C' | b'c' => {
                let (x1, y1) = (lex.req_number()?, lex.req_number()?);
                let (x2, y2) = (lex.req_number()?, lex.req_number()?);
                let (x, y) = (lex.req_number()?, lex.req_number()?);
                let base = if active == b'c' { cur } else { V::ZERO };
                let (p1, p2, to) = (
                    base + V::new(x1, y1),
                    base + V::new(x2, y2),
                    base + V::new(x, y),
                );
                cur_segs.push(RawSeg::Cubic(cur, p1, p2, to));
                last_cubic_ctrl = Some(p2);
                last_quad_ctrl = None;
                cur = to;
            }
            b'S' | b's' => {
                let (x2, y2) = (lex.req_number()?, lex.req_number()?);
                let (x, y) = (lex.req_number()?, lex.req_number()?);
                let base = if active == b's' { cur } else { V::ZERO };
                let p1 = last_cubic_ctrl.map_or(cur, |c| cur * 2. - c);
                let (p2, to) = (base + V::new(x2, y2), base + V::new(x, y));
                cur_segs.push(RawSeg::Cubic(cur, p1, p2, to));
                last_cubic_ctrl = Some(p2);
                last_quad_ctrl = None;
                cur = to;
            }
            b'Q' | b'q' => {
                let (x1, y1) = (lex.req_number()?, lex.req_number()?);
                let (x, y) = (lex.req_number()?, lex.req_number()?);
                let base = if active == b'q' { cur } else { V::ZERO };
                let (p1, to) = (base + V::new(x1, y1), base + V::new(x, y));
                cur_segs.push(RawSeg::Quad(cur, p1, to));
                last_quad_ctrl = Some(p1);
                last_cubic_ctrl = None;
                cur = to;
            }
            b'T' | b't' => {
                let (x, y) = (lex.req_number()?, lex.req_number()?);
                let base = if active == b't' { cur } else { V::ZERO };
                let p1 = last_quad_ctrl.map_or(cur, |c| cur * 2. - c);
                let to = base + V::new(x, y);
                cur_segs.push(RawSeg::Quad(cur, p1, to));
                last_quad_ctrl = Some(p1);
                last_cubic_ctrl = None;
                cur = to;
            }
            b'A' | b'a' => {
                let rx = lex.req_number()?;
                let ry = lex.req_number()?;
                let rot = lex.req_number()?.to_radians();
                let large_arc = lex.next_flag()?;
                let sweep = lex.next_flag()?;
                let (x, y) = (lex.req_number()?, lex.req_number()?);
                let to = if active == b'a' {
                    cur + V::new(x, y)
                } else {
                    V::new(x, y)
                };
                if cur.dist(to) > 1e-9 {
                    cur_segs.push(RawSeg::Arc {
                        from: cur,
                        to,
                        rx,
                        ry,
                        x_rot_rad: rot,
                        large_arc,
                        sweep,
                    });
                }
                cur = to;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            b'Z' | b'z' => {
                flush(&mut cur_segs, cur, start, &mut subpaths, raw_seg_count)?;
                cur = start;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                cmd = None;
                continue;
            }
            other => {
                return Err(Error::model(format!(
                    "unsupported SVG path command '{}'",
                    other as char
                )));
            }
        }
        if cur_segs.len() > before_len {
            add_raw_segs(raw_seg_count, cur_segs.len() - before_len)?;
        }
    }
    flush(&mut cur_segs, cur, start, &mut subpaths, raw_seg_count)?;
    Ok(subpaths)
}

fn raw_elements_bbox(elements: &[RawElement]) -> Option<(V, V)> {
    let mut lo = V::new(f64::INFINITY, f64::INFINITY);
    let mut hi = V::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |p: V| {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
    };
    for elem in elements {
        let xf = elem.transform;
        for sp in &elem.subpaths {
            for seg in &sp.segs {
                match *seg {
                    RawSeg::Line(a, b) => {
                        add(xf.apply(a));
                        add(xf.apply(b));
                    }
                    RawSeg::Quad(p0, p1, p2) => {
                        for k in 0..=16 {
                            let t = k as f64 / 16.;
                            let u = 1. - t;
                            add(xf.apply(p0 * (u * u) + p1 * (2. * u * t) + p2 * (t * t)));
                        }
                    }
                    RawSeg::Cubic(p0, p1, p2, p3) => {
                        for k in 0..=24 {
                            let t = k as f64 / 24.;
                            let u = 1. - t;
                            let p = p0 * (u * u * u)
                                + p1 * (3. * u * u * t)
                                + p2 * (3. * u * t * t)
                                + p3 * (t * t * t);
                            add(xf.apply(p));
                        }
                    }
                    RawSeg::Arc {
                        from,
                        to,
                        rx,
                        ry,
                        x_rot_rad,
                        large_arc,
                        sweep,
                    } => {
                        if let Some((c, rx, ry, t1, dt)) =
                            arc_center_param(from, to, rx, ry, x_rot_rad, large_arc, sweep)
                        {
                            let (sr, cr) = x_rot_rad.sin_cos();
                            // Include exact transformed ellipse axis extrema when inside the arc span.
                            let ux = xf.a * cr * rx + xf.c * sr * rx;
                            let vx = -xf.a * sr * ry + xf.c * cr * ry;
                            let uy = xf.b * cr * rx + xf.d * sr * rx;
                            let vy = -xf.b * sr * ry + xf.d * cr * ry;
                            let eval_arc = |th: f64| {
                                let (ex, ey) = (rx * th.cos(), ry * th.sin());
                                xf.apply(V::new(c.x + cr * ex - sr * ey, c.y + sr * ex + cr * ey))
                            };
                            add(xf.apply(from));
                            add(xf.apply(to));
                            let lo_t = t1.min(t1 + dt);
                            let hi_t = t1.max(t1 + dt);
                            for base in [vy.atan2(uy), vx.atan2(ux)] {
                                for shift in [0., std::f64::consts::PI] {
                                    let a = base + shift;
                                    let lifted = lo_t + (a - lo_t).rem_euclid(TAU);
                                    if lifted <= hi_t + 1e-12 {
                                        add(eval_arc(lifted));
                                    }
                                }
                            }
                        } else {
                            add(xf.apply(from));
                            add(xf.apply(to));
                        }
                    }
                    RawSeg::Circle { center, radius } => {
                        // Exact affine-transformed circle extrema: c' ± (hypot(a, c)*r, hypot(b, d)*r).
                        let c = xf.apply(center);
                        let dx = xf.a.hypot(xf.c) * radius;
                        let dy = xf.b.hypot(xf.d) * radius;
                        add(V::new(c.x - dx, c.y - dy));
                        add(V::new(c.x + dx, c.y + dy));
                    }
                }
            }
        }
    }
    (lo.x <= hi.x && lo.y <= hi.y).then_some((lo, hi))
}

/// W3C SVG 1.1 Appendix F.6.5/F.6.6 endpoint-to-center arc parameterization.
fn arc_center_param(
    p1: V,
    p2: V,
    rx_in: f64,
    ry_in: f64,
    phi: f64,
    large_arc: bool,
    sweep: bool,
) -> Option<(V, f64, f64, f64, f64)> {
    let mut rx = rx_in.abs();
    let mut ry = ry_in.abs();
    if rx <= 1e-12 || ry <= 1e-12 || p1.dist(p2) <= 1e-12 {
        return None;
    }
    let (sp, cp) = phi.sin_cos();
    let dx = (p1.x - p2.x) * 0.5;
    let dy = (p1.y - p2.y) * 0.5;
    let x1p = cp * dx + sp * dy;
    let y1p = -sp * dx + cp * dy;

    let lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
    if lam > 1. {
        let s = lam.sqrt();
        rx *= s;
        ry *= s;
    }

    let rx2 = rx * rx;
    let ry2 = ry * ry;
    let x1p2 = x1p * x1p;
    let y1p2 = y1p * y1p;
    let num = (rx2 * ry2 - rx2 * y1p2 - ry2 * x1p2).max(0.);
    let den = rx2 * y1p2 + ry2 * x1p2;
    if den <= 1e-24 {
        return None;
    }
    let coef = (num / den).sqrt() * if large_arc == sweep { -1. } else { 1. };
    let cxp = coef * (rx * y1p / ry);
    let cyp = coef * (-ry * x1p / rx);
    let cx = cp * cxp - sp * cyp + (p1.x + p2.x) * 0.5;
    let cy = sp * cxp + cp * cyp + (p1.y + p2.y) * 0.5;

    let vec_angle = |u: V, v: V| -> f64 { u.cross(v).atan2(u.dot(v)) };
    let u = V::new((x1p - cxp) / rx, (y1p - cyp) / ry);
    let v = V::new((-x1p - cxp) / rx, (-y1p - cyp) / ry);
    let theta1 = vec_angle(V::new(1., 0.), u);
    let mut dtheta = vec_angle(u, v);
    if !sweep && dtheta > 0. {
        dtheta -= TAU;
    } else if sweep && dtheta < 0. {
        dtheta += TAU;
    }
    Some((V::new(cx, cy), rx, ry, theta1, dtheta))
}

/// Emit a line segment from continuous cursor `cur` to `target` without leaving micro-gaps.
fn emit_line(cur: &mut Option<V>, target: V, out: &mut Vec<Geom>) {
    match *cur {
        None => *cur = Some(target),
        Some(a) if a.dist(target) > 1e-7 => {
            out.push(Geom::Line { a, b: target });
            *cur = Some(target);
        }
        Some(_) => {}
    }
}

/// Exact de Casteljau flatness bound for quadratic Beziers (catches collinear overshoots/hairpins).
fn flatten_quad(p0: V, p1: V, p2: V, depth: usize, cur: &mut Option<V>, out: &mut Vec<Geom>) {
    let err = 0.5 * (p1 - (p0 + p2) * 0.5).norm();
    if depth >= MAX_BEZIER_DEPTH || err <= FLATNESS_MM {
        emit_line(cur, p2, out);
        return;
    }
    let q0 = (p0 + p1) * 0.5;
    let q1 = (p1 + p2) * 0.5;
    let m = (q0 + q1) * 0.5;
    flatten_quad(p0, q0, m, depth + 1, cur, out);
    flatten_quad(m, q1, p2, depth + 1, cur, out);
}

/// Wang / de Casteljau flatness upper bound for cubic Beziers (catches hairpins & S-curves).
fn flatten_cubic(
    p0: V,
    p1: V,
    p2: V,
    p3: V,
    depth: usize,
    cur: &mut Option<V>,
    out: &mut Vec<Geom>,
) {
    let err = 0.75
        * (p1 - p0.lerp(p3, 1. / 3.))
            .norm()
            .max((p2 - p0.lerp(p3, 2. / 3.)).norm());
    if depth >= MAX_BEZIER_DEPTH || err <= FLATNESS_MM {
        emit_line(cur, p3, out);
        return;
    }
    let p01 = (p0 + p1) * 0.5;
    let p12 = (p1 + p2) * 0.5;
    let p23 = (p2 + p3) * 0.5;
    let p012 = (p01 + p12) * 0.5;
    let p123 = (p12 + p23) * 0.5;
    let mid = (p012 + p123) * 0.5;
    flatten_cubic(p0, p01, p012, mid, depth + 1, cur, out);
    flatten_cubic(mid, p123, p23, p3, depth + 1, cur, out);
}

fn lower_subpath(sp: &RawSubpath, xf: Affine2) -> R<Vec<Geom>> {
    let sim_scale = xf.similarity_scale();
    let flip = xf.det() < 0.;
    let mut edges = Vec::new();
    let mut cur: Option<V> = None;

    for seg in &sp.segs {
        match *seg {
            RawSeg::Line(a, b) => {
                let (pa, pb) = (xf.apply(a), xf.apply(b));
                if cur.is_none() {
                    cur = Some(pa);
                }
                emit_line(&mut cur, pb, &mut edges);
            }
            RawSeg::Quad(p0, p1, p2) => {
                let (q0, q1, q2) = (xf.apply(p0), xf.apply(p1), xf.apply(p2));
                if cur.is_none() {
                    cur = Some(q0);
                }
                flatten_quad(cur.unwrap(), q1, q2, 0, &mut cur, &mut edges);
            }
            RawSeg::Cubic(p0, p1, p2, p3) => {
                let (q0, q1, q2, q3) = (xf.apply(p0), xf.apply(p1), xf.apply(p2), xf.apply(p3));
                if cur.is_none() {
                    cur = Some(q0);
                }
                flatten_cubic(cur.unwrap(), q1, q2, q3, 0, &mut cur, &mut edges);
            }
            RawSeg::Circle { center, radius } => {
                if let Some(scale) = sim_scale {
                    let g = Geom::Arc {
                        c: xf.apply(center),
                        r: radius * scale,
                        a0: 0.,
                        sweep: if flip { -TAU } else { TAU },
                    };
                    cur = Some(g.end());
                    edges.push(g);
                } else {
                    let max_r = radius * (xf.a.hypot(xf.b)).max(xf.c.hypot(xf.d)).max(1e-6);
                    let d_ang = (2. * (1. - (FLATNESS_MM / max_r).min(0.5)).acos())
                        .clamp(TAU / 512., FRAC_PI_2 * 0.5);
                    let steps = ((TAU / d_ang).ceil() as usize).clamp(16, 512);
                    let first = xf.apply(center + polar(0.) * radius);
                    cur = Some(first);
                    for k in 1..steps {
                        let next = xf.apply(center + polar(TAU * k as f64 / steps as f64) * radius);
                        emit_line(&mut cur, next, &mut edges);
                    }
                    emit_line(&mut cur, first, &mut edges);
                }
            }
            RawSeg::Arc {
                from,
                to,
                rx,
                ry,
                x_rot_rad,
                large_arc,
                sweep,
            } => {
                let p_from = xf.apply(from);
                let p_to = xf.apply(to);
                if cur.is_none() {
                    cur = Some(p_from);
                }
                let Some((c, rx, ry, t1, dt)) =
                    arc_center_param(from, to, rx, ry, x_rot_rad, large_arc, sweep)
                else {
                    emit_line(&mut cur, p_to, &mut edges);
                    continue;
                };
                let mut emitted_arc = false;
                if sim_scale.is_some() && (rx - ry).abs() <= 1e-7 * rx.max(ry) {
                    let cc = xf.apply(c);
                    let r_start = p_from.dist(cc);
                    let r_end = p_to.dist(cc);
                    if (r_start - r_end).abs() <= 1e-8 && r_start > 1e-7 {
                        let r = 0.5 * (r_start + r_end);
                        let a0 = angle(p_from - cc);
                        let a1 = angle(p_to - cc);
                        let raw_sweep = if flip { -dt } else { dt };
                        // Adjust sweep to hit exact `a1` modulo TAU while preserving sign and large-arc parity.
                        let mut exact_sweep = a1 - a0;
                        if raw_sweep > 0. {
                            while exact_sweep <= 0. {
                                exact_sweep += TAU;
                            }
                            if (exact_sweep - raw_sweep).abs() > std::f64::consts::PI {
                                exact_sweep = raw_sweep;
                            }
                        } else {
                            while exact_sweep >= 0. {
                                exact_sweep -= TAU;
                            }
                            if (exact_sweep - raw_sweep).abs() > std::f64::consts::PI {
                                exact_sweep = raw_sweep;
                            }
                        }
                        if exact_sweep.abs() * r > 1e-7 {
                            // Bridge any tiny prior cursor drift to `p_from`.
                            if let Some(prev) = cur
                                && prev.dist(p_from) > 1e-9
                            {
                                if prev.dist(p_from) <= 1e-5
                                    && let Some(Geom::Line { a, b }) = edges.last_mut()
                                    && a.dist(p_from) > 1e-9
                                {
                                    *b = p_from;
                                } else {
                                    edges.push(Geom::Line { a: prev, b: p_from });
                                }
                            }
                            let g = Geom::Arc {
                                c: cc,
                                r,
                                a0,
                                sweep: exact_sweep,
                            };
                            cur = Some(g.end());
                            edges.push(g);
                            emitted_arc = true;
                        }
                    }
                }
                if !emitted_arc {
                    let (sr, cr) = x_rot_rad.sin_cos();
                    let max_r = rx.max(ry) * (xf.a.hypot(xf.b)).max(xf.c.hypot(xf.d)).max(1e-6);
                    let d_ang = (2. * (1. - (FLATNESS_MM / max_r).min(0.5)).acos())
                        .clamp(TAU / 512., FRAC_PI_2 * 0.5);
                    let steps = ((dt.abs() / d_ang).ceil() as usize).clamp(4, 512);
                    for k in 1..=steps {
                        let next = if k == steps {
                            p_to
                        } else {
                            let th = t1 + dt * (k as f64 / steps as f64);
                            let (ex, ey) = (rx * th.cos(), ry * th.sin());
                            xf.apply(V::new(c.x + cr * ex - sr * ey, c.y + sr * ex + cr * ey))
                        };
                        emit_line(&mut cur, next, &mut edges);
                    }
                }
            }
        }
        if edges.len() > MAX_SVG_SEGMENTS {
            return Err(Error::model("SVG complexity limit exceeded"));
        }
    }

    // Ring-stitching pass: guarantee strict endpoint continuity across every adjacent pair
    // (including arc-ending closures and single non-full-arc loops).
    if edges.len() == 1 {
        let g = &edges[0];
        let gap = g.end().dist(g.start());
        if gap > 1e-9 {
            edges.push(Geom::Line {
                a: g.end(),
                b: g.start(),
            });
        }
    } else if edges.len() >= 2 {
        let mut stitched = Vec::with_capacity(edges.len());
        let n = edges.len();
        for i in 0..n {
            let next = (i + 1) % n;
            let end_i = edges[i].end();
            let start_next = edges[next].start();
            let gap = end_i.dist(start_next);
            if gap > 1e-9 && gap <= 1e-5 {
                if let Geom::Line { a, b } = &mut edges[i]
                    && a.dist(start_next) > 1e-9
                {
                    *b = start_next;
                } else if let Geom::Line { a, b } = &mut edges[next]
                    && end_i.dist(*b) > 1e-9
                {
                    *a = end_i;
                }
            }
        }
        for i in 0..n {
            let cur_e = edges[i].clone();
            let next_start = edges[(i + 1) % n].start();
            let end_i = cur_e.end();
            stitched.push(cur_e);
            if end_i.dist(next_start) > 1e-9 {
                stitched.push(Geom::Line {
                    a: end_i,
                    b: next_start,
                });
            }
        }
        edges = stitched;
    }

    Ok(edges)
}

fn signed_area(edges: &[Geom]) -> f64 {
    let mut area = 0.;
    for g in edges {
        match *g {
            Geom::Line { a, b } => area += 0.5 * a.cross(b),
            Geom::Arc { r, sweep, .. } => {
                let a = g.start();
                let b = g.end();
                area += 0.5 * a.cross(b) + 0.5 * r * r * (sweep - sweep.sin());
            }
        }
    }
    area
}

/// Interior witness point for a simple CCW loop (nudged slightly inward along the
/// inward normal at the midpoint of the longest segment).
fn interior_probe(r: &Region) -> Option<V> {
    let lp = r.loops.first()?;
    let seg = lp
        .segs
        .iter()
        .max_by(|a, b| a.geom.len().total_cmp(&b.geom.len()))?;
    let mid = seg.geom.at(0.5);
    let t = seg.geom.tangent(0.5);
    let inward = V::new(-t.y, t.x);
    let mut eps = (seg.geom.len() * 1e-3).clamp(1e-5, 1e-2);
    for _ in 0..8 {
        let p = mid + inward * eps;
        if r.contains(p) {
            return Some(p);
        }
        eps *= 0.25;
    }
    Some(mid)
}

fn symmetric_diff(a: Region, b: Region) -> R<Region> {
    let a_minus_b = combine(a.clone(), b.clone(), Bool::Cut)?;
    let b_minus_a = combine(b, a, Bool::Cut)?;
    if a_minus_b.loops.is_empty() {
        Ok(b_minus_a)
    } else if b_minus_a.loops.is_empty() {
        Ok(a_minus_b)
    } else {
        combine(a_minus_b, b_minus_a, Bool::Add)
    }
}

fn build_element_region(
    elem: &RawElement,
    xf: Affine2,
    total_segs: &mut usize,
) -> R<Option<Region>> {
    let mut loops: Vec<(Region, f64, V)> = Vec::new();
    for sp in &elem.subpaths {
        let edges = lower_subpath(sp, xf)?;
        if edges.is_empty() {
            continue;
        }
        *total_segs = total_segs.saturating_add(edges.len());
        if *total_segs > MAX_SVG_SEGMENTS {
            return Err(Error::model("SVG complexity limit exceeded"));
        }
        let area = signed_area(&edges);
        if area.abs() <= 1e-8 {
            continue;
        }
        let reg = outline(edges)?;
        let Some(probe) = interior_probe(&reg) else {
            continue;
        };
        loops.push((reg, area, probe));
    }
    if loops.is_empty() {
        return Ok(None);
    }
    if loops.len() == 1 {
        return Ok(Some(loops.pop().unwrap().0));
    }

    // Exact `evenodd` semantics via symmetric difference handles disjoint, nested holes,
    // islands-in-holes, and partially overlapping subpaths identically without probe assumptions.
    if elem.even_odd {
        let mut iter = loops.into_iter().map(|(r, _, _)| r);
        let mut acc = iter.next().unwrap();
        for reg in iter {
            acc = if acc.loops.is_empty() {
                reg
            } else {
                symmetric_diff(acc, reg)?
            };
        }
        return Ok((!acc.loops.is_empty()).then_some(acc));
    }

    // Nonzero fill-rule: sort strictly larger loops first so parent regions precede children.
    loops.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));

    let n = loops.len();
    let mut depths = vec![0usize; n];
    let mut windings = vec![0i32; n];
    for i in 0..n {
        let sign_i = if loops[i].1 > 0. { 1 } else { -1 };
        windings[i] = sign_i;
        for j in 0..i {
            if loops[j].0.contains(loops[i].2) {
                depths[i] += 1;
                windings[i] += if loops[j].1 > 0. { 1 } else { -1 };
            }
        }
    }

    // Detect partially overlapping opposite-winding subpaths (non-nested crossing loops):
    // for two non-nested opposite-winding loops, nonzero winding cancels inside their
    // intersection and stays nonzero outside (exact symmetric difference).
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by_key(|&i| depths[i]);

    let mut acc: Option<Region> = None;
    let mut acc_sign: i32 = 0;
    for i in order {
        let sign_i = if loops[i].1 > 0. { 1 } else { -1 };
        let reg = loops[i].0.clone();
        if depths[i] == 0 {
            acc = match acc {
                None => {
                    acc_sign = sign_i;
                    Some(reg)
                }
                Some(cur) if cur.loops.is_empty() => {
                    acc_sign = sign_i;
                    Some(reg)
                }
                Some(cur) if sign_i == acc_sign => Some(combine(cur, reg, Bool::Add)?),
                Some(cur) => Some(symmetric_diff(cur, reg)?),
            };
        } else {
            let is_fill = windings[i] != 0;
            acc = match (acc, is_fill) {
                (None, true) => Some(reg),
                (None, false) => None,
                (Some(cur), true) => Some(combine(cur, reg, Bool::Add)?),
                (Some(cur), false) => Some(combine(cur, reg, Bool::Cut)?),
            };
        }
    }
    Ok(acc.filter(|r| !r.loops.is_empty()))
}
