//! Standard ISO metric (coarse and fine) and Unified fractional thread designation
//! parser shared by `hole(..., thread: ...)` and AP242 semantic thread export.

/// Parsed semantic parameters of a standard thread designation.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct ThreadSpec {
    /// Canonical thread designation without fit class or hand (e.g. `"M4x0.7"`, `"1/4-20 UNC"`).
    pub qualifier: String,
    /// ISO 10303-242 thread form (`"M"`, `"UNC"`, `"UNF"`, or `"UN"`).
    pub form: String,
    /// Nominal major diameter in millimetres.
    pub major_mm: f64,
    /// Pitch in millimetres.
    pub pitch_mm: f64,
    /// ISO 68-1 / ASME B1.1 pitch diameter (`D - 0.649519 * P`) in millimetres.
    pub pitch_diameter_mm: f64,
    /// ISO 68-1 / ASME B1.1 minor diameter (`D - 1.082532 * P`) in millimetres.
    pub minor_diameter_mm: f64,
    /// Tapping-drill pilot diameter in millimetres.
    pub pilot_mm: f64,
    /// Explicit fit class suffix if written in the designation (e.g. `"6H"`, `"7H"`, `"2B"`).
    pub fit_class: Option<String>,
    /// True when left-hand (`LH`) was explicitly written.
    pub left: bool,
    /// True for Unified inch threads (default fit class `2B`/`2A`), false for ISO metric (`6H`/`6g`).
    pub unified: bool,
}

#[cfg(any(feature = "ap242", test))]
impl ThreadSpec {
    /// Fit class to emit in AP242: explicit suffix if present, otherwise standard default.
    pub(crate) fn default_fit_class(&self, internal: bool) -> String {
        if let Some(class) = &self.fit_class {
            return class.clone();
        }
        if self.unified {
            if internal { "2B" } else { "2A" }.to_owned()
        } else {
            if internal { "6H" } else { "6g" }.to_owned()
        }
    }
}

/// ISO 261 / ISO 724 / ISO 2306 standard metric coarse thread table:
/// `(designation, major_mm, pitch_mm, pilot_mm)`.
/// Existing M2–M12 tapping-drill pilot diameters are preserved bit-for-bit.
const ISO_METRIC_COARSE: &[(&str, f64, f64, f64)] = &[
    ("M1", 1.0, 0.25, 0.75),
    ("M1.1", 1.1, 0.25, 0.85),
    ("M1.2", 1.2, 0.25, 0.95),
    ("M1.4", 1.4, 0.3, 1.1),
    ("M1.6", 1.6, 0.35, 1.25),
    ("M1.8", 1.8, 0.35, 1.45),
    ("M2", 2.0, 0.4, 1.6),
    ("M2.2", 2.2, 0.45, 1.75),
    ("M2.5", 2.5, 0.45, 2.05),
    ("M3", 3.0, 0.5, 2.5),
    ("M3.5", 3.5, 0.6, 2.9),
    ("M4", 4.0, 0.7, 3.3),
    ("M4.5", 4.5, 0.75, 3.7),
    ("M5", 5.0, 0.8, 4.2),
    ("M6", 6.0, 1.0, 5.0),
    ("M8", 8.0, 1.25, 6.8),
    ("M10", 10.0, 1.5, 8.5),
    ("M12", 12.0, 1.75, 10.2),
    ("M14", 14.0, 2.0, 12.0),
    ("M16", 16.0, 2.0, 14.0),
    ("M18", 18.0, 2.5, 15.5),
    ("M20", 20.0, 2.5, 17.5),
    ("M22", 22.0, 2.5, 19.5),
    ("M24", 24.0, 3.0, 21.0),
    ("M27", 27.0, 3.0, 24.0),
    ("M30", 30.0, 3.5, 26.5),
    ("M33", 33.0, 3.5, 29.5),
    ("M36", 36.0, 4.0, 32.0),
    ("M39", 39.0, 4.0, 35.0),
    ("M42", 42.0, 4.5, 37.5),
    ("M45", 45.0, 4.5, 40.5),
    ("M48", 48.0, 5.0, 43.0),
    ("M52", 52.0, 5.0, 47.0),
    ("M56", 56.0, 5.5, 50.5),
    ("M60", 60.0, 5.5, 54.5),
    ("M64", 64.0, 6.0, 58.0),
];

const UNIFIED_SERIES: &[((u32, u32, u32), &str)] = &[
    ((1, 4, 20), "UNC"),
    ((5, 16, 18), "UNC"),
    ((3, 8, 16), "UNC"),
    ((7, 16, 14), "UNC"),
    ((1, 2, 13), "UNC"),
    ((9, 16, 12), "UNC"),
    ((5, 8, 11), "UNC"),
    ((3, 4, 10), "UNC"),
    ((7, 8, 9), "UNC"),
    ((1, 4, 28), "UNF"),
    ((5, 16, 24), "UNF"),
    ((3, 8, 24), "UNF"),
    ((7, 16, 20), "UNF"),
    ((1, 2, 20), "UNF"),
    ((9, 16, 18), "UNF"),
    ((5, 8, 18), "UNF"),
    ((3, 4, 16), "UNF"),
    ((7, 8, 14), "UNF"),
];

fn round4(v: f64) -> f64 {
    (v * 10_000.0).round() / 10_000.0
}

fn fmt_num(v: f64) -> String {
    let r = round4(v);
    if (r - r.round()).abs() < 1e-9 {
        format!("{}", r.round() as i64)
    } else {
        let s = format!("{r:.4}");
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    }
}

fn is_plain_uint(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit())
}

fn is_plain_decimal(s: &str) -> bool {
    if s.is_empty() || !s.is_ascii() {
        return false;
    }
    let mut parts = s.split('.');
    let Some(int_part) = parts.next() else {
        return false;
    };
    if int_part.is_empty() || !int_part.bytes().all(|b| b.is_ascii_digit()) {
        return false;
    }
    match parts.next() {
        None => true,
        Some(frac_part) => {
            parts.next().is_none()
                && !frac_part.is_empty()
                && frac_part.bytes().all(|b| b.is_ascii_digit())
        }
    }
}

fn validate_physical_spec(
    spec: ThreadSpec,
    err: impl FnOnce() -> String,
) -> Result<ThreadSpec, String> {
    if !(0.25..=1000.0).contains(&spec.major_mm)
        || !(0.05..=50.0).contains(&spec.pitch_mm)
        || spec.minor_diameter_mm <= 0.0
        || spec.pitch_diameter_mm <= 0.0
        || spec.pilot_mm <= 0.0
        || spec.pilot_mm >= spec.major_mm
        || spec.pitch_mm <= 0.0
    {
        return Err(err());
    }
    Ok(spec)
}

pub(crate) fn is_valid_fit_class(s: &str) -> bool {
    if s.is_empty() || s.len() > 8 || !s.is_ascii() {
        return false;
    }
    let bytes = s.as_bytes();
    if !bytes[0].is_ascii_digit() || bytes[0] == b'0' {
        return false;
    }
    bytes.iter().any(u8::is_ascii_alphabetic) && bytes.iter().all(u8::is_ascii_alphanumeric)
}

fn build_spec(
    qualifier: String,
    form: &str,
    [major_mm, pitch_mm, pilot_mm]: [f64; 3],
    fit_class: Option<String>,
    left: bool,
    unified: bool,
) -> ThreadSpec {
    // ISO 68-1 / ASME B1.1 60-degree basic profile:
    // H = (sqrt(3)/2) * P; D2 = D - 3/4 H = D - 0.649519 P; D1 = D - 5/4 H = D - 1.082532 P.
    let pitch_diameter_mm = round4(major_mm - 0.649_519 * pitch_mm);
    let minor_diameter_mm = round4(major_mm - 1.082_532 * pitch_mm);
    ThreadSpec {
        qualifier,
        form: form.to_owned(),
        major_mm,
        pitch_mm,
        pitch_diameter_mm,
        minor_diameter_mm,
        pilot_mm,
        fit_class,
        left,
        unified,
    }
}

/// Parse an ISO metric coarse (`M1`–`M64`), ISO metric fine (`M<D>x<P>`), or
/// Unified fractional (`<num>/<den>-<tpi>[ UNC|UNF|UN]`) thread designation,
/// with optional fit class (`-6H`, `-6g`, `-2B`, `-2A`) and hand (`LH` / `RH`).
pub(crate) fn parse_thread_spec(raw: &str) -> Result<ThreadSpec, String> {
    let err = || {
        format!(
            "unknown thread designation {raw:?} (supported ISO metric coarse M1–M64, metric fine M<D>x<P>, or Unified fractional e.g. 1/4-20, 3/4-16)"
        )
    };
    let mut s = raw.trim();
    if s.is_empty() {
        return Err(err());
    }
    let mut left = false;
    if let Some(head) = s
        .strip_suffix(" LH")
        .or_else(|| s.strip_suffix("-LH"))
        .map(str::trim_end)
    {
        left = true;
        s = head;
    } else if let Some(head) = s
        .strip_suffix(" RH")
        .or_else(|| s.strip_suffix("-RH"))
        .map(str::trim_end)
    {
        s = head;
    }

    if s.starts_with('M') {
        let (core, fit_class) = if let Some((c, cls)) = s.split_once('-') {
            let cls = cls.trim();
            if !is_valid_fit_class(cls) {
                return Err(err());
            }
            (c.trim(), Some(cls.to_owned()))
        } else {
            (s, None)
        };

        // Metric fine: M<D>x<P> or M<D>×<P>
        if let Some((d_str, p_str)) = core
            .strip_prefix('M')
            .and_then(|rest| rest.split_once('x').or_else(|| rest.split_once('×')))
        {
            if !is_plain_decimal(d_str) || !is_plain_decimal(p_str) {
                return Err(err());
            }
            let d: f64 = d_str.parse().map_err(|_| err())?;
            let p: f64 = p_str.parse().map_err(|_| err())?;
            if !d.is_finite()
                || !p.is_finite()
                || !(0.25..=1000.0).contains(&d)
                || !(0.05..=50.0).contains(&p)
                || p >= 0.5 * d
            {
                return Err(err());
            }
            let major_mm = round4(d);
            let pitch_mm = round4(p);
            let pilot_mm = d - p;
            let qualifier = format!("M{}x{}", fmt_num(major_mm), fmt_num(pitch_mm));
            return validate_physical_spec(
                build_spec(
                    qualifier,
                    "M",
                    [major_mm, pitch_mm, pilot_mm],
                    fit_class,
                    left,
                    false,
                ),
                err,
            );
        }

        // Metric coarse table lookup (rejects non-standard sizes like M7 and M99).
        if let Some(&(_, major_mm, pitch_mm, pilot_mm)) =
            ISO_METRIC_COARSE.iter().find(|&&(k, _, _, _)| k == core)
        {
            let qualifier = format!("M{}x{}", fmt_num(major_mm), fmt_num(pitch_mm));
            return Ok(build_spec(
                qualifier,
                "M",
                [major_mm, pitch_mm, pilot_mm],
                fit_class,
                left,
                false,
            ));
        }
        return Err(err());
    }

    // Unified fractional: "<num>/<den>-<tpi>[ UNC|UNF|UN][-<class>]"
    let (frac_part, rest) = s.split_once('-').ok_or_else(err)?;
    let (num_str, den_str) = frac_part.trim().split_once('/').ok_or_else(err)?;
    if !is_plain_uint(num_str) || !is_plain_uint(den_str) {
        return Err(err());
    }
    let num: u32 = num_str.parse().map_err(|_| err())?;
    let den: u32 = den_str.parse().map_err(|_| err())?;
    if num == 0
        || num.is_multiple_of(2)
        || !matches!(den, 2 | 4 | 8 | 16 | 32)
        || (num as f64 / den as f64) > 4.0
    {
        return Err(err());
    }

    // Split optional fit class suffix after second '-' (e.g. "20-2B" or "20 UNC-2B")
    let (tpi_and_series, fit_class) = if let Some((head, cls)) = rest.split_once('-') {
        let cls = cls.trim();
        if !is_valid_fit_class(cls) {
            return Err(err());
        }
        (head.trim(), Some(cls.to_owned()))
    } else {
        (rest.trim(), None)
    };

    let mut parts = tpi_and_series.split_whitespace();
    let tpi_str = parts.next().ok_or_else(err)?;
    if !is_plain_decimal(tpi_str) {
        return Err(err());
    }
    let tpi: f64 = tpi_str.parse().map_err(|_| err())?;
    let explicit_series = parts.next();
    let trailing_class = parts.next();
    if parts.next().is_some() {
        return Err(err());
    }
    let (series_opt, fit_class) = match (explicit_series, trailing_class, fit_class) {
        (Some(ser), None, cls) if matches!(ser, "UNC" | "UNF" | "UN") => (Some(ser), cls),
        (Some(ser), Some(cls2), None)
            if matches!(ser, "UNC" | "UNF" | "UN") && is_valid_fit_class(cls2) =>
        {
            (Some(ser), Some(cls2.to_owned()))
        }
        (None, None, cls) => (None, cls),
        _ => return Err(err()),
    };

    if !tpi.is_finite() || tpi <= 0.0 {
        return Err(err());
    }
    let major_mm = (num as f64 / den as f64) * 25.4;
    let pitch_mm = 25.4 / tpi;
    if !pitch_mm.is_finite()
        || !(0.25..=1000.0).contains(&major_mm)
        || !(0.05..=50.0).contains(&pitch_mm)
        || pitch_mm >= 0.5 * major_mm
    {
        return Err(err());
    }
    let tpi_u32 = if (tpi - tpi.round()).abs() < 1e-9 && tpi >= 1.0 {
        Some(tpi.round() as u32)
    } else {
        None
    };
    // The independently verified explicit-pitch geometry uses D - P
    // without metadata rounding. For integral TPI, subtract the two
    // exact rational inch quantities before converting to millimetres.
    let pilot_mm = if let Some(t) = tpi_u32.filter(|&t| t as f64 == tpi) {
        let difference = u64::from(num) * u64::from(t) - u64::from(den);
        difference as f64 / (u64::from(den) * u64::from(t)) as f64 * 25.4
    } else {
        major_mm - pitch_mm
    };
    let series = series_opt.unwrap_or_else(|| {
        tpi_u32
            .and_then(|t| {
                UNIFIED_SERIES
                    .iter()
                    .find(|&&(k, _)| k == (num, den, t))
                    .map(|&(_, s)| s)
            })
            .unwrap_or("UN")
    });
    let qualifier = format!("{num}/{den}-{} {series}", fmt_num(tpi));
    validate_physical_spec(
        build_spec(
            qualifier,
            series,
            [round4(major_mm), round4(pitch_mm), pilot_mm],
            fit_class,
            left,
            true,
        ),
        err,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_iso_coarse_fine_and_unified_designations() {
        let m4 = parse_thread_spec("M4").unwrap();
        assert_eq!(m4.major_mm, 4.0);
        assert_eq!(m4.pitch_mm, 0.7);
        assert_eq!(m4.pilot_mm, 3.3);
        assert_eq!(m4.qualifier, "M4x0.7");
        assert_eq!(m4.form, "M");
        assert_eq!(m4.default_fit_class(true), "6H");
        assert_eq!(m4.default_fit_class(false), "6g");

        let m16 = parse_thread_spec("M1.6").unwrap();
        assert_eq!(m16.pilot_mm, 1.25);
        assert_eq!(m16.pitch_mm, 0.35);

        let m10x1 = parse_thread_spec("M10x1-7H LH").unwrap();
        assert_eq!(m10x1.major_mm, 10.0);
        assert_eq!(m10x1.pitch_mm, 1.0);
        assert_eq!(m10x1.pilot_mm, 9.0);
        assert_eq!(m10x1.qualifier, "M10x1");
        assert_eq!(m10x1.fit_class.as_deref(), Some("7H"));
        assert!(m10x1.left);

        let q20 = parse_thread_spec("1/4-20").unwrap();
        assert_eq!(q20.form, "UNC");
        assert_eq!(q20.qualifier, "1/4-20 UNC");
        assert!((q20.major_mm - 6.35).abs() < 1e-4);
        assert!((q20.pitch_mm - 1.27).abs() < 1e-4);
        assert!((q20.pilot_mm - 5.08).abs() < 1e-4);
        assert_eq!(q20.default_fit_class(true), "2B");
        assert_eq!(q20.default_fit_class(false), "2A");

        let three_q = parse_thread_spec("3/4-16").unwrap();
        assert_eq!(three_q.form, "UNF");
        assert_eq!(three_q.qualifier, "3/4-16 UNF");
        assert!((three_q.pilot_mm - 17.4625).abs() < 1e-4);

        for bad in ["M7", "M99", "UNC", "", "M4x3", "1/3-20", "M4-bad"] {
            assert!(parse_thread_spec(bad).is_err(), "should reject {bad:?}");
        }
    }
}
