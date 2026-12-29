//! Zero-dependency TTY styling, rustc-style source snippets, and typo suggestions.

use std::{
    env, fs,
    io::{self, IsTerminal},
    path::Path,
};

/// Maximum file size (2 MiB) read when rendering a source context snippet.
const MAX_SNIPPET_FILE_BYTES: u64 = 2 * 1024 * 1024;

/// Lightweight ANSI styling helper that automatically disables color when
/// output is not a terminal or when `NO_COLOR` is set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Style {
    color: bool,
}

impl Style {
    pub fn stdout() -> Self {
        Self {
            color: should_color(io::stdout().is_terminal()),
        }
    }

    pub fn stderr() -> Self {
        Self {
            color: should_color(io::stderr().is_terminal()),
        }
    }

    #[cfg(test)]
    pub fn plain() -> Self {
        Self { color: false }
    }

    #[cfg(test)]
    pub fn forced() -> Self {
        Self { color: true }
    }

    pub fn is_colored(self) -> bool {
        self.color
    }

    fn wrap(self, code: &str, text: &str) -> String {
        if self.color {
            format!("\x1b[{code}m{text}\x1b[0m")
        } else {
            text.to_owned()
        }
    }

    pub fn bold(self, text: &str) -> String {
        self.wrap("1", text)
    }

    pub fn dim(self, text: &str) -> String {
        self.wrap("2", text)
    }

    pub fn cyan(self, text: &str) -> String {
        self.wrap("36", text)
    }

    pub fn bold_red(self, text: &str) -> String {
        self.wrap("1;31", text)
    }

    pub fn bold_green(self, text: &str) -> String {
        self.wrap("1;32", text)
    }

    pub fn bold_yellow(self, text: &str) -> String {
        self.wrap("1;33", text)
    }

    pub fn bold_cyan(self, text: &str) -> String {
        self.wrap("1;36", text)
    }
}

fn should_color(is_tty: bool) -> bool {
    // Per https://no-color.org/, any non-empty NO_COLOR disables ANSI escapes.
    if env::var_os("NO_COLOR").is_some_and(|v| !v.is_empty()) {
        return false;
    }
    if env::var_os("CLICOLOR_FORCE").is_some_and(|v| !v.is_empty() && v != "0") {
        return true;
    }
    if env::var_os("TERM").is_some_and(|v| v == "dumb") {
        return false;
    }
    is_tty
}

/// Compute Damerau-Levenshtein (optimal string alignment) edit distance so
/// adjacent character transpositions (e.g. `jgi` -> `jig`, `biuld` -> `build`)
/// count as a single edit.
pub fn levenshtein(a: &str, b: &str) -> usize {
    let a_chars: Vec<char> = a.chars().collect();
    let b_chars: Vec<char> = b.chars().collect();
    let m = a_chars.len();
    let n = b_chars.len();
    if m == 0 {
        return n;
    }
    if n == 0 {
        return m;
    }
    let mut prev_prev = vec![0; n + 1];
    let mut prev: Vec<usize> = (0..=n).collect();
    let mut curr = vec![0; n + 1];
    for i in 0..m {
        curr[0] = i + 1;
        for j in 0..n {
            let cost = usize::from(a_chars[i] != b_chars[j]);
            let mut val = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
            if i > 0 && j > 0 && a_chars[i] == b_chars[j - 1] && a_chars[i - 1] == b_chars[j] {
                val = val.min(prev_prev[j - 1] + 1);
            }
            curr[j + 1] = val;
        }
        std::mem::swap(&mut prev_prev, &mut prev);
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[n]
}

/// Return the closest candidate to `input` within a conservative edit threshold.
pub fn did_you_mean<'a>(
    input: &str,
    candidates: impl IntoIterator<Item = &'a str>,
) -> Option<&'a str> {
    let needle = input.trim();
    if needle.is_empty() {
        return None;
    }
    let needle_lc = needle.to_ascii_lowercase();
    let needle_len = needle_lc.chars().count();
    let max_dist = match needle_len {
        0..=1 => return None,
        2..=3 => 1,
        4..=6 => 2,
        _ => 3,
    };
    let mut best: Option<(&'a str, usize)> = None;
    for cand in candidates {
        let cand_lc = cand.to_ascii_lowercase();
        if cand_lc == needle_lc {
            // Exact case-only match (e.g. "Build" -> "build") is always the best hint.
            return Some(cand);
        }
        let dist = levenshtein(&needle_lc, &cand_lc);
        if dist <= max_dist && dist < needle_len {
            let replace = match best {
                None => true,
                Some((prev_cand, prev_dist)) => {
                    dist < prev_dist || (dist == prev_dist && cand < prev_cand)
                }
            };
            if replace {
                best = Some((cand, dist));
            }
        }
    }
    best.map(|(c, _)| c)
}

/// Format an inline typo suggestion suffix, e.g. `" (did you mean 'build'?)"`.
pub fn did_you_mean_suffix<'a>(
    input: &str,
    candidates: impl IntoIterator<Item = &'a str>,
) -> String {
    match did_you_mean(input, candidates) {
        Some(suggestion) => format!(" (did you mean '{suggestion}'?)"),
        None => String::new(),
    }
}

/// Render a rustc-style single-line source snippet with line gutter and column caret.
/// Returns `None` if `file` cannot be read or `line` is out of bounds.
pub fn format_source_snippet(
    file: &Path,
    line: usize,
    column: usize,
    style: Style,
) -> Option<String> {
    if line == 0 || file.as_os_str().is_empty() {
        return None;
    }
    let meta = fs::metadata(file).ok()?;
    if !meta.is_file() || meta.len() > MAX_SNIPPET_FILE_BYTES {
        return None;
    }
    let source = fs::read_to_string(file).ok()?;
    format_source_snippet_from_str(&source, line, column, style)
}

/// Render a source snippet from an in-memory source string (1-based `line` and `column`).
pub fn format_source_snippet_from_str(
    source: &str,
    line: usize,
    column: usize,
    style: Style,
) -> Option<String> {
    if line == 0 {
        return None;
    }
    let raw_line = source.lines().nth(line - 1)?;
    // Strip trailing '\r' if CRLF, and expand tabs to 4 spaces consistently for display + caret.
    let raw_line = raw_line.strip_suffix('\r').unwrap_or(raw_line);
    let mut display_line = String::with_capacity(raw_line.len());
    let mut caret_col = 0usize;
    let target_char_idx = column.saturating_sub(1);
    let mut char_idx = 0usize;
    for ch in raw_line.chars() {
        if char_idx < target_char_idx {
            caret_col += if ch == '\t' { 4 } else { 1 };
        }
        if ch == '\t' {
            display_line.push_str("    ");
        } else {
            display_line.push(ch);
        }
        char_idx += 1;
    }
    if target_char_idx > char_idx {
        caret_col = display_line.chars().count();
    }

    let line_num = line.to_string();
    let pad = " ".repeat(line_num.len());
    let pipe = style.cyan("|");
    let num_styled = style.cyan(&line_num);
    let caret = style.bold_red("^");
    let spaces = " ".repeat(caret_col);

    Some(format!(
        "  {pad} {pipe}\n  {num_styled} {pipe} {display_line}\n  {pad} {pipe} {spaces}{caret}"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn did_you_mean_handles_common_typos() {
        let cmds = [
            "check",
            "build",
            "render",
            "info",
            "inspect",
            "completions",
            "new",
        ];
        assert_eq!(did_you_mean("biuld", cmds), Some("build"));
        assert_eq!(did_you_mean("chck", cmds), Some("check"));
        assert_eq!(did_you_mean("Build", cmds), Some("build"));
        assert_eq!(did_you_mean("completins", cmds), Some("completions"));
        assert_eq!(did_you_mean("zzzzzzzz", cmds), None);
        assert_eq!(did_you_mean("a", cmds), None);
    }

    #[test]
    fn source_snippet_aligns_caret_with_utf8_and_tabs() {
        let src = "partdown 2\npart \"Ø\" {\n\tbad = wobble(1)\n}";
        let plain = format_source_snippet_from_str(src, 2, 10, Style::plain()).unwrap();
        let lines: Vec<&str> = plain.lines().collect();
        assert_eq!(lines.len(), 3);
        assert_eq!(lines[1], "  2 | part \"Ø\" {");
        // Column 10 is '{' (index 9 in chars), so 9 spaces before '^'.
        assert_eq!(lines[2], "    |          ^");

        let tab_snip = format_source_snippet_from_str(src, 3, 2, Style::plain()).unwrap();
        let tab_lines: Vec<&str> = tab_snip.lines().collect();
        assert_eq!(tab_lines[1], "  3 |     bad = wobble(1)");
        assert_eq!(tab_lines[2], "    |     ^");

        let colored = format_source_snippet_from_str(src, 2, 10, Style::forced()).unwrap();
        assert!(colored.contains("\x1b["));
    }
}
