//! Structured error types across parsing, evaluation, geometry, export, and rendering.

use std::fmt;

/// Pipeline stage / failure category for a [`PartUp`](crate) error.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ErrorKind {
    /// Lexing, syntax, version header, or structural declaration error.
    Syntax,
    /// Evaluation, binding, type/unit, constraint, planar profile, or assembly error.
    Model,
    /// B-rep modeling, boolean, sweep, finish, or topology validation error.
    Kernel,
    /// STEP or AP242 export serialization error.
    Export,
    /// Tessellation, PNG preview rendering, or cross-section slicing error.
    Render,
    /// Filesystem, sibling import, or STEP/STL file loading error.
    Io,
    /// A Cargo feature (`experimental` or `ap242`) is required but not enabled.
    FeatureDisabled,
    /// Invalid option specification (view, clip, slice spec, etc.).
    Usage,
}

/// Optional source location associated with an [`Error`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Location {
    /// Sibling filename (e.g. `child.part`) when the failure originated in an imported file.
    pub file: Option<String>,
    /// Zero-based UTF-8 byte offset within the source file, when known.
    pub byte: Option<usize>,
    /// One-based line number within the source file, when known.
    pub line: Option<usize>,
    /// One-based character column within the source file, when known.
    pub column: Option<usize>,
}

impl Location {
    /// Returns `true` when no file, byte offset, or line/column is recorded.
    pub fn is_empty(&self) -> bool {
        self.file.is_none() && self.byte.is_none() && self.line.is_none() && self.column.is_none()
    }

    /// Resolve 1-based `(line, column)` directly if present, or from `byte` against `source`.
    /// When `self.file.is_some()`, `source` must be the contents of that file.
    pub fn resolve_line_col(&self, source: &str) -> Option<(usize, usize)> {
        if let (Some(line), Some(column)) = (self.line, self.column) {
            return Some((line, column));
        }
        line_col_at(source, self.byte?)
    }
}

pub(crate) fn line_col_at(source: &str, offset: usize) -> Option<(usize, usize)> {
    let before = source.get(..offset)?;
    let line = before.bytes().filter(|&b| b == b'\n').count() + 1;
    let column = before.rsplit('\n').next()?.chars().count() + 1;
    Some((line, column))
}

/// Structured error returned by fallible `partup` operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error {
    kind: ErrorKind,
    location: Location,
    message: String,
}

/// Convenience result alias using [`Error`].
pub type Result<T> = std::result::Result<T, Error>;

impl Error {
    pub fn new(kind: ErrorKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            location: Location::default(),
            message: message.into(),
        }
    }

    pub fn syntax(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Syntax, message)
    }

    pub fn model(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Model, message)
    }

    pub fn kernel(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Kernel, message)
    }

    pub fn export(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Export, message)
    }

    pub fn render(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Render, message)
    }

    pub fn io(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Io, message)
    }

    pub fn feature_disabled(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::FeatureDisabled, message)
    }

    pub fn usage(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Usage, message)
    }

    pub fn kind(&self) -> ErrorKind {
        self.kind
    }

    pub fn message(&self) -> &str {
        &self.message
    }

    pub fn location(&self) -> &Location {
        &self.location
    }

    pub fn file(&self) -> Option<&str> {
        self.location.file.as_deref()
    }

    pub fn line(&self) -> Option<usize> {
        self.location.line
    }

    pub fn column(&self) -> Option<usize> {
        self.location.column
    }

    pub fn byte_offset(&self) -> Option<usize> {
        self.location.byte
    }

    pub fn with_kind(mut self, kind: ErrorKind) -> Self {
        self.kind = kind;
        self
    }

    /// Attach a 0-based byte offset if no location has been attached yet.
    pub fn with_byte(mut self, offset: usize) -> Self {
        if self.location.is_empty() {
            self.location.byte = Some(offset);
        }
        self
    }

    /// Attach an optional 0-based byte offset if no location has been attached yet.
    pub fn with_byte_opt(self, offset: Option<usize>) -> Self {
        match offset {
            Some(offset) => self.with_byte(offset),
            None => self,
        }
    }

    /// Attach a 0-based byte offset and resolved 1-based `(line, column)` from `source`
    /// if no location has been attached yet.
    pub fn at_offset(mut self, source: &str, offset: usize) -> Self {
        if self.location.is_empty() {
            self.location.byte = Some(offset);
            if let Some((line, column)) = line_col_at(source, offset) {
                self.location.line = Some(line);
                self.location.column = Some(column);
            }
        }
        self
    }

    /// Resolve a recorded byte offset into 1-based `(line, column)` against `source`
    /// if this error belongs to `source` (no sibling file attached) and lacks line/column.
    pub fn resolve_byte(mut self, source: &str) -> Self {
        if self.location.file.is_none()
            && self.location.line.is_none()
            && let Some(offset) = self.location.byte
            && let Some((line, column)) = line_col_at(source, offset)
        {
            self.location.line = Some(line);
            self.location.column = Some(column);
        }
        self
    }

    /// Attribute this error to a sibling file if no deeper file is already attached.
    pub fn with_file(mut self, file: impl Into<String>) -> Self {
        if self.location.file.is_none() {
            self.location.file = Some(file.into());
        }
        self
    }

    /// Resolve any byte offset against `source` and attribute the error to `file`
    /// unless a deeper sibling file is already attached.
    pub fn in_file(self, file: impl Into<String>, source: &str) -> Self {
        self.resolve_byte(source).with_file(file)
    }

    /// Prefix the error message with additional context while preserving kind and location.
    pub(crate) fn context(mut self, prefix: impl fmt::Display) -> Self {
        self.message = format!("{prefix}: {}", self.message);
        self
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(file) = &self.location.file {
            write!(f, "{file}: ")?;
        }
        if let (Some(line), Some(column)) = (self.location.line, self.location.column) {
            write!(f, "{line}:{column}: ")?;
        } else if let Some(byte) = self.location.byte {
            write!(f, "byte {byte}: ")?;
        }
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

impl From<std::io::Error> for Error {
    fn from(err: std::io::Error) -> Self {
        Self::io(err.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn error_preserves_inner_location_and_resolves_utf8_columns() {
        let src = "partdown 2\npart \"Ø\" {\n  x = 1\n}";
        let offset = src.find('{').unwrap();
        let err = Error::model("invalid").with_byte(offset);
        assert_eq!(err.byte_offset(), Some(offset));
        assert_eq!(err.location().resolve_line_col(src), Some((2, 10)));
        assert_eq!(err.to_string(), format!("byte {offset}: invalid"));

        // Outer byte offset must not overwrite inner offset.
        let wrapped = err.with_byte(0);
        assert_eq!(wrapped.byte_offset(), Some(offset));

        // Attaching sibling file resolves line/col against sibling source and prevents overwriting.
        let in_child = wrapped.in_file("child.part", src);
        assert_eq!(in_child.file(), Some("child.part"));
        assert_eq!(in_child.line(), Some(2));
        assert_eq!(in_child.column(), Some(10));
        assert_eq!(in_child.to_string(), "child.part: 2:10: invalid");

        let in_parent = in_child.in_file("parent.part", "ignored");
        assert_eq!(in_parent.file(), Some("child.part"));
        assert_eq!(in_parent.line(), Some(2));
        assert_eq!(in_parent.column(), Some(10));
    }

    #[test]
    fn error_implements_std_error() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<Error>();
        assert_send_sync::<Location>();
        assert_send_sync::<ErrorKind>();

        let err = Error::kernel("no matching edges");
        let dyn_err: &dyn std::error::Error = &err;
        assert_eq!(dyn_err.to_string(), "no matching edges");
        assert_eq!(err.kind(), ErrorKind::Kernel);
    }

    #[test]
    fn invalid_and_mid_utf8_offsets_never_panic() {
        let src = "aØb";
        let mid_utf8 = 2; // inside 2-byte 'Ø' (bytes 1..3)
        assert!(!src.is_char_boundary(mid_utf8));
        assert_eq!(line_col_at(src, mid_utf8), None);
        assert_eq!(line_col_at(src, src.len() + 10), None);

        let err = Error::syntax("bad").at_offset(src, mid_utf8);
        assert_eq!(err.line(), None);
        assert_eq!(err.column(), None);
        assert_eq!(err.location().resolve_line_col(src), None);

        let oob = Error::model("oob").with_byte(src.len() + 10);
        assert_eq!(oob.location().resolve_line_col(src), None);
    }
}
