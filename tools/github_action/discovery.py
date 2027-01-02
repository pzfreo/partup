"""Design file discovery, Partdown dependency graph, and lightweight header parsing."""

from __future__ import annotations

import fnmatch
import os
import posixpath
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

DEFAULT_EXCLUDES: Tuple[str, ...] = (
    ".git",
    ".git/**",
    "node_modules",
    "node_modules/**",
    "target",
    "target/**",
    "dist",
    "dist/**",
    "build",
    "build/**",
    ".venv",
    ".venv/**",
    "venv",
    "venv/**",
    "__pycache__",
    "__pycache__/**",
)

DESIGN_SUFFIXES: Tuple[str, ...] = (".part", ".part.txt", ".asm", ".asm.txt")

_HEADER_KIND_RE = re.compile(r'^\s*(part|assembly)\s+"([^"\n]*)"', re.MULTILINE)
_IMPORT_CALL_RE = re.compile(
    r'\b(?:part|assembly|import|read|from|mesh|svg|step|stl)\s*\(\s*"([^"\n]+)"',
    re.MULTILINE,
)
_USE_STMT_RE = re.compile(
    r'^\s*use\s+[A-Za-z_][A-Za-z0-9_]*\s*=\s*([A-Za-z_]+)\s*\(\s*"([^"\n]+)"',
    re.MULTILINE,
)
_COLOR_RE = re.compile(r'^\s*color\s+"([^"\n]+)"\s*$', re.MULTILINE)
_MATERIAL_RE = re.compile(r'^\s*material\s+"([^"\n]+)"', re.MULTILINE)
_DESIGNATION_RE = re.compile(r'^\s*designation\s+"([^"\n]+)"', re.MULTILINE)
_THREAD_RE = re.compile(r'\bthread\s*:\s*"([^"\n]+)"')
_BOUGHT_RE = re.compile(r'^\s*(?:made\s+bought|bought)\b', re.MULTILINE)
_PRINT_RE = re.compile(r'^\s*(?:made\s+printed|print)\b', re.MULTILINE)
# Match double-quoted string literals first so `//` inside `"..."` is preserved.
_COMMENT_OR_STRING_RE = re.compile(r'"(?:\\.|[^"\\\n])*"|//[^\n]*')


@dataclass
class DesignFile:
    rel_path: str
    abs_path: Path
    kind: str  # "part" or "assembly"
    declared_name: Optional[str] = None
    output_stem: str = ""
    depends_on: List[str] = field(default_factory=list)
    used_by: List[str] = field(default_factory=list)
    local_imports: List[str] = field(default_factory=list)
    color: Optional[str] = None
    material_hint: Optional[str] = None
    designation_hint: Optional[str] = None
    thread_hints: List[str] = field(default_factory=list)
    bought_hint: bool = False
    print_hint: bool = False

    @property
    def rel_stem(self) -> str:
        """Relative POSIX path without design suffix (e.g. ``dir/plate.part.txt`` -> ``dir/plate``)."""
        lower = self.rel_path.lower()
        for suffix in (".part.txt", ".asm.txt", ".part", ".asm"):
            if lower.endswith(suffix):
                return self.rel_path[: -len(suffix)]
        return self.rel_path

    def __post_init__(self) -> None:
        if not self.output_stem:
            self.output_stem = self.rel_stem


def is_design_filename(name: str) -> bool:
    lower = name.lower()
    return any(lower.endswith(sfx) for sfx in DESIGN_SUFFIXES)


def is_safe_repo_file(path: Path, root: Path) -> bool:
    """Return True iff ``path`` is a regular non-symlink file resolving inside ``root``."""
    try:
        if path.is_symlink() or not path.is_file():
            return False
        root_resolved = root.resolve()
        resolved = path.resolve()
        resolved.relative_to(root_resolved)
        # Also verify no intermediate directory component under root is a symlink
        rel_lex = path.relative_to(root) if path.is_absolute() else path
        cur = root
        for part in rel_lex.parts[:-1]:
            cur = cur / part
            if cur.is_symlink():
                return False
        return True
    except (OSError, ValueError):
        return False


def _strip_comments(source: str) -> str:
    return _COMMENT_OR_STRING_RE.sub(
        lambda m: m.group(0) if m.group(0).startswith('"') else "",
        source,
    )


def _parse_patterns(raw: str) -> List[str]:
    if not raw or not raw.strip():
        return []
    tokens: List[str] = []
    for line in raw.replace(",", "\n").splitlines():
        for part in line.split():
            cleaned = part.strip()
            if cleaned:
                tokens.append(cleaned)
    return tokens


def _normalize_rel(rel_posix: str) -> str:
    norm = posixpath.normpath(rel_posix.replace("\\", "/"))
    if norm == ".":
        return ""
    if norm.startswith("./"):
        norm = norm[2:]
    return norm


def _matches_any_exclude(
    rel_posix: str,
    exclude_patterns: Sequence[str],
    *,
    anchored_output_prefix: str = "",
) -> bool:
    if anchored_output_prefix:
        if rel_posix == anchored_output_prefix or rel_posix.startswith(
            anchored_output_prefix + "/"
        ):
            return True
    parts = rel_posix.split("/")
    for pat in exclude_patterns:
        p = _normalize_rel(pat)
        if not p:
            continue
        if fnmatch.fnmatch(rel_posix, p):
            return True
        if p.endswith("/**"):
            prefix = p[:-3]
            if rel_posix == prefix or rel_posix.startswith(prefix + "/"):
                return True
        # Match bare directory/file name segments (e.g. "node_modules")
        if "/" not in p and any(fnmatch.fnmatch(seg, p) for seg in parts):
            return True
    return False


def _detect_kind_and_hints(path: Path) -> Tuple[str, Optional[str], Dict[str, object]]:
    try:
        raw_source = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        raw_source = ""
    stripped = _strip_comments(raw_source)

    kind = "assembly" if path.name.lower().endswith((".asm", ".asm.txt")) else "part"
    declared_name: Optional[str] = None
    m = _HEADER_KIND_RE.search(stripped)
    if m:
        kind = "assembly" if m.group(1) == "assembly" else "part"
        declared_name = m.group(2)

    local_imports: List[str] = []
    seen_imp: Set[str] = set()
    for match in _IMPORT_CALL_RE.finditer(stripped):
        target = match.group(1).strip()
        if target and target not in seen_imp:
            seen_imp.add(target)
            local_imports.append(target)
    for match in _USE_STMT_RE.finditer(stripped):
        target = match.group(2).strip()
        if target and target not in seen_imp:
            seen_imp.add(target)
            local_imports.append(target)

    color_m = _COLOR_RE.search(stripped)
    mat_m = _MATERIAL_RE.search(stripped)
    desig_m = _DESIGNATION_RE.search(stripped)
    threads = sorted(set(t.strip() for t in _THREAD_RE.findall(stripped) if t.strip()))

    hints: Dict[str, object] = {
        "local_imports": local_imports,
        "color": color_m.group(1).strip() if color_m else None,
        "material_hint": mat_m.group(1).strip() if mat_m else None,
        "designation_hint": desig_m.group(1).strip() if desig_m else None,
        "thread_hints": threads,
        "bought_hint": bool(_BOUGHT_RE.search(stripped)),
        "print_hint": bool(_PRINT_RE.search(stripped)),
    }
    return kind, declared_name, hints


def _suffix_tag(rel_path: str) -> str:
    lower = rel_path.lower()
    for suffix, tag in (
        (".part.txt", "part-txt"),
        (".asm.txt", "asm-txt"),
        (".part", "part"),
        (".asm", "asm"),
    ):
        if lower.endswith(suffix):
            return tag
    return "design"


def _assign_unique_output_stems(designs: Sequence[DesignFile]) -> None:
    counts: Dict[str, int] = {}
    for d in designs:
        counts[d.rel_stem] = counts.get(d.rel_stem, 0) + 1

    used: Set[str] = set()
    for d in designs:
        base = d.rel_stem
        if counts[base] == 1 and base not in used:
            d.output_stem = base
            used.add(base)
        else:
            cand = f"{base}-{_suffix_tag(d.rel_path)}"
            idx = 2
            while cand in used:
                cand = f"{base}-{_suffix_tag(d.rel_path)}-{idx}"
                idx += 1
            d.output_stem = cand
            used.add(cand)


def _walk_safe_dir(
    start_dir: Path,
    repo_root: Path,
    excludes: Sequence[str],
    anchored_output_prefix: str,
    out_set: Set[str],
) -> None:
    for dirpath, dirnames, filenames in os.walk(start_dir, followlinks=False):
        cur_dir = Path(dirpath)
        try:
            rel_dir = cur_dir.resolve().relative_to(repo_root).as_posix()
        except (OSError, ValueError):
            dirnames[:] = []
            continue
        rel_dir_norm = "" if rel_dir == "." else rel_dir
        kept_dirs: List[str] = []
        for d in sorted(dirnames):
            sub_path = cur_dir / d
            if sub_path.is_symlink():
                continue
            sub_rel = f"{rel_dir_norm}/{d}" if rel_dir_norm else d
            if not _matches_any_exclude(
                sub_rel, excludes, anchored_output_prefix=anchored_output_prefix
            ):
                kept_dirs.append(d)
        dirnames[:] = kept_dirs
        for fn in sorted(filenames):
            if not is_design_filename(fn):
                continue
            file_path = cur_dir / fn
            if not is_safe_repo_file(file_path, repo_root):
                continue
            rel_file = f"{rel_dir_norm}/{fn}" if rel_dir_norm else fn
            if not _matches_any_exclude(
                rel_file, excludes, anchored_output_prefix=anchored_output_prefix
            ):
                out_set.add(rel_file)


def discover_designs(
    repo_root: Path,
    *,
    paths_input: str = "",
    exclude_input: str = "",
    output_dir: str = "build",
) -> List[DesignFile]:
    """Discover all matching ``.part``/``.part.txt``/``.asm``/``.asm.txt`` files and build a dependency graph."""
    repo_root = repo_root.resolve()
    excludes: List[str] = list(DEFAULT_EXCLUDES)
    anchored_out = _normalize_rel(output_dir) if output_dir else ""
    excludes.extend(_parse_patterns(exclude_input))

    requested = _parse_patterns(paths_input)
    candidate_rel_paths: Set[str] = set()

    if not requested:
        _walk_safe_dir(repo_root, repo_root, excludes, anchored_out, candidate_rel_paths)
    else:
        for token in requested:
            norm = _normalize_rel(token)
            if not norm or norm.startswith(".."):
                continue
            direct = repo_root / norm
            if direct.is_symlink():
                continue
            if direct.is_file():
                if not is_safe_repo_file(direct, repo_root):
                    continue
                try:
                    rel = direct.resolve().relative_to(repo_root).as_posix()
                except (OSError, ValueError):
                    continue
                if is_design_filename(direct.name) and not _matches_any_exclude(
                    rel, excludes, anchored_output_prefix=anchored_out
                ):
                    candidate_rel_paths.add(rel)
            elif direct.is_dir():
                try:
                    direct.resolve().relative_to(repo_root)
                except (OSError, ValueError):
                    continue
                _walk_safe_dir(direct, repo_root, excludes, anchored_out, candidate_rel_paths)
            else:
                for match_path in repo_root.glob(norm):
                    if not is_design_filename(match_path.name):
                        continue
                    if not is_safe_repo_file(match_path, repo_root):
                        continue
                    try:
                        rel = match_path.resolve().relative_to(repo_root).as_posix()
                    except (OSError, ValueError):
                        continue
                    if not _matches_any_exclude(
                        rel, excludes, anchored_output_prefix=anchored_out
                    ):
                        candidate_rel_paths.add(rel)

    designs: List[DesignFile] = []
    by_rel: Dict[str, DesignFile] = {}

    for rel in sorted(candidate_rel_paths):
        abs_p = (repo_root / rel).resolve()
        if not is_safe_repo_file(repo_root / rel, repo_root):
            continue
        kind, declared_name, hints = _detect_kind_and_hints(abs_p)
        local_imports = list(hints["local_imports"])  # type: ignore[arg-type]
        df = DesignFile(
            rel_path=rel,
            abs_path=abs_p,
            kind=kind,
            declared_name=declared_name,
            local_imports=local_imports,
            color=hints["color"],  # type: ignore[arg-type]
            material_hint=hints["material_hint"],  # type: ignore[arg-type]
            designation_hint=hints["designation_hint"],  # type: ignore[arg-type]
            thread_hints=list(hints["thread_hints"]),  # type: ignore[arg-type]
            bought_hint=bool(hints["bought_hint"]),
            print_hint=bool(hints["print_hint"]),
        )
        designs.append(df)
        by_rel[rel] = df

    _assign_unique_output_stems(designs)

    # Resolve relative dependency paths strictly inside repo_root (ignoring escaping symlinks)
    for df in designs:
        parent_dir = df.abs_path.parent
        deps: List[str] = []
        seen: Set[str] = set()
        for raw_target in df.local_imports:
            candidate = parent_dir / raw_target
            if candidate.is_symlink():
                continue
            try:
                target_path = candidate.resolve()
                dep_rel = target_path.relative_to(repo_root).as_posix()
            except (OSError, ValueError):
                continue
            if dep_rel not in seen:
                seen.add(dep_rel)
                deps.append(dep_rel)
                if dep_rel in by_rel and df.rel_path not in by_rel[dep_rel].used_by:
                    by_rel[dep_rel].used_by.append(df.rel_path)
        df.depends_on = deps

    for df in designs:
        df.used_by.sort()

    return designs


def find_affected_designs(
    designs: Sequence[DesignFile],
    changed_files: Iterable[str],
) -> List[str]:
    """Return sorted ``rel_path`` list of designs changed directly or transitively."""
    changed_set = {_normalize_rel(p) for p in changed_files if p}
    if not changed_set:
        return []

    by_rel = {d.rel_path: d for d in designs}
    reverse_asset_map: Dict[str, Set[str]] = {}
    for d in designs:
        for dep in d.depends_on:
            reverse_asset_map.setdefault(dep, set()).add(d.rel_path)

    affected: Set[str] = set()
    queue: List[str] = []

    for c in changed_set:
        if c in by_rel and c not in affected:
            affected.add(c)
            queue.append(c)
        for dependent in reverse_asset_map.get(c, ()):
            if dependent not in affected:
                affected.add(dependent)
                queue.append(dependent)

    while queue:
        cur = queue.pop(0)
        for parent in reverse_asset_map.get(cur, ()):
            if parent not in affected:
                affected.add(parent)
                queue.append(parent)

    return sorted(affected)
