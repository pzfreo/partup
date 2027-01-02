"""Pure-git plumbing operations for PR diffs, orphan preview branch, and optional commits.

Publishing to the orphan preview branch (``_partup-previews``) and detached-HEAD
``commit-outputs`` use low-level ``git hash-object``, ``git mktree -z``, and
``git commit-tree`` so they NEVER check out another branch or dirty the caller's
working tree. GitHub tokens are passed strictly via ``GIT_CONFIG_*`` environment
variables (never CLI arguments or ``.git/config``) and redacted from error text.
"""

from __future__ import annotations

import base64
import contextlib
import os
import re
import subprocess
import tempfile
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Sequence, Tuple
from urllib.parse import quote

_URL_CRED_RE = re.compile(r"(https?://)[^@/\s]+@")


def redact_git_error(msg: str, token: str = "") -> str:
    """Strip URL credentials and GitHub tokens (raw or base64) from git error strings."""
    out = _URL_CRED_RE.sub(r"\1***@", msg or "")
    if token:
        out = out.replace(token, "***")
        b64_basic = base64.b64encode(f"x-access-token:{token}".encode("utf-8")).decode("ascii")
        b64_raw = base64.b64encode(token.encode("utf-8")).decode("ascii")
        out = out.replace(b64_basic, "***").replace(b64_raw, "***")
    return out


def _run_git(
    repo_root: Path,
    args: Sequence[str],
    *,
    input_bytes: Optional[bytes] = None,
    check: bool = True,
    env: Optional[Dict[str, str]] = None,
) -> subprocess.CompletedProcess:
    merged_env = os.environ.copy()
    merged_env.setdefault("GIT_TERMINAL_PROMPT", "0")
    if env:
        merged_env.update(env)
    return subprocess.run(
        ["git", *args],
        cwd=str(repo_root),
        input=input_bytes,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=check,
        env=merged_env,
    )


def _get_remote_url(repo_root: Path, remote: str = "origin") -> str:
    res = _run_git(repo_root, ["remote", "get-url", remote], check=False)
    if res.returncode != 0:
        return ""
    return res.stdout.decode("utf-8", errors="replace").strip()


def build_git_auth_env(
    repo_root: Path,
    *,
    token: str = "",
    server_url: str = "",
    remote: str = "origin",
) -> Dict[str, str]:
    """Build env-only ``GIT_CONFIG_*`` Basic auth headers for ``server_url`` HTTPS remotes."""
    tok = (token or "").strip()
    if not tok:
        return {}
    norm_server = (server_url or os.environ.get("GITHUB_SERVER_URL") or "https://github.com").rstrip("/")
    remote_url = _get_remote_url(repo_root, remote)
    if not remote_url or not (
        remote_url.startswith(norm_server + "/") or remote_url == norm_server
    ):
        return {}

    try:
        base_count = int(os.environ.get("GIT_CONFIG_COUNT", "0") or "0")
    except ValueError:
        base_count = 0

    b64_cred = base64.b64encode(f"x-access-token:{tok}".encode("utf-8")).decode("ascii")
    header_key = f"http.{norm_server}/.extraheader"
    return {
        f"GIT_CONFIG_KEY_{base_count}": header_key,
        f"GIT_CONFIG_VALUE_{base_count}": "",
        f"GIT_CONFIG_KEY_{base_count + 1}": header_key,
        f"GIT_CONFIG_VALUE_{base_count + 1}": f"AUTHORIZATION: basic {b64_cred}",
        "GIT_CONFIG_COUNT": str(base_count + 2),
    }


def has_commit(repo_root: Path, sha: str) -> bool:
    if not sha:
        return False
    res = _run_git(repo_root, ["cat-file", "-e", f"{sha}^{{commit}}"], check=False)
    return res.returncode == 0


def ensure_commit_fetched(
    repo_root: Path,
    sha: str,
    *,
    remote: str = "origin",
    token: str = "",
    server_url: str = "",
) -> bool:
    """Ensure ``sha`` exists locally, auto-fetching with ``--depth=1`` on shallow checkouts."""
    if has_commit(repo_root, sha):
        return True
    auth_env = build_git_auth_env(repo_root, token=token, server_url=server_url, remote=remote)
    res = _run_git(
        repo_root,
        ["fetch", "--no-tags", "--depth=1", remote, sha],
        check=False,
        env=auth_env,
    )
    if res.returncode == 0 and has_commit(repo_root, sha):
        return True
    res2 = _run_git(
        repo_root,
        ["fetch", "--no-tags", remote, sha],
        check=False,
        env=auth_env,
    )
    return res2.returncode == 0 and has_commit(repo_root, sha)


def get_short_sha(repo_root: Path, ref: str = "HEAD") -> str:
    res = _run_git(repo_root, ["rev-parse", "--short=10", ref], check=False)
    if res.returncode == 0:
        return res.stdout.decode("utf-8", errors="replace").strip() or "head"
    return "head"


def get_changed_files(
    repo_root: Path,
    base_sha: str,
    head_sha: str = "HEAD",
    *,
    token: str = "",
    server_url: str = "",
) -> List[str]:
    """Return POSIX relative paths changed between ``base_sha`` and ``head_sha`` (NUL-safe)."""
    if not ensure_commit_fetched(repo_root, base_sha, token=token, server_url=server_url):
        return []
    res = _run_git(
        repo_root,
        ["diff", "-z", "--name-only", base_sha, head_sha],
        check=False,
    )
    if res.returncode != 0:
        return []
    files: List[str] = []
    for raw in res.stdout.split(b"\0"):
        if not raw:
            continue
        cleaned = raw.decode("utf-8", errors="replace").strip().replace("\\", "/")
        if cleaned:
            files.append(cleaned)
    return sorted(set(files))


@contextlib.contextmanager
def checkout_base_worktree(
    repo_root: Path,
    base_sha: str,
    *,
    token: str = "",
    server_url: str = "",
) -> Iterator[Optional[Path]]:
    """Temporarily check out ``base_sha`` into an isolated worktree and always clean up."""
    if not ensure_commit_fetched(repo_root, base_sha, token=token, server_url=server_url):
        yield None
        return

    with tempfile.TemporaryDirectory(prefix="partup-base-") as tmp_dir:
        wt_path = Path(tmp_dir) / "worktree"
        res = _run_git(
            repo_root,
            ["worktree", "add", "--detach", "--no-checkout", str(wt_path), base_sha],
            check=False,
        )
        if res.returncode != 0:
            yield None
            return
        try:
            co = _run_git(wt_path, ["checkout", "--force", base_sha], check=False)
            if co.returncode != 0:
                yield None
            else:
                yield wt_path
        finally:
            _run_git(repo_root, ["worktree", "remove", "--force", str(wt_path)], check=False)
            _run_git(repo_root, ["worktree", "prune"], check=False)


# ---------------------------------------------------------------------------
# Pure-plumbing tree & commit helpers (zero working-tree mutations!)
# ---------------------------------------------------------------------------


def _ls_tree_recursive(repo_root: Path, commit_or_tree: str) -> Dict[str, Tuple[str, str]]:
    """Return ``{posix_path: (mode, blob_sha)}`` for all blobs in a tree/commit."""
    res = _run_git(repo_root, ["ls-tree", "-r", "-z", commit_or_tree], check=False)
    if res.returncode != 0:
        return {}
    entries: Dict[str, Tuple[str, str]] = {}
    for record in res.stdout.split(b"\0"):
        if not record:
            continue
        meta_b, _, path_b = record.partition(b"\t")
        if not path_b:
            continue
        parts = meta_b.decode("ascii", errors="replace").split()
        if len(parts) >= 3 and parts[1] == "blob":
            mode, _kind, sha = parts[0], parts[1], parts[2]
            rel = path_b.decode("utf-8", errors="replace")
            entries[rel] = (mode, sha)
    return entries


def _validate_tree_segments(rel_path: str) -> List[str]:
    if "\0" in rel_path:
        raise ValueError(f"Invalid NUL byte in git tree path: {rel_path!r}")
    parts = [p for p in rel_path.split("/") if p]
    if not parts:
        raise ValueError(f"Empty git tree path: {rel_path!r}")
    for seg in parts:
        if seg in (".", "..") or seg.lower() == ".git":
            raise ValueError(f"Unsafe git tree path segment {seg!r} in {rel_path!r}")
    return parts


def _build_tree_from_entries(repo_root: Path, files: Dict[str, Tuple[str, str]]) -> str:
    """Recursively build git tree objects via ``git mktree -z``."""
    nested: Dict[str, object] = {}
    for rel_path, mode_sha in files.items():
        parts = _validate_tree_segments(rel_path)
        cur = nested
        for seg in parts[:-1]:
            nxt = cur.get(seg)
            if not isinstance(nxt, dict):
                nxt = {}
                cur[seg] = nxt
            cur = nxt
        cur[parts[-1]] = mode_sha

    def write_node(node: Dict[str, object]) -> str:
        records: List[bytes] = []
        for name in sorted(node.keys()):
            val = node[name]
            if isinstance(val, dict):
                sub_sha = write_node(val)
                records.append(f"040000 tree {sub_sha}\t{name}\0".encode("utf-8"))
            else:
                mode, blob_sha = val  # type: ignore[misc]
                records.append(f"{mode} blob {blob_sha}\t{name}\0".encode("utf-8"))
        res = _run_git(repo_root, ["mktree", "-z"], input_bytes=b"".join(records), check=True)
        return res.stdout.decode("ascii").strip()

    return write_node(nested)


def _hash_file_blob(repo_root: Path, path: Path) -> str:
    res = _run_git(repo_root, ["hash-object", "-w", str(path)], check=True)
    return res.stdout.decode("ascii").strip()


def _commit_tree(
    repo_root: Path,
    tree_sha: str,
    parent_sha: Optional[str],
    message: str,
) -> str:
    args = ["commit-tree", tree_sha]
    if parent_sha:
        args.extend(["-p", parent_sha])
    env = {
        "GIT_AUTHOR_NAME": "partup-bot",
        "GIT_AUTHOR_EMAIL": "partup-bot@users.noreply.github.com",
        "GIT_COMMITTER_NAME": "partup-bot",
        "GIT_COMMITTER_EMAIL": "partup-bot@users.noreply.github.com",
    }
    res = _run_git(
        repo_root,
        args,
        input_bytes=(message + "\n").encode("utf-8"),
        check=True,
        env=env,
    )
    return res.stdout.decode("ascii").strip()


def build_preview_blob_url(
    server_url: str,
    repository: str,
    preview_branch: str,
    rel_tree_path: str,
) -> str:
    """Build GitHub ``blob/<branch>/<path>?raw=true`` URL (works in public & private repos)."""
    base = (server_url or "https://github.com").rstrip("/")
    quoted_branch = quote(preview_branch, safe="/")
    quoted_path = quote(rel_tree_path.lstrip("/"), safe="/")
    return f"{base}/{repository}/blob/{quoted_branch}/{quoted_path}?raw=true"


def publish_preview_images(
    repo_root: Path,
    *,
    preview_branch: str,
    pr_key: str,
    short_sha: str,
    images: Dict[str, Path],
    repository: str = "",
    server_url: str = "https://github.com",
    token: str = "",
    remote: str = "origin",
    max_retries: int = 3,
) -> Tuple[bool, Dict[str, str], Optional[str]]:
    """Publish preview PNGs to ``preview_branch`` under ``<pr_key>/<short_sha>/...``.

    Returns ``(ok, {logical_key: raw_blob_url}, error_message)``.
    Preserves other PR directories on ``preview_branch`` and retries on concurrent pushes.
    """
    if not preview_branch or not images:
        return False, {}, None

    existing_images = {k: p for k, p in images.items() if p.is_file() and not p.is_symlink()}
    if not existing_images:
        return False, {}, None

    auth_env = build_git_auth_env(repo_root, token=token, server_url=server_url, remote=remote)

    hashed_blobs: Dict[str, Tuple[str, str]] = {}
    url_map: Dict[str, str] = {}
    pr_prefix = f"{pr_key}/"
    sha_prefix = f"{pr_key}/{short_sha}/"

    for logical_key, local_path in sorted(existing_images.items()):
        rel_key = logical_key.lstrip("/").replace("\\", "/")
        tree_path = f"{sha_prefix}{rel_key}"
        blob_sha = _hash_file_blob(repo_root, local_path)
        hashed_blobs[tree_path] = ("100644", blob_sha)
        if repository:
            url_map[logical_key] = build_preview_blob_url(
                server_url, repository, preview_branch, tree_path
            )
        else:
            url_map[logical_key] = tree_path

    last_err: Optional[str] = None
    for attempt in range(max_retries):
        parent_sha: Optional[str] = None
        fetch = _run_git(
            repo_root,
            ["fetch", "--no-tags", "--depth=1", remote, preview_branch],
            check=False,
            env=auth_env,
        )
        if fetch.returncode == 0:
            rev = _run_git(repo_root, ["rev-parse", "FETCH_HEAD"], check=False)
            if rev.returncode == 0:
                parent_sha = rev.stdout.decode("ascii", errors="replace").strip() or None

        entries = _ls_tree_recursive(repo_root, parent_sha) if parent_sha else {}
        entries = {k: v for k, v in entries.items() if not k.startswith(pr_prefix)}
        entries.update(hashed_blobs)

        tree_sha = _build_tree_from_entries(repo_root, entries)
        commit_msg = f"partup: update previews for {pr_key} ({short_sha})"
        commit_sha = _commit_tree(repo_root, tree_sha, parent_sha, commit_msg)

        push = _run_git(
            repo_root,
            ["push", remote, f"{commit_sha}:refs/heads/{preview_branch}"],
            check=False,
            env=auth_env,
        )
        if push.returncode == 0:
            return True, url_map, None
        raw_err = push.stderr.decode("utf-8", errors="replace").strip() or "git push failed"
        last_err = redact_git_error(raw_err, token)
        if attempt + 1 < max_retries and (
            "non-fast-forward" in last_err.lower()
            or "fetch first" in last_err.lower()
            or "rejected" in last_err.lower()
        ):
            continue
        break

    return False, {}, last_err


def prune_pr_previews(
    repo_root: Path,
    *,
    preview_branch: str,
    pr_key: str,
    token: str = "",
    server_url: str = "https://github.com",
    remote: str = "origin",
    max_retries: int = 3,
) -> Tuple[bool, Optional[str]]:
    """Remove ``<pr_key>/`` from ``preview_branch`` when a PR is closed."""
    if not preview_branch or not pr_key:
        return True, None
    auth_env = build_git_auth_env(repo_root, token=token, server_url=server_url, remote=remote)
    pr_prefix = f"{pr_key}/"
    last_err: Optional[str] = None
    for attempt in range(max_retries):
        fetch = _run_git(
            repo_root,
            ["fetch", "--no-tags", "--depth=1", remote, preview_branch],
            check=False,
            env=auth_env,
        )
        if fetch.returncode != 0:
            return True, None
        rev = _run_git(repo_root, ["rev-parse", "FETCH_HEAD"], check=False)
        if rev.returncode != 0:
            return True, None
        parent_sha = rev.stdout.decode("ascii", errors="replace").strip()
        entries = _ls_tree_recursive(repo_root, parent_sha)
        pruned = {k: v for k, v in entries.items() if not k.startswith(pr_prefix)}
        if len(pruned) == len(entries):
            return True, None

        tree_sha = _build_tree_from_entries(repo_root, pruned)
        commit_sha = _commit_tree(
            repo_root,
            tree_sha,
            parent_sha,
            f"partup: prune previews for closed {pr_key}",
        )
        push = _run_git(
            repo_root,
            ["push", remote, f"{commit_sha}:refs/heads/{preview_branch}"],
            check=False,
            env=auth_env,
        )
        if push.returncode == 0:
            return True, None
        raw_err = push.stderr.decode("utf-8", errors="replace").strip() or "git push failed"
        last_err = redact_git_error(raw_err, token)
        if attempt + 1 < max_retries and (
            "non-fast-forward" in last_err.lower() or "fetch first" in last_err.lower()
        ):
            continue
        break
    return False, last_err


def commit_outputs_to_branch(
    repo_root: Path,
    output_dir: Path,
    *,
    message: str = "chore(cad): update PartUp build outputs",
    target_branch: str = "",
    token: str = "",
    server_url: str = "https://github.com",
    remote: str = "origin",
) -> Tuple[bool, Optional[str]]:
    """Commit ``output_dir`` to the current branch, or via pure plumbing on detached PR HEAD."""
    repo_resolved = repo_root.resolve()
    out_resolved = output_dir.resolve()
    try:
        rel_out = out_resolved.relative_to(repo_resolved).as_posix()
    except ValueError as exc:
        return False, f"output_dir must be inside repository to commit: {exc}"
    if not rel_out or rel_out == ".":
        return False, "output_dir cannot be repository root"

    auth_env = build_git_auth_env(repo_root, token=token, server_url=server_url, remote=remote)
    sym = _run_git(repo_root, ["symbolic-ref", "-q", "HEAD"], check=False)

    if sym.returncode == 0:
        # Attached branch checkout (e.g., push event)
        add = _run_git(repo_root, ["add", "--", rel_out], check=False)
        if add.returncode != 0:
            return False, redact_git_error(add.stderr.decode("utf-8", errors="replace").strip(), token)

        diff = _run_git(repo_root, ["diff", "--cached", "--quiet", "--", rel_out], check=False)
        if diff.returncode == 0:
            return True, None  # No changes to commit

        commit_env = {
            "GIT_AUTHOR_NAME": "partup-bot",
            "GIT_AUTHOR_EMAIL": "partup-bot@users.noreply.github.com",
            "GIT_COMMITTER_NAME": "partup-bot",
            "GIT_COMMITTER_EMAIL": "partup-bot@users.noreply.github.com",
        }
        commit = _run_git(
            repo_root, ["commit", "-m", message, "--", rel_out], check=False, env=commit_env
        )
        if commit.returncode != 0:
            return False, redact_git_error(
                commit.stderr.decode("utf-8", errors="replace").strip(), token
            )

        push = _run_git(repo_root, ["push", remote, "HEAD"], check=False, env=auth_env)
        if push.returncode != 0:
            return False, redact_git_error(
                push.stderr.decode("utf-8", errors="replace").strip(), token
            )
        return True, None

    # Detached HEAD (e.g., pull_request merge ref): commit purely via plumbing onto target_branch
    branch = (target_branch or "").strip()
    if not branch:
        return False, "HEAD is detached and no target branch (GITHUB_HEAD_REF) was provided"

    fetch = _run_git(
        repo_root,
        ["fetch", "--no-tags", "--depth=1", remote, f"refs/heads/{branch}"],
        check=False,
        env=auth_env,
    )
    if fetch.returncode != 0:
        return False, redact_git_error(
            fetch.stderr.decode("utf-8", errors="replace").strip()
            or f"Failed to fetch branch '{branch}'",
            token,
        )

    parent_sha = _run_git(repo_root, ["rev-parse", "FETCH_HEAD"], check=True).stdout.decode("ascii").strip()
    parent_tree = _run_git(
        repo_root, ["rev-parse", f"{parent_sha}^{{tree}}"], check=True
    ).stdout.decode("ascii").strip()

    entries = _ls_tree_recursive(repo_root, parent_sha)
    out_prefix = rel_out + "/"
    entries = {k: v for k, v in entries.items() if k != rel_out and not k.startswith(out_prefix)}

    for file_path in sorted(out_resolved.rglob("*")):
        if file_path.is_symlink() or not file_path.is_file():
            continue
        try:
            sub_rel = file_path.resolve().relative_to(out_resolved).as_posix()
        except (OSError, ValueError):
            continue
        blob_sha = _hash_file_blob(repo_root, file_path)
        entries[f"{rel_out}/{sub_rel}"] = ("100644", blob_sha)

    new_tree = _build_tree_from_entries(repo_root, entries)
    if new_tree == parent_tree:
        return True, None  # Idempotent: nothing changed on branch

    commit_sha = _commit_tree(repo_root, new_tree, parent_sha, message)
    push = _run_git(
        repo_root,
        ["push", remote, f"{commit_sha}:refs/heads/{branch}"],
        check=False,
        env=auth_env,
    )
    if push.returncode != 0:
        return False, redact_git_error(
            push.stderr.decode("utf-8", errors="replace").strip() or "git push failed",
            token,
        )
    return True, None
