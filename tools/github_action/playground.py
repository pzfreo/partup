"""1-click PartUp Web Playground ``#code=z:...`` deep-link encoder/decoder."""

from __future__ import annotations

import base64
import zlib
from typing import Optional

DEFAULT_PLAYGROUND_URL = "https://pzfreo.github.io/partup/playground/"
MAX_PLAYGROUND_URL_CHARS = 8000
MAX_DECODED_BYTES = 256 * 1024


def encode_code_hash(source: str) -> str:
    """Encode UTF-8 Partdown source as ``#code=z:<base64url(deflate-raw)>``.

    Matches ``web/share.js`` (``DecompressionStream("deflate-raw")``).
    """
    raw_bytes = source.encode("utf-8")
    comp = zlib.compressobj(level=9, wbits=-15)
    deflated = comp.compress(raw_bytes) + comp.flush()
    payload = base64.urlsafe_b64encode(deflated).decode("ascii").rstrip("=")
    return f"#code=z:{payload}"


def decode_code_hash(hash_str: str, *, max_bytes: int = MAX_DECODED_BYTES) -> str:
    """Decode ``#code=z:...`` or ``#code=b:...`` back to UTF-8 source."""
    trimmed = hash_str[1:] if hash_str.startswith("#") else hash_str
    value: Optional[str] = None
    for part in trimmed.split("&"):
        if "=" in part:
            k, v = part.split("=", 1)
            if k.strip() == "code":
                value = v.strip()
                break
    if not value:
        raise ValueError("Missing #code= parameter")
    if len(value) > max_bytes * 2 + 16:
        raise ValueError("Encoded payload exceeds safety limit")

    mode = "b"
    payload = value
    if value.startswith("z:"):
        mode = "z"
        payload = value[2:]
    elif value.startswith("b:"):
        mode = "b"
        payload = value[2:]

    pad = "=" * ((4 - (len(payload) % 4)) % 4)
    raw = base64.urlsafe_b64decode(payload + pad)
    if mode == "z":
        decomp = zlib.decompressobj(wbits=-15)
        out = decomp.decompress(raw, max_bytes + 1)
        if decomp.unconsumed_tail or len(out) > max_bytes:
            raise ValueError("Decompressed payload exceeds safety limit")
        out += decomp.flush()
        if len(out) > max_bytes:
            raise ValueError("Decompressed payload exceeds safety limit")
        return out.decode("utf-8")
    if len(raw) > max_bytes:
        raise ValueError("Payload exceeds safety limit")
    return raw.decode("utf-8")


def build_playground_url(
    source: str,
    *,
    base_url: str = DEFAULT_PLAYGROUND_URL,
    is_assembly: bool = False,
    has_local_imports: bool = False,
    max_url_chars: int = MAX_PLAYGROUND_URL_CHARS,
) -> Optional[str]:
    """Build a 1-click playground link if the file is eligible and compact."""
    cleaned_base = (base_url or "").strip()
    if not cleaned_base or cleaned_base.lower() == "none":
        return None
    if is_assembly or has_local_imports:
        return None
    if len(source.encode("utf-8")) > MAX_DECODED_BYTES:
        return None
    url = f"{cleaned_base}{encode_code_hash(source)}"
    if len(url) > max_url_chars:
        return None
    return url
