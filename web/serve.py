#!/usr/bin/env python3
"""Minimal static file server for the PartUp browser demonstration."""

import argparse
import functools
import http.server
import pathlib
import socketserver


class WasmRequestHandler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {
        **http.server.SimpleHTTPRequestHandler.extensions_map,
        ".js": "application/javascript; charset=utf-8",
        ".mjs": "application/javascript; charset=utf-8",
        ".wasm": "application/wasm",
        ".css": "text/css; charset=utf-8",
        ".step": "application/step; charset=utf-8",
    }

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve the PartUp WebAssembly browser demo.")
    parser.add_argument("--host", default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8080, help="Port number (default: 8080)")
    args = parser.parse_args()

    web_dir = pathlib.Path(__file__).resolve().parent
    wasm_pkg = web_dir / "pkg" / "partup_wasm.js"
    if not wasm_pkg.exists():
        print(
            "Warning: web/pkg/partup_wasm.js was not found. "
            "Run ./web/build.sh first so the browser can load the WASM compiler."
        )

    handler = functools.partial(WasmRequestHandler, directory=str(web_dir))
    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer((args.host, args.port), handler) as httpd:
        print(f"Serving PartUp browser demo at http://{args.host}:{args.port}/")
        print("Press Ctrl+C to stop.")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
