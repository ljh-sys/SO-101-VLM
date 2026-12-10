from __future__ import annotations

import asyncio
import gzip
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from so101.api import app as api_app


async def _asgi_call(
    middleware: api_app._SelectiveGZipMiddleware,
    method: str,
    path: str,
    headers: dict[str, str] | None = None,
) -> tuple[int, dict[str, str], bytes]:
    raw_headers = [(k.lower().encode("latin1"), v.encode("latin1")) for k, v in (headers or {}).items()]
    scope = {
        "type": "http",
        "http_version": "1.1",
        "method": method,
        "path": path,
        "raw_path": path.encode("ascii"),
        "query_string": b"",
        "headers": raw_headers,
    }
    status = 0
    resp_headers: dict[str, str] = {}
    body_chunks: list[bytes] = []

    async def receive():
        return {"type": "http.request", "body": b"", "more_body": False}

    async def send(msg):
        nonlocal status
        if msg["type"] == "http.response.start":
            status = int(msg["status"])
            for k, v in msg.get("headers") or ():
                resp_headers[k.decode("latin1").lower()] = v.decode("latin1")
        elif msg["type"] == "http.response.body":
            body_chunks.append(msg.get("body") or b"")

    await middleware(scope, receive, send)
    return status, resp_headers, b"".join(body_chunks)


class StaticCacheMiddlewareTests(unittest.TestCase):
    def test_accept_encoding_and_etag_helpers(self) -> None:
        self.assertEqual(api_app._accepted_encodings("gzip, deflate, br"), {"gzip", "deflate", "br"})
        self.assertEqual(api_app._accepted_encodings("br;q=0, gzip;q=0.8"), {"gzip"})
        self.assertTrue(api_app._etag_matches('W/"abc-1-br"', 'W/"abc-1-br"'))
        self.assertTrue(api_app._etag_matches('"other", W/"abc-1-br"', 'W/"abc-1-br"'))
        self.assertTrue(api_app._etag_matches("*", 'W/"abc-1-br"'))
        self.assertFalse(api_app._etag_matches('W/"abc-1-gz"', 'W/"abc-1-br"'))

    def test_static_middleware_serves_br_gzip_etag_304_and_head(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            dist = Path(td) / "dist"
            assets_dir = dist / "assets"
            robot_dir = dist / "robot"
            assets_dir.mkdir(parents=True)
            robot_dir.mkdir(parents=True)

            js_raw = b"console.log('so101-vlm');\n" * 120
            js_br = b"FAKE_BROTLI_PAYLOAD_SMALLER"
            js_gz = gzip.compress(js_raw, compresslevel=9)
            (assets_dir / "app.js").write_bytes(js_raw)
            (assets_dir / "app.js.br").write_bytes(js_br)
            (assets_dir / "app.js.gz").write_bytes(js_gz)

            mesh_raw = b"\x01\x02\x03\x04" * 600
            (robot_dir / "so101-meshes.bin").write_bytes(mesh_raw)

            async def dummy_app(scope, receive, send):
                await send(
                    {"type": "http.response.start", "status": 200, "headers": [(b"content-type", b"text/plain")]}
                )
                await send({"type": "http.response.body", "body": b"fallback", "more_body": False})

            mw = api_app._SelectiveGZipMiddleware(dummy_app)

            async def run_checks() -> None:
                # 1. Brotli preferred when Accept-Encoding includes br and .br exists
                st, hdrs, body = await _asgi_call(
                    mw, "GET", "/assets/app.js", {"Accept-Encoding": "gzip, deflate, br"}
                )
                self.assertEqual(st, 200)
                self.assertEqual(hdrs["content-encoding"], "br")
                self.assertIn("immutable", hdrs["cache-control"])
                self.assertEqual(hdrs["vary"], "Accept-Encoding")
                self.assertEqual(body, js_br)
                br_etag = hdrs["etag"]
                self.assertTrue(br_etag.endswith('-br"'))

                # 2. If-None-Match returns 304 with empty body
                st304, hdrs304, body304 = await _asgi_call(
                    mw, "GET", "/assets/app.js", {"Accept-Encoding": "gzip, br", "If-None-Match": br_etag}
                )
                self.assertEqual(st304, 304)
                self.assertEqual(body304, b"")
                self.assertEqual(hdrs304["etag"], br_etag)

                # 3. Plain HTTP (gzip only, no br) gets gzip and distinct ETag
                st_gz, hdrs_gz, body_gz = await _asgi_call(
                    mw, "GET", "/assets/app.js", {"Accept-Encoding": "gzip, deflate"}
                )
                self.assertEqual(st_gz, 200)
                self.assertEqual(hdrs_gz["content-encoding"], "gzip")
                self.assertEqual(body_gz, js_gz)
                self.assertNotEqual(hdrs_gz["etag"], br_etag)

                # 4. HEAD returns headers + content-length without body
                st_head, hdrs_head, body_head = await _asgi_call(
                    mw, "HEAD", "/assets/app.js", {"Accept-Encoding": "gzip, br"}
                )
                self.assertEqual(st_head, 200)
                self.assertEqual(hdrs_head["content-length"], str(len(js_br)))
                self.assertEqual(body_head, b"")

                # 5. /robot/ without .br falls back cleanly to gzip with 7-day cache
                st_m, hdrs_m, body_m = await _asgi_call(
                    mw, "GET", "/robot/so101-meshes.bin", {"Accept-Encoding": "gzip, br"}
                )
                self.assertEqual(st_m, 200)
                self.assertEqual(hdrs_m["content-encoding"], "gzip")
                self.assertEqual(hdrs_m["cache-control"], "public, max-age=604800")
                self.assertEqual(gzip.decompress(body_m), mesh_raw)

                # 6. Direct .br/.gz requests are not short-circuited as pre-encoded payloads
                st_direct, _, body_direct = await _asgi_call(
                    mw, "GET", "/assets/app.js.br", {"Accept-Encoding": "gzip, br"}
                )
                self.assertEqual(st_direct, 200)
                self.assertEqual(body_direct, b"fallback")

                # 7. Camera MJPEG stream skips gzip middleware completely
                st_cam, hdrs_cam, body_cam = await _asgi_call(
                    mw, "GET", "/api/camera/stream", {"Accept-Encoding": "gzip, br"}
                )
                self.assertEqual(st_cam, 200)
                self.assertNotIn("content-encoding", hdrs_cam)
                self.assertEqual(body_cam, b"fallback")

            with patch.object(api_app.config, "FRONTEND_DIST", dist):
                asyncio.run(run_checks())


if __name__ == "__main__":
    unittest.main()
