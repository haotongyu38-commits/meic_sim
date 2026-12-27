"""Loopback-only game server and user-initiated SOLIDWORKS file picker."""
import argparse
import contextlib
import json
import mimetypes
import os
from pathlib import Path
import secrets
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import quote, unquote, urlsplit

ROOT = Path(__file__).resolve().parent
DIST = ROOT / "dist"
ENDPOINT = "/api/solidworks"
TYPES = {".js": "text/javascript", ".mjs": "text/javascript", ".wasm": "application/wasm",
         ".css": "text/css", ".html": "text/html; charset=utf-8", ".svg": "image/svg+xml"}


def detect_solidworks():
    if sys.platform != "win32":
        return None
    import winreg

    def registry(path):
        with winreg.OpenKey(winreg.HKEY_CLASSES_ROOT, path, 0, winreg.KEY_READ | winreg.KEY_WOW64_64KEY) as key:
            return winreg.QueryValue(key, None)

    try:
        clsid = registry(r"SldWorks.Application\CLSID")
        cmd = registry(r"CLSID\{}\LocalServer32".format(clsid))
        path = Path(os.path.expandvars(cmd[:cmd.lower().index(".exe") + 4].strip('" ')))
        csc = Path(os.environ["SystemRoot"]) / "Microsoft.NET" / "Framework64" / "v4.0.30319" / "csc.exe"
        for subdir in ("api/redist", ""):
            interop = path.parent / subdir / "SolidWorks.Interop.sldworks.dll"
            if (path.is_file() and interop.is_file() and csc.is_file() and (ROOT / "solidworks.cs").is_file()):
                return csc, interop
    except (OSError, ValueError, KeyError):
        pass
    return None


class ImportErrorMessage(Exception):
    pass


def compile_helper(directory, bridge):
    csc, interop = bridge
    helper = directory / "importer.exe"
    cmd = [str(csc), "/nologo", "/platform:x64", "/optimize+", "/codepage:65001",
           "/r:System.Windows.Forms.dll", "/link:" + str(interop),
           "/out:" + str(helper), str(ROOT / "solidworks.cs")]
    build = subprocess.run(cmd, cwd=directory, capture_output=True, timeout=45,
                           creationflags=subprocess.CREATE_NO_WINDOW)
    if build.returncode or not helper.is_file():
        raise ImportErrorMessage("原生导入器编译失败，请检查 .NET Framework 4 和 SOLIDWORKS API 组件。")
    return helper


@contextlib.contextmanager
def choose_model(bridge):
    """No remote path/filename arguments. The helper's Windows dialog is the sole input."""
    with tempfile.TemporaryDirectory(prefix="nuwa-cad-") as scratch:
        folder = Path(scratch)
        helper = compile_helper(folder, bridge)
        result = subprocess.run([str(helper)], cwd=folder, capture_output=True,
                                creationflags=subprocess.CREATE_NO_WINDOW)
        name = result.stdout.decode("utf-8-sig", errors="replace").strip()
        if result.returncode == 2:
            yield None
            return
        if result.returncode:
            raise ImportErrorMessage(name[:240] or "SOLIDWORKS 导入未完成，请检查许可或使用 STEP。")
        stl = folder / "mesh.stl"
        with stl.open("rb") as stream:
            data = stream.read(84)
        if (len(data) != 84 or not 0 < struct.unpack_from("<I", data, 80)[0] <= 2_000_000
                or stl.stat().st_size != 84 + struct.unpack_from("<I", data, 80)[0] * 50):
            raise ImportErrorMessage("网格数据不完整，请简化模型后重试。")
        yield Path(name).name, stl


class GameServer(ThreadingHTTPServer):
    def __init__(self, port, dist=DIST):
        self.dist = dist.resolve()
        self.bridge = detect_solidworks()
        self.token = secrets.token_urlsafe(32)
        self.import_lock = threading.Lock()
        super().__init__(("127.0.0.1", port), Handler)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def allowed(self, post=False):
        host = self.headers.get("Host", "")
        port = self.server.server_port
        origin = self.headers.get("Origin")
        return (host in (f"127.0.0.1:{port}", f"localhost:{port}")
                and (not origin and not post or origin == "http://" + host)
                and self.headers.get("Sec-Fetch-Site", "same-origin") in ("same-origin", "none"))

    def headers_for(self, code, mime, size, name=None):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(size))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        if name is not None:
            self.send_header("X-Model-Name", quote(name, safe=""))
        self.end_headers()

    def message(self, code, **payload):
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8") if code != 204 else b""
        self.headers_for(code, "application/json; charset=utf-8", len(data))
        if self.command != "HEAD" and data:
            self.wfile.write(data)

    def send_file(self, path, mime, name=None):
        with path.open("rb") as src:
            self.headers_for(200, mime, os.fstat(src.fileno()).st_size, name)
            if self.command != "HEAD":
                shutil.copyfileobj(src, self.wfile, 128 * 1024)

    def do_GET(self):
        try:
            route = unquote(urlsplit(self.path).path)
            # An external link to the game may carry Sec-Fetch-Site: cross-site.
            # Permit top-level navigation only. The import API stays same-origin.
            launch = route == "/" and self.headers.get("Sec-Fetch-Mode") == "navigate"
            if not self.allowed() and not launch:
                return self.message(403, error="仅允许本机同源访问。")
            if route == ENDPOINT:
                available = self.server.bridge is not None
                return self.message(200, available=available, token=self.server.token,
                                    message="可从本机选择 SLDPRT 或 SLDASM。" if available else
                                    "未检测到本机 SOLIDWORKS 及 API 组件，可导入 STEP 或 STL。")
            if not route.startswith("/") or any(c in route for c in ("\x00", "\\", ":")):
                return self.message(404, error="找不到文件。")
            path = (self.server.dist / (route[1:] or "index.html")).resolve()
            if self.server.dist not in path.parents or not path.is_file():
                return self.message(404, error="找不到文件。")
            mime = TYPES.get(path.suffix.lower()) or mimetypes.guess_type(path.name)[0]
            self.send_file(path, mime or "application/octet-stream")
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            return
        except (ValueError, OSError, RuntimeError):
            self.message(404, error="找不到文件。")

    do_HEAD = do_GET

    def do_POST(self):
        token = self.headers.get("X-Import-Token", "").encode("utf-8")
        if (not self.allowed(post=True) or self.path != ENDPOINT
                or not secrets.compare_digest(token, self.server.token.encode("ascii"))):
            return self.message(403, error="请从模拟器本机页面发起导入，必要时刷新页面。")
        if self.headers.get("Content-Length", "0") != "0" or self.headers.get("Transfer-Encoding"):
            return self.message(400, error="仅支持在本机选择模型。")
        if not self.server.bridge:
            return self.message(503, error="未检测到本机 SOLIDWORKS 及 API 组件。")
        if not self.server.import_lock.acquire(blocking=False):
            return self.message(409, error="已有导入任务，请先完成或取消文件选择。")
        try:
            with choose_model(self.server.bridge) as result:
                if result is None:
                    return self.message(204)
                name, mesh = result
                self.send_file(mesh, "model/stl", name)
        except ImportErrorMessage as error:
            self.message(422, error=str(error))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except (OSError, subprocess.SubprocessError):
            self.message(500, error="本机导入器无法完成操作，请检查安装及临时目录权限。")
        finally:
            self.server.import_lock.release()


def main():
    parser = argparse.ArgumentParser(description="女娲补天 · 本地模拟器")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    if not (DIST / "index.html").is_file():
        raise SystemExit("未找到 dist/index.html，请在 simulator 目录构建前端或使用完整发行包。")
    try:
        server = GameServer(args.port)
    except OSError:
        if args.no_browser:
            raise
        server = GameServer(0)
    with server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"女娲补天 · 训练模拟器  {url}\n请保持此窗口开启，按 Ctrl+C 结束服务。", flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
