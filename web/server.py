import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
STATIC = ROOT / "web" / "static"
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/styles.css": ("styles.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/chart.js": ("chart.js", "text/javascript; charset=utf-8"),
    "/favicon.png": ("favicon.png", "image/png"),
}
TARGET_RANGES = {"dc": 1500, "stepper": 360, "bldc": 1000}
INPUT_FIELDS = {"motor", "target", "duration_s", "transport", "scenario", "reset"}


def number(value, low, high, label):
    if type(value) not in (int, float) or not low <= value <= high:
        raise ValueError(f"{label} 값은 {low}~{high} 범위의 숫자여야 합니다.")
    return str(value)


def command_args(data):
    if not isinstance(data, dict) or data.keys() - INPUT_FIELDS:
        raise ValueError("실행 설정 형식이 올바르지 않습니다.")

    mode = data.get("motor", "dc")
    transport = data.get("transport", "can")
    scenario = data.get("scenario", "normal")
    reset = data.get("reset", False)
    if not isinstance(mode, str) or mode not in TARGET_RANGES:
        raise ValueError("지원하는 모터를 선택하세요.")
    if transport not in ("can", "rs485"):
        raise ValueError("가상 통신 방식을 선택하세요.")
    if scenario not in ("normal", "overcurrent", "overvoltage"):
        raise ValueError("지원하는 시험 시나리오를 선택하세요.")
    if type(reset) is not bool or (reset and scenario == "normal"):
        raise ValueError("고장 시나리오에서만 복구 명령을 예약할 수 있습니다.")

    duration = number(data.get("duration_s", 3), 1, 15, "실행 시간")
    args = ["--motor", mode, "--transport", transport, "--scenario", scenario, "--duration", duration]
    if "target" in data:
        limit = TARGET_RANGES[mode]
        args.extend(("--target", number(data["target"], -limit, limit, "목표")))
    if reset:
        args.append("--reset")
    return args


class MotorHandler(BaseHTTPRequestHandler):
    timeout = 5

    def respond(self, status, body, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", len(body))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
        )
        self.end_headers()
        self.wfile.write(body)

    def error(self, status, message):
        body = json.dumps({"error": message}, ensure_ascii=False).encode("utf-8")
        self.respond(status, body, "application/json; charset=utf-8")

    def local_request(self):
        authority = self.headers.get("Host")
        port = self.server.server_port
        if authority not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            self.error(403, "로컬 주소로 접속하세요.")
            return False

        origin = self.headers.get("Origin")
        if origin is not None and origin != f"http://{authority}":
            self.error(403, "같은 로컬 주소에서 실행 요청을 보내세요.")
            return False
        return True

    def do_GET(self):
        if not self.local_request():
            return
        if self.path not in ASSETS:
            self.error(404, "요청한 파일을 찾을 수 없습니다.")
            return
        filename, content_type = ASSETS[self.path]
        self.respond(200, (STATIC / filename).read_bytes(), content_type)

    def do_POST(self):
        if not self.local_request():
            return
        if self.path != "/api/run":
            self.error(404, "요청한 경로를 찾을 수 없습니다.")
            return
        if self.headers.get_content_type() != "application/json":
            self.error(415, "JSON 형식으로 실행 설정을 보내세요.")
            return

        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 2048:
                raise ValueError("실행 설정의 크기가 올바르지 않습니다.")
            data = json.loads(self.rfile.read(length))
            args = command_args(data)
        except (json.JSONDecodeError, UnicodeDecodeError):
            self.error(400, "실행 설정을 JSON으로 읽을 수 없습니다.")
            return
        except ValueError as error:
            self.error(400, str(error))
            return
        except TimeoutError:
            self.error(408, "실행 설정을 받는 시간이 초과되었습니다.")
            return

        try:
            result = subprocess.run(
                [str(self.server.binary), *args], capture_output=True, timeout=5, check=True
            )
        except (OSError, subprocess.SubprocessError):
            self.error(500, "시뮬레이터 실행에 실패했습니다. 터미널에서 make로 빌드 상태를 확인하세요.")
            return
        self.respond(200, result.stdout, "application/json; charset=utf-8")


def make_server(port, binary):
    server = HTTPServer(("127.0.0.1", port), MotorHandler)
    server.binary = Path(binary).resolve()
    return server


def main():
    parser = argparse.ArgumentParser(description="모터 제어 시뮬레이터 로컬 서버")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--binary", type=Path, default=ROOT / "build" / "motor-sim")
    args = parser.parse_args()
    if not args.binary.is_file():
        parser.exit(1, "먼저 make로 시뮬레이터를 빌드하세요.\n")
    with make_server(args.port, args.binary) as server:
        print(f"http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
