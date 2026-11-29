#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""microDuckPro Web 控制端：浏览器看摄像头、控喇叭/灯环/激光。

参考 xgoduck device-test 的同机 HTTP 控制模型，对接本仓库现有模块。

用法：
  cd web && python3 server.py
  python3 server.py --port 8080
浏览器打开 http://<板子IP>:8080/
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

REPO = Path(__file__).resolve().parents[1]
CAMERA_DIR = REPO / "Camera"
SPEAKER_DIR = REPO / "speaker"
LED_DIR = REPO / "LED_Ring"
LASER_DIR = REPO / "laser"
STATIC_DIR = Path(__file__).resolve().parent / "static"

sys.path.insert(0, str(CAMERA_DIR))
sys.path.insert(0, str(SPEAKER_DIR))
sys.path.insert(0, str(LED_DIR))

import cv2 as cv  # noqa: E402
from camera_csi import open_camera  # noqa: E402
from duck import TAGS, Speaker  # noqa: E402
from white_flow import EFFECTS  # noqa: E402

try:
    from play import stop_playback
except ImportError:
    def stop_playback() -> None:
        pass

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8090
PREVIEW_WIDTH = 1280
PREVIEW_HEIGHT = 960
PREVIEW_FPS = 15
PREVIEW_QUALITY = 60
CAMERA_IDLE_S = 30.0
MAX_STREAMS = 4
LASER_CHIP = "4"
LASER_LINE = "106"


def sudo_cmd(*args: str) -> list[str]:
    """已是 root 则直跑；否则 sudo -n（免密）。"""
    if os.geteuid() == 0:
        return list(args)
    return ["sudo", "-n", *args]


def local_ips():
    ips = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        if ip not in ips:
            ips.insert(0, ip)
    except OSError:
        pass
    finally:
        s.close()
    return ips or ["127.0.0.1"]


class RobotBench:
    def __init__(self, width=PREVIEW_WIDTH, height=PREVIEW_HEIGHT, fps=PREVIEW_FPS, quality=PREVIEW_QUALITY):
        self.width = width
        self.height = height
        self.fps = fps
        self.quality = quality
        self.lock = threading.RLock()
        self.frame_ready = threading.Condition(self.lock)
        self.jpeg = None
        self.frames = 0
        self.last_frame = 0.0
        self.last_view = 0.0
        self.camera_error = ""
        self.camera_thread = None
        self.camera_running = False
        self.closed = False
        self._stream_sem = threading.Semaphore(MAX_STREAMS)

        self.speaker = Speaker()
        self.speaker_busy = False
        self.speaker_error = ""
        self.speaker_tag = ""
        self.volume = 100

        self.led_proc = None
        self.led_fifo = None
        self.led_fifo_fd = None
        self.led_shared = False  # True = 挂到轮行 /tmp/cyberduck-led.fifo，不自建进程
        self.led_effect = "off"
        self.led_error = ""
        self.led_brightness = 48
        self._led_lock = threading.Lock()
        self._shared_led_fifo = Path(tempfile.gettempdir()) / "cyberduck-led.fifo"
        self._led_bright_cap = 128

        self.laser_proc = None
        self.laser_on = False
        self.laser_error = ""
        self._laser_lock = threading.Lock()
        threading.Thread(target=self._watchdog, daemon=True, name="web-watchdog").start()
        threading.Thread(target=self._prewarm_led, daemon=True, name="led-prewarm").start()

    # ---- camera ----
    def camera_start(self):
        with self.frame_ready:
            if self.closed:
                raise ValueError("控制端正在关闭")
            self.last_view = time.monotonic()
            if self.camera_running:
                return
            self.jpeg = None
            self.frames = 0
            self.camera_error = ""
            self.camera_running = True
            self.camera_thread = threading.Thread(
                target=self._capture_loop, daemon=True, name="csi-capture"
            )
            self.camera_thread.start()

    def _capture_loop(self):
        cap = None
        encode = [int(cv.IMWRITE_JPEG_QUALITY), self.quality]
        interval = 1.0 / max(self.fps, 1)
        next_t = time.perf_counter()
        try:
            cap = open_camera(width=self.width, height=self.height, fps=self.fps)
            while True:
                with self.lock:
                    if self.closed or not self.camera_running:
                        break
                ok, frame = cap.read()
                if not ok or frame is None:
                    time.sleep(0.01)
                    continue
                ok, buf = cv.imencode(".jpg", frame, encode)
                if ok:
                    with self.frame_ready:
                        if not self.camera_running:
                            break
                        self.jpeg = buf.tobytes()
                        self.frames += 1
                        self.last_frame = time.monotonic()
                        self.frame_ready.notify_all()
                next_t += interval
                delay = next_t - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.perf_counter()
        except SystemExit as exc:
            with self.lock:
                self.camera_error = str(exc) or "无法打开 CSI 摄像头"
        except Exception as exc:
            with self.lock:
                self.camera_error = str(exc)
        finally:
            if cap is not None:
                cap.release()
            with self.frame_ready:
                self.camera_running = False
                self.jpeg = None
                self.frame_ready.notify_all()

    def camera_stop(self):
        with self.frame_ready:
            self.camera_running = False
            self.jpeg = None
            self.frame_ready.notify_all()
        thread = self.camera_thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=3)
        with self.lock:
            self.camera_thread = None
        return {"running": False}

    def next_frame(self, after=None, timeout=1.5):
        with self.frame_ready:
            self.last_view = time.monotonic()
            if after is not None:
                if not self.camera_running:
                    return None, 0, False
                if not self.jpeg or self.frames == after:
                    self.frame_ready.wait_for(
                        lambda: (
                            self.closed
                            or not self.camera_running
                            or (self.jpeg is not None and self.frames != after)
                        ),
                        timeout=max(0.05, min(2.0, timeout)),
                    )
                    self.last_view = time.monotonic()
                if self.closed or not self.camera_running:
                    return None, 0, False
                if not self.jpeg or self.frames == after:
                    return None, self.frames, True
            if not self.jpeg:
                return None, 0, False
            return self.jpeg, self.frames, True

    # ---- speaker ----
    def speaker_play(self, tag: str):
        if tag not in TAGS:
            raise ValueError(f"未知叫声 {tag!r}，可选: {', '.join(TAGS)}")
        with self.lock:
            if self.speaker_busy:
                raise ValueError("喇叭正忙，请稍后再试")
            self.speaker_busy = True
            self.speaker_tag = tag
            self.speaker_error = ""
            self.speaker.volume = max(0.0, min(1.0, self.volume / 100.0))
        threading.Thread(target=self._speaker_worker, args=(tag,), daemon=True).start()

    def _speaker_worker(self, tag: str):
        try:
            self.speaker.quack(tag)
        except Exception as exc:
            with self.lock:
                self.speaker_error = str(exc)
        finally:
            with self.lock:
                self.speaker_busy = False
                self.speaker_tag = ""

    def speaker_stop(self):
        try:
            stop_playback()
        except Exception:
            pass
        with self.lock:
            self.speaker_busy = False
            self.speaker_tag = ""

    def set_volume(self, volume):
        if isinstance(volume, bool) or not isinstance(volume, int) or not 0 <= volume <= 100:
            raise ValueError("音量必须是 0～100 的整数")
        with self.lock:
            self.volume = volume
            self.speaker.volume = volume / 100.0

    # ---- LED ----
    def _ensure_tlmm(self):
        if Path("/dev/ws2812_tlmm").exists():
            return
        ko = LED_DIR / "ws2812_tlmm.ko"
        if not ko.is_file():
            raise ValueError(f"缺少 {ko.name}，无法驱动灯环")
        result = subprocess.run(
            sudo_cmd("insmod", str(ko)),
            capture_output=True,
            text=True,
            timeout=3,
        )
        if result.returncode != 0 and not Path("/dev/ws2812_tlmm").exists():
            err = (result.stderr or result.stdout or "").strip()
            raise ValueError(err or "加载 ws2812_tlmm 失败")

    def _prewarm_led(self):
        try:
            self._ensure_led()
        except Exception as exc:
            with self.lock:
                self.led_error = str(exc)

    def _wheel_drive_running(self) -> bool:
        try:
            listed = subprocess.run(
                ["pgrep", "-f", "wheel_run/cpp/wheel_drive|build-wheel/.*/wheel_drive"],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError):
            return False
        return bool(listed.stdout.strip())

    def _wheel_led_alive(self) -> bool:
        """轮行 show_bridge 已占用 PIN_22 时，复用它的 fifo，避免再抢 GPIO。"""
        try:
            listed = subprocess.run(
                ["pgrep", "-f", "/LED_Ring/white_flow.py"],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError):
            return False
        if not listed.stdout.strip():
            return False
        return self._shared_led_fifo.exists()

    def _wait_shared_led(self, timeout_s: float = 8.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._wheel_led_alive():
                return True
            if not self._wheel_drive_running():
                return False
            time.sleep(0.2)
        return self._wheel_led_alive()

    def _attach_shared_led(self) -> None:
        self._close_led_fd()
        deadline = time.monotonic() + 1.5
        last_err = ""
        while time.monotonic() < deadline:
            try:
                self.led_fifo_fd = os.open(
                    str(self._shared_led_fifo), os.O_WRONLY | os.O_NONBLOCK
                )
                self.led_fifo = self._shared_led_fifo
                self.led_shared = True
                self.led_proc = None
                self.led_error = ""
                # 挂上后先熄灭，避免上次调试留下的白光常亮继续烤灯珠
                try:
                    os.write(self.led_fifo_fd, b"b 48\noff\n")
                except OSError:
                    pass
                self.led_effect = "off"
                self.led_brightness = 48
                return
            except OSError as exc:
                last_err = str(exc)
                time.sleep(0.05)
        raise ValueError(last_err or "轮行灯环管道打不开")

    def _ensure_led(self):
        with self._led_lock:
            if self.led_shared and self.led_fifo_fd is not None:
                return
            if self.led_proc and self.led_proc.poll() is None and self.led_fifo_fd is not None:
                return
            self._close_led_fd()
            self.led_shared = False

            # 轮行在跑时必须等它的灯环，禁止自己再占 GPIO_57
            if self._wheel_drive_running():
                if not self._wait_shared_led():
                    raise ValueError("轮行已启动但灯环管道未就绪")
                self._attach_shared_led()
                return
            if self._wheel_led_alive():
                self._attach_shared_led()
                return

            self._ensure_tlmm()
            fifo = Path(tempfile.gettempdir()) / f"microduck-led-{os.getpid()}.fifo"
            if fifo.exists():
                try:
                    fifo.unlink()
                except OSError:
                    pass
            os.mkfifo(fifo, 0o666)
            self.led_fifo = fifo
            self.led_error = ""
            err_log = tempfile.NamedTemporaryFile(prefix="led-err-", delete=False)
            err_path = err_log.name
            # 直接 sudo -n 拉起，避免 white_flow 内部再 exec 一次
            cmd = sudo_cmd(
                sys.executable,
                str(LED_DIR / "white_flow.py"),
                "--remote",
                "--fifo",
                str(fifo),
                "--effect",
                "off",
                "--brightness",
                str(self.led_brightness),
                "--no-sudo",
            )
            try:
                self.led_proc = subprocess.Popen(
                    cmd,
                    cwd=str(LED_DIR),
                    stdout=subprocess.DEVNULL,
                    stderr=err_log,
                    start_new_session=True,
                )
            except OSError as exc:
                err_log.close()
                fifo.unlink(missing_ok=True)
                self.led_fifo = None
                raise ValueError(f"启动灯环失败: {exc}") from None

            # 写端保持打开，后续切换灯效只 write，不再反复 open
            deadline = time.monotonic() + 2.5
            last_err = ""
            while time.monotonic() < deadline:
                if self.led_proc.poll() is not None:
                    err_log.flush()
                    try:
                        detail = Path(err_path).read_text(errors="replace")[-300:].strip()
                    except OSError:
                        detail = ""
                    # GPIO 被轮行抢走时，改挂共享 fifo
                    if self._wheel_led_alive():
                        try:
                            self.led_proc.send_signal(signal.SIGTERM)
                        except OSError:
                            pass
                        self.led_proc = None
                        fifo.unlink(missing_ok=True)
                        self._attach_shared_led()
                        return
                    raise ValueError(detail or "灯环进程退出（检查 sudo / GPIO）")
                try:
                    fd = os.open(str(fifo), os.O_WRONLY | os.O_NONBLOCK)
                    self.led_fifo_fd = fd
                    break
                except OSError as exc:
                    last_err = str(exc)
                    time.sleep(0.02)
            else:
                self.led_stop()
                raise ValueError(last_err or "灯环 FIFO 未就绪")
            # 推一次 off，确认通路
            self._led_write(f"bright {self.led_brightness}\noff\n")

    def _close_led_fd(self):
        fd = self.led_fifo_fd
        self.led_fifo_fd = None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass

    def _led_write(self, text: str):
        fd = self.led_fifo_fd
        if fd is None:
            raise ValueError("灯环未启动")
        os.write(fd, text.encode())

    def led_set(self, effect: str, brightness: int | None = None):
        if effect != "off" and effect not in EFFECTS:
            raise ValueError(f"未知灯效 {effect!r}")
        if brightness is not None:
            if isinstance(brightness, bool) or not isinstance(brightness, int) or not 1 <= brightness <= 255:
                raise ValueError("亮度必须是 1～255 的整数")
            self.led_brightness = min(brightness, self._led_bright_cap)
        # 白光强制限幅，避免网页一点就满功率常亮
        if effect in ("white", "white50"):
            self.led_brightness = min(self.led_brightness, 64 if effect == "white" else 48)
        self._ensure_led()
        with self._led_lock:
            try:
                self._led_write(f"bright {self.led_brightness}\n{effect}\n")
            except OSError:
                # 管道断了就重挂/重启再写；共享模式下不要杀轮行的 white_flow
                self._close_led_fd()
                if not self.led_shared and self.led_proc and self.led_proc.poll() is None:
                    try:
                        self.led_proc.send_signal(signal.SIGTERM)
                    except OSError:
                        pass
                    self.led_proc = None
                self.led_shared = False
                self._ensure_led()
                self._led_write(f"bright {self.led_brightness}\n{effect}\n")
            self.led_effect = effect
            self.led_error = ""

    def led_stop(self):
        with self._led_lock:
            proc, fifo = self.led_proc, self.led_fifo
            shared = self.led_shared
            self.led_proc = None
            self.led_fifo = None
            self.led_shared = False
            self.led_effect = "off"
            try:
                if self.led_fifo_fd is not None:
                    # 共享轮行灯环时只熄灭，不要 quit 把轮行的进程杀掉
                    os.write(self.led_fifo_fd, b"off\n" if shared else b"off\nquit\n")
            except OSError:
                pass
            self._close_led_fd()
        if shared:
            return
        if proc and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except (ProcessLookupError, PermissionError, OSError):
                try:
                    proc.send_signal(signal.SIGTERM)
                except OSError:
                    pass
            try:
                proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError, OSError):
                    proc.kill()
                proc.wait(timeout=1)
        if fifo:
            fifo.unlink(missing_ok=True)

    # ---- laser：100% 常亮 / 关闭 ----
    def _release_fan(self):
        path = "/sys/bus/platform/drivers/gpio-fan/soc@0:gpio-fan"
        if not os.path.exists(path):
            return
        script = LASER_DIR / "release_fan.sh"
        try:
            subprocess.run(
                sudo_cmd("bash", str(script)),
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=1,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass

    def _kill_laser_holders(self):
        for pattern in ("laser_sine_pwm", "laser_onoff.py"):
            subprocess.run(
                sudo_cmd("pkill", "-f", pattern),
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        # 杀掉占着激光脚的 gpioset
        try:
            out = subprocess.check_output(["pgrep", "-af", "gpioset"], text=True)
        except (subprocess.CalledProcessError, FileNotFoundError):
            out = ""
        for line in out.splitlines():
            if f"{LASER_LINE}=" in line:
                try:
                    pid = int(line.split(None, 1)[0])
                    subprocess.run(
                        sudo_cmd("kill", "-TERM", str(pid)),
                        check=False,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                    )
                except ValueError:
                    pass

    def laser_start(self):
        with self._laser_lock:
            if self.laser_proc and self.laser_proc.poll() is None:
                self.laser_on = True
                return
            self.laser_error = ""
            self._release_fan()
            self._kill_laser_holders()
            cmd = sudo_cmd(
                "gpioset",
                "-m",
                "signal",
                LASER_CHIP,
                f"{LASER_LINE}=1",
            )
            try:
                self.laser_proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                    start_new_session=True,
                )
            except OSError as exc:
                raise ValueError(f"打开激光失败: {exc}") from None
            time.sleep(0.05)
            if self.laser_proc.poll() is not None:
                err = (self.laser_proc.stderr.read() or b"").decode(errors="replace")[-200:]
                self.laser_proc = None
                self.laser_on = False
                raise ValueError(err or "打开激光失败（检查 sudo / GPIO_106）")
            self.laser_on = True

    def laser_stop(self):
        with self._laser_lock:
            proc, self.laser_proc = self.laser_proc, None
            self.laser_on = False
            self.laser_error = ""
        if proc and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except (ProcessLookupError, PermissionError, OSError):
                try:
                    proc.send_signal(signal.SIGTERM)
                except OSError:
                    pass
            try:
                proc.wait(timeout=0.8)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError, OSError):
                    pass
        self._kill_laser_holders()
        # 确认拉低
        subprocess.run(
            sudo_cmd("gpioset", "-m", "time", "-s", "0.02", LASER_CHIP, f"{LASER_LINE}=0"),
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=1,
        )

    def laser_running(self) -> bool:
        with self._laser_lock:
            if self.laser_proc and self.laser_proc.poll() is None:
                self.laser_on = True
                return True
            if self.laser_on and (self.laser_proc is None or self.laser_proc.poll() is not None):
                self.laser_on = False
            return self.laser_on

    # ---- status / lifecycle ----
    def status(self):
        with self.lock:
            cam_running = self.camera_running
            ready = self.jpeg is not None
            led_alive = bool(
                (self.led_shared and self.led_fifo_fd is not None)
                or (self.led_proc and self.led_proc.poll() is None)
            )
            return {
                "camera": {
                    "running": cam_running,
                    "ready": ready,
                    "frames": self.frames,
                    "error": self.camera_error,
                    "width": self.width,
                    "height": self.height,
                    "fps": self.fps,
                },
                "speaker": {
                    "busy": self.speaker_busy,
                    "tag": self.speaker_tag,
                    "volume": self.volume,
                    "error": self.speaker_error,
                    "tags": list(TAGS.keys()),
                },
                "led": {
                    "running": led_alive,
                    "effect": self.led_effect,
                    "brightness": self.led_brightness,
                    "error": self.led_error,
                    "effects": [{"id": k, "name": v[0]} for k, v in EFFECTS.items()],
                },
                "laser": {
                    "running": self.laser_running(),
                    "error": self.laser_error,
                },
            }

    def _watchdog(self):
        while not self.closed:
            time.sleep(1)
            with self.lock:
                idle = self.camera_running and (time.monotonic() - self.last_view > CAMERA_IDLE_S)
                stalled = (
                    self.camera_running
                    and self.frames > 0
                    and time.monotonic() - self.last_frame > 10
                )
            if idle or stalled:
                if stalled:
                    with self.lock:
                        self.camera_error = "超过 10 秒无新帧，已自动关闭摄像头"
                self.camera_stop()

    def close(self):
        with self.lock:
            self.closed = True
        self.camera_stop()
        self.speaker_stop()
        self.led_stop()
        self.laser_stop()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        path = getattr(self, "path", "")
        if path.startswith(("/api/camera/frame", "/api/status", "/api/camera/stream")):
            return
        print("[%s] " % self.address_string() + fmt % args)

    def _send(self, code, data=b"", mime="application/json; charset=utf-8", headers=None):
        if isinstance(data, dict):
            data = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(code)
        if code != 204:
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        if headers:
            for key, value in headers.items():
                self.send_header(key, str(value))
        self.end_headers()
        if code != 204 and data:
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length < 0 or length > 1_000_000:
            raise ValueError("请求体过大")
        raw = self.rfile.read(length) if length else b"{}"
        data = json.loads(raw or b"{}")
        if not isinstance(data, dict):
            raise ValueError("参数必须是 JSON 对象")
        return data

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type, X-CyberDuck")
        self.end_headers()

    def do_GET(self):
        parsed = urlsplit(self.path)
        path = parsed.path
        bench: RobotBench = self.server.bench

        if path in ("/", "/index.html"):
            html = (STATIC_DIR / "index.html").read_bytes()
            self._send(200, html, "text/html; charset=utf-8")
            return
        if path.startswith("/static/"):
            name = path[len("/static/") :]
            if ".." in name or name.startswith("/"):
                self._send(404, {"error": "Not found"})
                return
            file = STATIC_DIR / name
            if not file.is_file():
                self._send(404, {"error": "Not found"})
                return
            mime = {
                ".css": "text/css; charset=utf-8",
                ".js": "application/javascript; charset=utf-8",
                ".png": "image/png",
                ".svg": "image/svg+xml",
            }.get(file.suffix, "application/octet-stream")
            self._send(200, file.read_bytes(), mime)
            return
        if path == "/api/status":
            self._send(200, bench.status())
            return
        if path == "/api/camera/frame":
            params = parse_qs(parsed.query)
            after = None
            if "after" in params:
                try:
                    after = max(0, int(params["after"][0]))
                except ValueError:
                    after = 0
            wait_s = 1.5
            if "wait" in params:
                try:
                    wait_s = max(0.05, min(2.0, int(params["wait"][0]) / 1000.0))
                except ValueError:
                    pass
            jpeg, seq, ready = bench.next_frame(after=after, timeout=wait_s)
            if not ready:
                self._send(503, {"error": "摄像头未就绪"})
            elif jpeg is None:
                self._send(204, b"", headers={"X-Frame-Seq": seq})
            else:
                self._send(200, jpeg, "image/jpeg", headers={"X-Frame-Seq": seq})
            return
        if path == "/api/camera/stream":
            self._camera_stream(bench)
            return
        self._send(404, {"error": "Not found"})

    def _camera_stream(self, bench: RobotBench):
        with bench.lock:
            if not bench.camera_running:
                self._send(503, {"error": "请先开启摄像头"})
                return
        if not bench._stream_sem.acquire(blocking=False):
            self._send(429, {"error": "观看人数过多，请关闭其他页面"})
            return
        self.close_connection = True
        try:
            self.connection.settimeout(5)
        except OSError:
            pass
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=duckframe")
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Connection", "close")
        self.end_headers()
        last = -1
        try:
            while not bench.closed:
                jpeg, seq, ready = bench.next_frame(after=last, timeout=2.0)
                if not ready:
                    break
                if jpeg is None:
                    continue
                last = seq
                self.wfile.write(
                    b"--duckframe\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(jpeg)).encode()
                    + b"\r\n\r\n"
                    + jpeg
                    + b"\r\n"
                )
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            pass
        finally:
            bench._stream_sem.release()

    def do_POST(self):
        path = urlsplit(self.path).path
        bench: RobotBench = self.server.bench
        try:
            args = self._read_json()
            if path == "/api/camera/start":
                bench.camera_start()
            elif path == "/api/camera/stop":
                bench.camera_stop()
            elif path == "/api/speaker/play":
                bench.speaker_play(str(args.get("tag", "greet")))
            elif path == "/api/speaker/stop":
                bench.speaker_stop()
            elif path == "/api/speaker/volume":
                bench.set_volume(args.get("volume"))
            elif path == "/api/led/set":
                bench.led_set(str(args.get("effect", "off")), args.get("brightness"))
            elif path == "/api/led/stop":
                bench.led_stop()
            elif path == "/api/laser/start":
                bench.laser_start()
            elif path == "/api/laser/stop":
                bench.laser_stop()
            else:
                self._send(404, {"error": "Not found"})
                return
            self._send(200, bench.status())
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._send(400, {"error": str(exc)})
        except Exception as exc:
            self._send(500, {"error": str(exc)})


def main():
    parser = argparse.ArgumentParser(description="microDuckPro Web 控制端")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--width", type=int, default=PREVIEW_WIDTH)
    parser.add_argument("--height", type=int, default=PREVIEW_HEIGHT)
    parser.add_argument("--fps", type=int, default=PREVIEW_FPS)
    parser.add_argument("--quality", type=int, default=PREVIEW_QUALITY)
    args = parser.parse_args()

    bench = RobotBench(width=args.width, height=args.height, fps=args.fps, quality=args.quality)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.bench = bench

    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    print(f"CyberDuck 控制端已启动  {args.width}x{args.height} @ {args.fps} fps", flush=True)
    print(f"  本机:   http://127.0.0.1:{args.port}/", flush=True)
    for ip in local_ips():
        print(f"  局域网: http://{ip}:{args.port}/", flush=True)
    print("浏览器打开上述地址即可控制", flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        bench.close()


if __name__ == "__main__":
    main()
