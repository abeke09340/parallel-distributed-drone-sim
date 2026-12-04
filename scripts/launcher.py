#!/usr/bin/env python3
"""
Minimal cross-platform local launcher & LAN orchestrator for Distributed Drone Swarm.
Zero external dependencies (Python 3 stdlib only). Works on macOS, Windows, and Linux.

Serves visualization/index.html on http://localhost:3000 and exposes:
  GET  /api/info   - OS, LAN IP, binary readiness, running state
  POST /api/probe  - Ping + peer launcher reachability + OS-specific troubleshooting checklist
  POST /api/build  - Build simulation_node via CMake if missing
  POST /api/start  - Launch 1-PC local simulation or 2-PC LAN (--tcp) across both machines
  POST /api/stop   - Stop managed local (and optionally remote) simulation processes
"""

import atexit
import ipaddress
import json
import os
import platform
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
VIS_HTML = ROOT_DIR / "visualization" / "index.html"
DEFAULT_LAUNCHER_PORT = int(os.environ.get("SIM_LAUNCHER_PORT", "3000"))
DEFAULT_TCP_PORT = int(os.environ.get("SIM_TCP_PORT", "9000"))

_state_lock = threading.Lock()
_managed_procs = []
_sim_state = {
    "mode": "idle",       # "idle" | "local" | "lan"
    "rank": None,         # 0 | 1 | None
    "peer_ip": "",
    "transport": "",      # "mpi" | "tcp" | ""
    "last_error": "",
}


def detect_os():
    sys_name = platform.system().lower()
    if sys_name == "darwin":
        return "macos", "macOS"
    if sys_name == "windows":
        return "windows", "Windows"
    return "linux", "Linux"


def detect_lan_ips():
    """Return best primary LAN IPv4 plus list of non-loopback IPv4 candidates."""
    primary = ""
    for target in (("8.8.8.8", 80), ("192.168.1.1", 80), ("10.0.0.1", 80)):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(target)
                ip = s.getsockname()[0]
                if ip and not ip.startswith("127."):
                    primary = ip
                    break
        except OSError:
            continue

    ips = []
    if primary:
        ips.append(primary)
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass

    return (primary or (ips[0] if ips else "127.0.0.1")), ips


def find_simulation_binary():
    exe = ".exe" if os.name == "nt" else ""
    candidates = [
        ROOT_DIR / "build" / f"simulation_node{exe}",
        ROOT_DIR / "build" / "Release" / f"simulation_node{exe}",
        ROOT_DIR / "build" / "Debug" / f"simulation_node{exe}",
        ROOT_DIR / "bin" / f"simulation_node{exe}",
    ]
    for path in candidates:
        if path.is_file():
            return path
    return None


def build_simulation_binary():
    cmake = shutil.which("cmake")
    if not cmake:
        return False, None, "cmake is not installed or not in PATH."

    cfg_cmd = [cmake, "-B", str(ROOT_DIR / "build"), "-DCMAKE_BUILD_TYPE=Release"]
    bld_cmd = [
        cmake,
        "--build",
        str(ROOT_DIR / "build"),
        "--config",
        "Release",
        "--target",
        "simulation_node",
        "-j",
    ]
    try:
        r1 = subprocess.run(
            cfg_cmd, cwd=str(ROOT_DIR), capture_output=True, text=True, timeout=120
        )
        if r1.returncode != 0:
            return False, None, (r1.stderr or r1.stdout)[-1200:]
        r2 = subprocess.run(
            bld_cmd, cwd=str(ROOT_DIR), capture_output=True, text=True, timeout=240
        )
        if r2.returncode != 0:
            return False, None, (r2.stderr or r2.stdout)[-1200:]
    except Exception as exc:
        return False, None, str(exc)

    binary = find_simulation_binary()
    if not binary:
        return False, None, "Build finished but simulation_node binary was not found."
    return True, binary, "Build succeeded."


def validate_ip(raw_ip):
    ip = (raw_ip or "").strip()
    try:
        parsed = ipaddress.ip_address(ip)
        return str(parsed)
    except ValueError:
        return None


def ping_host(ip):
    """Run a single ICMP ping without shell interpolation. Returns (ok, rtt_ms)."""
    os_key, _ = detect_os()
    if os_key == "windows":
        cmd = ["ping", "-n", "1", "-w", "1200", ip]
    elif os_key == "macos":
        cmd = ["ping", "-c", "1", "-W", "1000", ip]
    else:
        cmd = ["ping", "-c", "1", "-W", "1", ip]
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=3)
        if res.returncode != 0:
            return False, None
        m = re.search(r"time[=<]\s*([0-9.]+)\s*ms", res.stdout, re.IGNORECASE)
        return True, (float(m.group(1)) if m else None)
    except Exception:
        return False, None


def http_json(url, payload=None, timeout=3.0):
    data = None
    headers = {"Accept": "application/json"}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def build_checklist(local_os, peer_os, status):
    """Return concrete, minimal OS-specific fixes when probe fails."""
    pair = {local_os, peer_os}
    items = []
    if status == "network_unreachable":
        items.append(
            "Both PCs must be on the same Wi-Fi/LAN without Client (AP) Isolation. "
            "Phone hotspots often block PC-to-PC traffic — try a Wi-Fi router or Windows/macOS hotspot."
        )
        items.append("Double-check the peer IP shown in the launcher on the second PC.")
    else:
        items.append("Make sure the launcher (start.bat / start.command) is already running on the second PC.")

    if "windows" in pair:
        items.append(
            "Windows: set the Wi-Fi network profile to Private (not Public) and allow TCP ports 3000, 8080, 8081, 9000 in Windows Defender Firewall."
        )
        items.append(
            'Windows PowerShell (Run as Administrator): '
            'New-NetFirewallRule -DisplayName "DroneSwarmLAN" -Direction Inbound -Protocol TCP -LocalPort 3000,8080,8081,9000 -Action Allow'
        )
    if "macos" in pair:
        items.append(
            "macOS: open System Settings -> Privacy & Security -> Local Network and enable access for Terminal / Python."
        )
        items.append(
            "macOS: if Firewall is on (System Settings -> Network -> Firewall), disable 'Block all incoming connections' and allow simulation_node / Python."
        )
    return items


def cleanup_dead_procs():
    alive = []
    for p in _managed_procs:
        if p.poll() is None:
            alive.append(p)
    _managed_procs[:] = alive
    if not _managed_procs and _sim_state["mode"] != "idle":
        _sim_state["mode"] = "idle"
        _sim_state["rank"] = None
        _sim_state["transport"] = ""


def stop_local_procs():
    with _state_lock:
        for p in _managed_procs:
            if p.poll() is None:
                try:
                    p.terminate()
                except OSError:
                    pass
        deadline = time.time() + 2.0
        for p in _managed_procs:
            rem = max(0.05, deadline - time.time())
            try:
                p.wait(timeout=rem)
            except subprocess.TimeoutExpired:
                try:
                    p.kill()
                except OSError:
                    pass
        _managed_procs.clear()
        _sim_state["mode"] = "idle"
        _sim_state["rank"] = None
        _sim_state["peer_ip"] = ""
        _sim_state["transport"] = ""
        _sim_state["last_error"] = ""


def get_info_dict():
    os_key, os_label = detect_os()
    lan_ip, ips = detect_lan_ips()
    binary = find_simulation_binary()
    with _state_lock:
        cleanup_dead_procs()
        running = len(_managed_procs) > 0
        state_copy = dict(_sim_state)
    return {
        "ok": True,
        "os": os_key,
        "os_label": os_label,
        "hostname": socket.gethostname(),
        "lan_ip": lan_ip,
        "ips": ips,
        "binary_ready": binary is not None,
        "binary_path": str(binary) if binary else "",
        "has_mpi": shutil.which("mpirun") is not None,
        "running": running,
        "mode": state_copy["mode"],
        "rank": state_copy["rank"],
        "peer_ip": state_copy["peer_ip"],
        "transport": state_copy["transport"],
        "launcher_port": DEFAULT_LAUNCHER_PORT,
        "tcp_port": DEFAULT_TCP_PORT,
        "telemetry_ports": [8080, 8081],
    }


def start_local_simulation(drones=500):
    stop_local_procs()
    binary = find_simulation_binary()
    if not binary:
        ok, binary, msg = build_simulation_binary()
        if not ok:
            return {"ok": False, "error": f"Auto-build failed: {msg}"}

    drones = max(10, min(5000, int(drones)))
    mpirun = shutil.which("mpirun")
    procs = []
    transport = "tcp"

    # Prefer direct TCP pair if mpirun is absent (e.g. Windows without MS-MPI),
    # otherwise use mpirun -np 2 on 1 PC to keep native MPI mode working locally.
    if mpirun and os.name != "nt":
        cmd = [mpirun, "-np", "2", str(binary), "--drones", str(drones)]
        p = subprocess.Popen(cmd, cwd=str(ROOT_DIR))
        procs.append(p)
        transport = "mpi"
    else:
        p1 = subprocess.Popen(
            [
                str(binary), "--tcp", "--rank", "1",
                "--port", str(DEFAULT_TCP_PORT + 1),
                "--peer", f"127.0.0.1:{DEFAULT_TCP_PORT}",
                "--drones", str(drones),
            ],
            cwd=str(ROOT_DIR),
        )
        p0 = subprocess.Popen(
            [
                str(binary), "--tcp", "--rank", "0",
                "--port", str(DEFAULT_TCP_PORT),
                "--peer", f"127.0.0.1:{DEFAULT_TCP_PORT + 1}",
                "--drones", str(drones),
            ],
            cwd=str(ROOT_DIR),
        )
        procs.extend([p1, p0])
        transport = "tcp"

    with _state_lock:
        _managed_procs.extend(procs)
        _sim_state["mode"] = "local"
        _sim_state["rank"] = 0
        _sim_state["peer_ip"] = "localhost"
        _sim_state["transport"] = transport
        _sim_state["last_error"] = ""

    return {
        "ok": True,
        "mode": "local",
        "transport": transport,
        "host0": "localhost",
        "host1": "localhost",
    }


def start_lan_simulation(role, peer_ip, local_ip="", drones=500, remote_start=True, launcher_port=DEFAULT_LAUNCHER_PORT):
    clean_peer = validate_ip(peer_ip)
    if not clean_peer:
        return {"ok": False, "error": "Invalid peer IPv4 address."}
    if role not in ("host", "peer"):
        return {"ok": False, "error": "Role must be 'host' (Node 0) or 'peer' (Node 1)."}

    my_ip, _ = detect_lan_ips()
    clean_local = validate_ip(local_ip) or my_ip
    drones = max(10, min(5000, int(drones)))

    stop_local_procs()
    binary = find_simulation_binary()
    if not binary:
        ok, binary, msg = build_simulation_binary()
        if not ok:
            return {"ok": False, "error": f"Local auto-build failed: {msg}"}

    # When starting as Host (Node 0), automatically trigger Peer (Node 1) first so it is listening on :9000
    remote_result = None
    if role == "host" and remote_start:
        try:
            remote_result = http_json(
                f"http://{clean_peer}:{int(launcher_port)}/api/start",
                payload={
                    "mode": "lan",
                    "role": "peer",
                    "peer_ip": clean_local,
                    "local_ip": clean_peer,
                    "drones": drones,
                    "remote_start": False,
                },
                timeout=30.0,
            )
            if not remote_result.get("ok"):
                return {
                    "ok": False,
                    "error": f"Peer PC failed to start: {remote_result.get('error', 'unknown error')}",
                }
            # Brief head-start so Peer binds TCP :9000 before Host dials
            time.sleep(0.35)
        except Exception as exc:
            return {
                "ok": False,
                "error": f"Could not trigger launcher on peer PC ({clean_peer}:{launcher_port}): {exc}",
            }

    rank = 0 if role == "host" else 1
    cmd = [
        str(binary),
        "--tcp",
        "--rank", str(rank),
        "--port", str(DEFAULT_TCP_PORT),
        "--peer", f"{clean_peer}:{DEFAULT_TCP_PORT}",
        "--drones", str(drones),
    ]
    proc = subprocess.Popen(cmd, cwd=str(ROOT_DIR))

    with _state_lock:
        _managed_procs.append(proc)
        _sim_state["mode"] = "lan"
        _sim_state["rank"] = rank
        _sim_state["peer_ip"] = clean_peer
        _sim_state["transport"] = "tcp"
        _sim_state["last_error"] = ""

    return {
        "ok": True,
        "mode": "lan",
        "role": role,
        "rank": rank,
        "transport": "tcp",
        "host0": "localhost" if rank == 0 else clean_peer,
        "host1": clean_peer if rank == 0 else "localhost",
        "remote_started": bool(remote_result and remote_result.get("ok")),
    }


class LauncherHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        sys.stdout.write(f"[Launcher] {self.address_string()} - {fmt % args}\n")
        sys.stdout.flush()

    def _send_cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send_json(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self._send_cors()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0 or length > 65536:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_OPTIONS(self):
        self.send_response(204)
        self._send_cors()
        self.end_headers()

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            if not VIS_HTML.is_file():
                self.send_error(404, "visualization/index.html not found")
                return
            data = VIS_HTML.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return

        if path == "/api/info":
            self._send_json(200, get_info_dict())
            return

        if path == "/api/state":
            qs = urllib.parse.parse_qs(self.path.split("?", 1)[1] if "?" in self.path else "")
            raw_host = (qs.get("host", ["localhost"])[0] or "localhost").strip()
            try:
                port = int(qs.get("port", ["8080"])[0])
            except ValueError:
                self._send_json(400, {"ok": False, "error": "Invalid port"})
                return
            if port not in (8080, 8081):
                self._send_json(400, {"ok": False, "error": "Port must be 8080 or 8081"})
                return
            host = "127.0.0.1" if raw_host in ("localhost", "127.0.0.1") else validate_ip(raw_host)
            if not host:
                self._send_json(400, {"ok": False, "error": "Invalid host"})
                return
            try:
                with urllib.request.urlopen(f"http://{host}:{port}/state", timeout=1.0) as resp:
                    raw = resp.read()
                self.send_response(200)
                self._send_cors()
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
            except Exception:
                self.send_response(502)
                self._send_cors()
                self.send_header("Content-Length", "0")
                self.end_headers()
            return

        self.send_error(404, "Not found")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._read_json()
        except Exception:
            self._send_json(400, {"ok": False, "error": "Invalid JSON body"})
            return

        if path == "/api/probe":
            peer_ip = validate_ip(body.get("peer_ip", ""))
            if not peer_ip:
                self._send_json(400, {"ok": False, "error": "Enter a valid IPv4 address (e.g. 192.168.1.42)."})
                return
            local_os = body.get("local_os") or detect_os()[0]
            peer_os = body.get("peer_os") or "windows"
            lport = int(body.get("launcher_port") or DEFAULT_LAUNCHER_PORT)

            ping_ok, ping_ms = ping_host(peer_ip)
            peer_info = None
            peer_launcher_ok = False
            try:
                peer_info = http_json(f"http://{peer_ip}:{lport}/api/info", timeout=2.5)
                peer_launcher_ok = bool(peer_info and peer_info.get("ok"))
            except Exception:
                peer_launcher_ok = False

            if peer_launcher_ok:
                status = "ready"
                msg = (
                    f"Connected to peer {peer_info.get('os_label', '')} PC ({peer_info.get('hostname', peer_ip)})"
                    + (f" · ping {ping_ms:.1f} ms" if ping_ms is not None else "")
                    + ". Ready to launch both PCs!"
                )
                checklist = []
            elif ping_ok:
                status = "launcher_unreachable"
                msg = (
                    f"Ping to {peer_ip} works"
                    + (f" ({ping_ms:.1f} ms)" if ping_ms is not None else "")
                    + f", but launcher port :{lport} is not reachable."
                )
                checklist = build_checklist(local_os, peer_os, status)
            else:
                status = "network_unreachable"
                msg = f"Cannot reach {peer_ip} (ping failed and port :{lport} did not respond)."
                checklist = build_checklist(local_os, peer_os, status)

            self._send_json(
                200,
                {
                    "ok": peer_launcher_ok,
                    "status": status,
                    "ping_ok": ping_ok,
                    "ping_ms": ping_ms,
                    "peer_launcher_ok": peer_launcher_ok,
                    "peer_info": peer_info,
                    "message": msg,
                    "checklist": checklist,
                },
            )
            return

        if path == "/api/build":
            ok, binary, msg = build_simulation_binary()
            self._send_json(
                200 if ok else 500,
                {"ok": ok, "binary_path": str(binary) if binary else "", "message": msg},
            )
            return

        if path == "/api/start":
            mode = body.get("mode", "local")
            drones = body.get("drones", 500)
            if mode == "local":
                res = start_local_simulation(drones=drones)
            elif mode == "lan":
                res = start_lan_simulation(
                    role=body.get("role", "host"),
                    peer_ip=body.get("peer_ip", ""),
                    local_ip=body.get("local_ip", ""),
                    drones=drones,
                    remote_start=bool(body.get("remote_start", True)),
                    launcher_port=int(body.get("launcher_port") or DEFAULT_LAUNCHER_PORT),
                )
            else:
                res = {"ok": False, "error": f"Unknown mode: {mode}"}
            self._send_json(200 if res.get("ok") else 400, res)
            return

        if path == "/api/stop":
            remote_ip = validate_ip(body.get("peer_ip", ""))
            lport = int(body.get("launcher_port") or DEFAULT_LAUNCHER_PORT)
            stop_local_procs()
            if remote_ip:
                try:
                    http_json(f"http://{remote_ip}:{lport}/api/stop", payload={}, timeout=2.0)
                except Exception:
                    pass
            self._send_json(200, {"ok": True})
            return

        self.send_error(404, "Not found")


def main():
    port = DEFAULT_LAUNCHER_PORT
    no_browser = "--no-browser" in sys.argv
    for i, arg in enumerate(sys.argv[1:], start=1):
        if arg == "--port" and i + 1 < len(sys.argv):
            port = int(sys.argv[i + 1])

    atexit.register(stop_local_procs)
    server = ThreadingHTTPServer(("0.0.0.0", port), LauncherHandler)
    lan_ip, _ = detect_lan_ips()
    os_key, os_label = detect_os()
    print("=" * 62)
    print(f" Distributed Drone Swarm Launcher ({os_label})")
    print(f" Local UI : http://localhost:{port}")
    print(f" LAN IP   : {lan_ip}  (share this IP with the second PC)")
    print(f" Binary   : {find_simulation_binary() or 'not built yet (will auto-build)'}")
    print("=" * 62)
    sys.stdout.flush()

    if not no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(f"http://localhost:{port}")).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[Launcher] Shutting down...")
    finally:
        stop_local_procs()
        server.server_close()


if __name__ == "__main__":
    main()
