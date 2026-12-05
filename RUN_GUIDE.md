# Automated Setup & Run Guide (1 PC or 2 PCs over LAN)

This guide is designed so that **an AI coding agent can set up, build, verify, and start the entire project automatically**, leaving the user (or instructor) with only one action: **open `http://localhost:3000` and click Launch**.

Supports **Windows ↔ Windows**, **macOS ↔ Windows**, **macOS ↔ macOS**, and **1-PC Local Mode** — no MPI, SSH, or WSL2 required for 2-PC LAN mode.

---

## 🤖 Instructions for AI Agents (Execute Automatically)

If the user asked you to run or set up this project, **execute Steps 1–6 below without asking unnecessary questions**, then report the final summary in Step 6.

### Step 1 — Detect OS & Check Prerequisites
- **macOS:** Verify `python3`, `cmake`, and `clang++`. If `cmake` or `libomp` is missing, install with `brew install cmake libomp`. (MPI is optional; `simulation_node` builds in TCP-only mode without MPI.)
- **Windows:** Verify `py -3` (or `python`), `cmake`, and a C++20 compiler (Visual Studio / Build Tools MSVC or MinGW). **Do NOT install MS-MPI or WSL2** — native Windows uses built-in `--tcp` mode.
- **Linux:** Verify `python3`, `cmake`, `g++`, and `libomp-dev`.

### Step 2 — Build `simulation_node`
Run from the repository root:

- **macOS / Linux:**
  ```bash
  cmake -B build -DCMAKE_BUILD_TYPE=Release
  cmake --build build --target simulation_node -j
  ```
- **Windows (PowerShell):**
  ```powershell
  cmake -B build -DCMAKE_BUILD_TYPE=Release
  cmake --build build --config Release --target simulation_node -j
  ```
Verify the binary exists at `build/simulation_node` (macOS/Linux) or `build/Release/simulation_node.exe` (Windows).  
*(Do not modify struct sizes in `include/comm/protocol.hpp` — both PCs verify exact cross-OS ABI equality via a 12-byte TCP handshake `SIMTCP01`.)*

### Step 3 — Clear Stale Processes on Required Ports
Required TCP ports: `3000` (launcher UI & remote orchestrator), `9000` (simulation `--tcp` link), `8080` (Node 0 telemetry), `8081` (Node 1 telemetry).

- **macOS / Linux:**
  ```bash
  pkill -f "scripts/launcher.py" 2>/dev/null || true
  pkill -f "simulation_node" 2>/dev/null || true
  ```
- **Windows (PowerShell):**
  ```powershell
  Get-Process simulation_node -ErrorAction SilentlyContinue | Stop-Process -Force
  ```
  *(If port `3000` is occupied by an old `launcher.py`, stop that Python process as well.)*

### Step 4 — Check OS Network & Firewall Settings (For 2-PC LAN Mode)
- **Windows (PowerShell):**
  1. Check active network profile: `Get-NetConnectionProfile`. If `NetworkCategory` is `Public`, note that it should be `Private`.
  2. Check if rule `DroneSwarmLAN` exists: `Get-NetFirewallRule -DisplayName "DroneSwarmLAN" -ErrorAction SilentlyContinue`.
  3. If missing, attempt to create it (or if not elevated, print the exact command for the user to run in an Administrator PowerShell):
     ```powershell
     New-NetFirewallRule -DisplayName "DroneSwarmLAN" -Direction Inbound -Protocol TCP -LocalPort 3000,8080,8081,9000 -Action Allow
     ```
- **macOS:**
  1. Check firewall state:
     ```bash
     /usr/libexec/ApplicationFirewall/socketfilterfw --getglobalstate --getblockall
     ```
     If Firewall is enabled with "Block all incoming connections", tell the user to disable "Block all incoming connections" in *System Settings → Network → Firewall*.
  2. On macOS 15+, remind the user that if 2-PC probe returns `Errno 65: No route to host` while `ping` succeeds, they must enable **Python** in *System Settings → Privacy & Security → Local Network* and then restart the launcher.

### Step 5 — Start the Launcher Server in Background & Verify
Start the zero-dependency Python launcher as a background/daemon process from the repository root:

- **macOS / Linux:**
  ```bash
  python3 -u scripts/launcher.py --no-browser
  ```
- **Windows:**
  ```powershell
  py -3 -u scripts\launcher.py --no-browser
  ```

Wait ~1 second and verify the server is healthy:
```bash
curl -s http://127.0.0.1:3000/api/info
```
Confirm the JSON response has `"ok": true` and `"binary_ready": true`, and read `"lan_ip"`.

### Step 6 — Report Back to the User (Keep It Short)
Tell the user ONLY:
1. **Open in browser:** `http://localhost:3000`
2. **This PC's LAN IP:** `<lan_ip from /api/info>`
3. **Any required manual OS action** (only if Step 4 found a missing Windows Firewall rule or macOS Firewall block).
4. **Next click:**
   - **1 PC:** Select **1 PC (Local)** → **Start Local Simulation**.
   - **2 PCs:** On PC 2, just leave `http://localhost:3000` open and share its LAN IP. On PC 1, select **2 PCs (Connect over LAN)** → choose both OSes → enter PC 2's IP → **1. Ping & Test Connection** → **2. Connect & Launch Both PCs**.

---

## 👤 For Humans / Instructors (Manual 1-Click Start)

If you are starting manually without an agent:
- **macOS:** Double-click `start.command` (or run `./start.command`).
- **Windows:** Double-click `start.bat`.

Your browser will open `http://localhost:3000` automatically with the **Connect 2 PCs / 1 PC Local** wizard:
1. **Both PCs must be on the same Wi-Fi/LAN without Client (AP) Isolation.** *(Use a regular Wi-Fi router or a Windows/macOS hotspot — phone hotspots often isolate clients.)*
2. **On PC 2 (Node 1 — East Sector):** Just open `start.bat` / `start.command` and read its `LAN IP`. Do not click anything else.
3. **On PC 1 (Node 0 — West Sector):** Choose **2 PCs (Connect over LAN)**, select both OSes, enter PC 2's IP, click **1. Ping & Test Connection**, then **2. Connect & Launch Both PCs**.
4. Both PCs launch automatically, pass the TCP protocol handshake, and display both sectors (blue Node 0 + green Node 1 drones with live cross-border migration) on both screens.

---

## 🛠 Troubleshooting Quick Reference

| Error / Symptom | Cause | Fix |
|---|---|---|
| `[Errno 65] No route to host` on macOS (while `ping` works) | macOS blocked Local Network for the running Python process | Enable **Python** in *System Settings → Privacy & Security → Local Network*, then **restart** the launcher |
| `Ping failed` and port `:3000` unreachable | Different networks or Wi-Fi **AP / Client Isolation** | Connect both PCs to the same Wi-Fi router or a Windows/macOS hotspot |
| `Ping OK`, but port `:3000` unreachable | Launcher not running on PC 2, or Windows Firewall blocking | Start `start.bat` on PC 2, set Wi-Fi profile to **Private**, and run the `New-NetFirewallRule` command above as Admin |
| `Protocol layout mismatch` | Different code versions on the two PCs | Run `git pull origin main` and rebuild `simulation_node` on both PCs |
| Only one sector visible on map | Old browser tab or stale `index.html` without `/api/state` proxy | Pull latest `main`, restart launcher, and hard-refresh (`Cmd+R` / `F5`) |
