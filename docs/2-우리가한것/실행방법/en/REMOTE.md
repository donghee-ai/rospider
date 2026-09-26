---
id: guide-remote-en
title: Viewing the Server Screen Remotely (English)
type: guide
status: active
updated: 2026-09-26
tags: [remote, vnc, novnc, ssh]
related: [guide-setup-en, guide-remote-ko, guide-simulation-en, index-tools]
---

# Viewing the Server Screen Remotely (English)

> 한국어판: [docs/2-우리가한것/실행방법/ko/REMOTE.md](../ko/REMOTE.md)
> Both documents must stay in sync. Do not edit only one side.

**One browser URL shows the server's desktop.** Nothing is installed on your laptop.

```
http://<server>:6080/go.html
```

Use it when you need to drive a GPU-rendered window — Gazebo, RViz, Isaac Sim — from somewhere else.

---

## Why this way

| Approach | Problem |
| --- | --- |
| `ssh -X` (X11 forwarding) | GL commands cross the network; Gazebo is effectively unusable |
| Installing a VNC client | On Windows we hit reserved ports, a DLL conflict and a paid-account wall (see "Pitfalls") |
| **noVNC (this document)** | The server renders and sends **pixels only**. The client is just a browser |

Rendering stays on the server GPU, so 3D behaves properly.

---

## One-time setup

On the server:

```bash
sudo apt install -y x11vnc      # the only step that needs sudo
x11vnc -storepasswd             # set the VNC password (~/.vnc/passwd)

python3 -m pip install --user websockify
git clone --depth 1 https://github.com/novnc/noVNC.git ~/novnc
```

Add a convenience page so the long URL is not typed every time:

```bash
cat > ~/novnc/go.html <<'HTML'
<!doctype html>
<meta charset="utf-8">
<title>ROSpider remote screen</title>
<script>
  const host = location.hostname, port = location.port || 6080;
  location.replace(`vnc.html?host=${host}&port=${port}&autoconnect=1&resize=scale&quality=6&compression=2`);
</script>
HTML
```

---

## Daily use

```bash
cd ~/rospider
./tools/remote_view.sh start          # x11vnc (screen :0 → 5900)
BIND=<server> ./tools/novnc.sh start  # browser proxy (6080)
```

Without `BIND` the script uses its default. It is **not opened to the plain LAN** — only to an
encrypted overlay address such as Tailscale.

In the browser:

```
http://<server>:6080/go.html
```

The password is the one set with `x11vnc -storepasswd`.

To stop:

```bash
./tools/novnc.sh stop
./tools/remote_view.sh stop
```

---

## When the screen is cut off

A 4K server screen (3840×2160) is larger than the browser window. `go.html` adds `resize=scale`,
which **fits the height and leaves margins on the sides**. Typing the URL yourself:

```
http://<server>:6080/vnc.html?host=<server>&port=6080&autoconnect=1&resize=scale
```

The tab on the left edge → Settings → Scaling Mode does the same.

- **Local Scaling** — fits the window, keeps aspect ratio (recommended)
- **Remote Resizing** — asks the server to match the window. No margins, but it does not always work

If the text is too small, lower the server resolution. It is easy to undo.

```bash
DISPLAY=:0 xrandr --output DP-0 --mode 1920x1080     # undo: --mode 3840x2160
```

---

## Know this

- **It shares the physical screen.** Anyone sitting at the machine sees the same thing and shares the mouse
- **Do not record lecture video through this.** The pixels are compressed. Record on the server and
  copy the file instead
- If you only need data, do not move the whole screen. Topics and camera streams are lighter in a web tool

---

## Pitfalls

Only things actually hit.

| # | Symptom | Cause | Fix |
| --- | --- | --- | --- |
| 1 | `ssh -L` fails with `bind [127.0.0.1]:5900: Permission denied` | The port is blocked **on the laptop**, often because Windows reserved that range for Hyper-V/WSL | Change only the laptop-side port: `ssh -L 15900:localhost:5900 ...` → viewer at `localhost:15900` |
| 2 | The tunnel command ran but nothing appears on the laptop | It was run **inside the server session**, so the server tunnelled to itself | Run `ssh -L` in the **laptop's** terminal |
| 3 | The VNC client dies with `nvspcap64.dll ... 0xc0000428` | The NVIDIA overlay (ShadowPlay) DLL fails signature validation. That is NVIDIA App, not the driver | Turn off the in-game overlay in NVIDIA App, or use the client-free approach in this document |
| 4 | RealVNC demands an account | Connect is a cloud product. Its free tier is non-commercial and limited to 3 devices | Use the browser (noVNC) or an open-source client such as TigerVNC |
| 5 | The screen is cut off | The server resolution is larger than the window | `resize=scale` (above) |
| 6 | Cleaning up with `pkill -f` kills the whole command (exit 137) | The pattern matches its own command line | Clean up through `tools/*.sh`, which use a PID file or a non-matching pattern |
| 7 | Connected, but the screen is black | The server monitor is in power saving (DPMS Off) or the screensaver is on; VNC just sends that black screen | On the server: `DISPLAY=:0 xset dpms force on` (if locked, unlock with the password in the browser view) |
| 8 | The web page loads but says "Failed to connect to server" | The noVNC proxy looked for VNC at `<server>:5900`, while x11vnc only listens on localhost (log: `Connection refused`) | Point the proxy at `127.0.0.1:5900` (`tools/novnc.sh`). No need to open x11vnc to the network — with `BIND` it also opened on all of IPv6 (`[::]`) |

---

## Related

- [Setup](SETUP.md) — container and development environment
- [Bringing up the simulation](SIMULATION.md) — what you will be looking at
- [tools/](../../../../tools/) — `remote_view.sh`, `novnc.sh`
