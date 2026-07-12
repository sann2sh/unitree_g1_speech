# G1 Web Interface — Access & Setup Guide

## One-Command Install

Open a terminal on the Jetson (SSH, desktop, or HDMI), then run:

```bash
cd /home/unitree/g1_web_interface
sudo bash install.sh
```

That's it. After this completes you will **never need a terminal again** — the server auto-starts on every boot.

---

## Accessing the Interface

After install, open a browser on any device connected to the robot's Wi-Fi:

| Method | URL | Notes |
|---|---|---|
| **mDNS name** *(preferred)* | `http://g1robot.local:8443` | Works on macOS, Linux, Android. No IP needed. |
| **Current wlan0 IP** | `http://192.168.1.x:8443` | Your current IP (may change on reboot if DHCP) |
| **Static IP** *(optional)* | `http://192.168.1.200:8443` | See "Static IP" section below |

> **Windows users:** mDNS `.local` requires installing [Bonjour Print Services](https://support.apple.com/kb/DL999) (free, from Apple) or using the IP address directly.

---

## What the Installer Does

| Step | Action |
|---|---|
| 1 | Installs Python dependencies from `requirements.txt` into the conda env |
| 2 | Sets hostname to `g1robot` → resolvable as `g1robot.local` on your Wi-Fi |
| 3 | Configures & restarts `avahi-daemon` for mDNS `.local` resolution |
| 4 | *(Optional)* Assigns a static IP to `wlan0` via NetworkManager |
| 5 | Copies `g1-web.service` to `/etc/systemd/system/` and enables it |
| 6 | Starts the service immediately |

---

## Managing the Service

```bash
# Check status
sudo systemctl status g1-web

# View live logs
sudo journalctl -u g1-web -f

# Restart after code changes
sudo systemctl restart g1-web

# Stop manually
sudo systemctl stop g1-web

# Disable auto-start
sudo systemctl disable g1-web
```

---

## Enable Static IP (Optional)

If you want the robot's IP to always be the same (e.g. `192.168.1.200`), edit `install.sh` **before** running it:

```bash
# Near the top of install.sh, change:
SET_STATIC_IP=false   →   SET_STATIC_IP=true
STATIC_IP="192.168.1.200"      # choose your preferred IP
STATIC_GATEWAY="192.168.1.1"   # your router/AP gateway
```

Then run `sudo bash install.sh` again. NetworkManager will persist the static IP across reboots.

If the server is already installed and you just want to change the IP:

```bash
# Find the wlan0 connection name
nmcli con show --active

# Modify it (replace "CONN_NAME" with the actual name shown above)
sudo nmcli con mod "CONN_NAME" \
  ipv4.method manual \
  ipv4.addresses "192.168.1.200/24" \
  ipv4.gateway "192.168.1.1"
sudo nmcli con up "CONN_NAME"
```

---

## Changing the Robot Interface (eth0 vs wlan0)

The service uses `eth0` by default for the **SDK** connection to the robot (the Unitree SDK communicates over the wired LAN port). The **web server** binds to all interfaces (`0.0.0.0`), so Wi-Fi access works regardless.

To change the SDK interface, edit the service file:

```bash
sudo systemctl edit g1-web
```

Add these lines in the editor:

```ini
[Service]
Environment="ROBOT_INTERFACE=eth0"
```

Then: `sudo systemctl restart g1-web`

---

## Uninstall

```bash
cd /home/unitree/g1_web_interface
sudo bash uninstall.sh
```

This removes the systemd service. The hostname and mDNS config are left intact.
