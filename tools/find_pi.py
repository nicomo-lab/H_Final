"""Find the Raspberry Pi on the networks this PC is connected to (e.g. a phone hotspot).

Usage: find_pi.py [IP]
  no IP : scan every IPv4 network of this PC (prefix /24 or smaller) for SSH (port 22)
  IP    : check only that address

A device counts as the Pi only if its SSH host key equals the key already saved in
~/.ssh/known_hosts for the LAN address (192.168.137.2), so another phone or laptop on
the hotspot is never mistaken for the Pi. On a match the address is written to
tools/pi_host.txt (read by fetch_run.py and camera_viewer.py) and added to
known_hosts with the same key.
"""
import ipaddress
import json
import socket
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent / "python_deps"))
import paramiko
from pi_host import HOST_FILE, LAN_HOST

KNOWN_HOSTS = Path.home() / ".ssh" / "known_hosts"
QCONN_PORT = 8000  # the QNX IDE talks to the board through qconn on this port


def networks():
    """(adapter name, network, own address) for each usable IPv4 network, wireless first."""
    # Adapter names can be Korean ("이더넷 5"); make PowerShell print UTF-8 whatever the console code page.
    script = ("[Console]::OutputEncoding = [Text.Encoding]::UTF8; "
              "Get-NetAdapter | Where-Object Status -eq Up | ForEach-Object { $a = $_; "
              "Get-NetIPAddress -InterfaceIndex $a.ifIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue | "
              "ForEach-Object { [pscustomobject]@{Name=$a.Name; Media=[string]$a.PhysicalMediaType; "
              "Ip=$_.IPAddress; Prefix=$_.PrefixLength} } } | ConvertTo-Json")
    out = subprocess.run(["powershell", "-NoProfile", "-Command", script],
                         capture_output=True, text=True, encoding="utf-8", check=True).stdout
    rows = json.loads(out) if out.strip() else []
    if isinstance(rows, dict):
        rows = [rows]
    found = []
    for row in rows:
        addr = ipaddress.ip_address(row["Ip"])
        if addr.is_loopback or addr.is_link_local or row["Prefix"] < 24:
            continue
        net = ipaddress.ip_network(f"{row['Ip']}/{row['Prefix']}", strict=False)
        wireless = "802.11" in row["Media"]
        found.append((not wireless, row["Name"], net, row["Ip"]))
    return [(name, net, ip) for _, name, net, ip in sorted(found, key=lambda f: f[0])]


def port_open(host, port, timeout=0.6):
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def host_key(host):
    sock = socket.create_connection((host, 22), timeout=3)
    transport = paramiko.Transport(sock)
    try:
        transport.start_client(timeout=5)
        return transport.get_remote_server_key()
    finally:
        transport.close()


def is_pi(host, known):
    try:
        key = host_key(host)
    except Exception:
        return False
    saved = known.get(key.get_name())
    return saved is not None and saved.get_base64() == key.get_base64()


def remember(host, known):
    """Put the Pi's keys in known_hosts under the new address (replacing old lines for it)."""
    lines = KNOWN_HOSTS.read_text(encoding="utf-8").splitlines()
    kept = [line for line in lines if line.split(" ", 1)[0] != host]
    added = [f"{host} {name} {key.get_base64()}" for name, key in known.items()]
    if kept + added != lines:
        KNOWN_HOSTS.write_text("\n".join(kept + added) + "\n", encoding="utf-8")


def main():
    if not KNOWN_HOSTS.exists():
        raise SystemExit(f"{KNOWN_HOSTS} not found. Connect once over the LAN cable first.")
    entry = paramiko.HostKeys(str(KNOWN_HOSTS)).lookup(LAN_HOST)
    if not entry:
        raise SystemExit(f"No key for {LAN_HOST} in {KNOWN_HOSTS}. Connect once over the LAN cable first.")
    known = {name: entry[name] for name in entry.keys()}

    if len(sys.argv) > 1:
        candidates = [sys.argv[1]]
    else:
        nets = networks()
        if not nets:
            raise SystemExit("This PC has no IPv4 network to scan. Join the hotspot first.")
        candidates = []
        for name, net, own in nets:
            print(f"Scanning {net} ({name}, this PC = {own})")
            hosts = [str(h) for h in net.hosts() if str(h) != own]
            with ThreadPoolExecutor(64) as pool:
                candidates += [h for h, ok in zip(hosts, pool.map(lambda h: port_open(h, 22), hosts)) if ok]

    pis = [h for h in candidates if is_pi(h, known)]
    others = [h for h in candidates if h not in pis]
    if others:
        print(f"SSH on other devices (not the Pi): {others}")
    if not pis:
        print("Raspberry Pi not found.")
        print("Check: Pi and PC on the same hotspot, Pi joined Wi-Fi (ifconfig bcm0 on the Pi).")
        raise SystemExit(1)

    host = pis[0]
    if len(pis) > 1:
        print(f"Pi found at several addresses {pis}; using {host} (pass an IP to choose).")
    remember(host, known)
    HOST_FILE.write_text(host + "\n", encoding="utf-8")
    print(f"\nRaspberry Pi: {host}")
    print(f"Saved to {HOST_FILE} (Fetch Lane Run / Camera Preview use it).")
    qconn = "open" if port_open(host, QCONN_PORT, 2) else "NOT open"
    print(f"qconn port {QCONN_PORT}: {qconn} (QNX IDE target address must be set to {host}).")


if __name__ == "__main__":
    main()
