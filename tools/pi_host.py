"""Address of the Raspberry Pi for the PC tools.

Order: the RASPBOT_PI_HOST environment variable, then tools/pi_host.txt (written
by find_pi.py, not tracked in git because each PC and network differs), then the
LAN cable address. Not QNX_HOST: the QNX SDK (qnxsdp-env.bat, Momentics) sets
QNX_HOST to its own host-tools folder.
"""
import os
from pathlib import Path

LAN_HOST = "192.168.137.2"
HOST_FILE = Path(__file__).with_name("pi_host.txt")


def pi_host():
    host = os.environ.get("RASPBOT_PI_HOST", "").strip()
    if host:
        return host
    if HOST_FILE.exists():
        host = HOST_FILE.read_text(encoding="utf-8").strip()
        if host:
            return host
    return LAN_HOST
