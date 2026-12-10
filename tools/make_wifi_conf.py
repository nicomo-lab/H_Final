"""Write wpa_supplicant.conf for the Raspberry Pi (QNX quickstart image) to the SD card.

Usage: make_wifi_conf.py [DRIVE]    e.g. make_wifi_conf.py E:   (asks when omitted)
  DRIVE is the SD card's boot partition (the FAT drive holding config.txt and qnx_sdp.ifs).

At boot the image copies /boot/wpa_supplicant.conf over its Wi-Fi settings when the
file on the boot partition is newer, so the Pi joins the hotspot on the next boot.
The file holds the hotspot password: it is written only to the SD card, never to the
project folder. Lines end in LF and a non-ASCII hotspot name (e.g. Korean, or the
curly apostrophe in "Name's iPhone") is written in hex so wpa_supplicant reads it exactly.
"""
import getpass
import sys
from pathlib import Path

HEADER = """ctrl_interface=/var/run/wpa_supplicant
eapol_version=1
ap_scan=1
fast_reauth=1
"""


def ssid_field(ssid):
    if ssid.isascii() and '"' not in ssid:
        return f'"{ssid}"'
    return ssid.encode("utf-8").hex()


def main():
    drive = sys.argv[1] if len(sys.argv) > 1 else input("SD card boot drive (e.g. E:): ").strip()
    if not drive:
        raise SystemExit(__doc__)
    boot = Path(drive + ("\\" if drive.endswith(":") else ""))
    if not (boot / "config.txt").exists():
        raise SystemExit(f"{boot} has no config.txt: not the Pi's boot partition.")

    ssid = input("Hotspot name (SSID, exactly as the phone shows it): ").strip()
    if not ssid or len(ssid.encode("utf-8")) > 32:
        raise SystemExit("SSID must be 1-32 bytes.")
    password = getpass.getpass("Hotspot password (not shown): ")
    if not 8 <= len(password) <= 63 or not password.isascii() or '"' in password:
        raise SystemExit('Password must be 8-63 ASCII characters without ".')

    text = HEADER + f"""
network={{
    ssid={ssid_field(ssid)}
    key_mgmt=WPA-PSK
    psk="{password}"
}}
"""
    out = boot / "wpa_supplicant.conf"
    out.write_bytes(text.encode("utf-8"))
    print(f"Written: {out}")
    print("Eject the SD card safely, put it in the Pi and power it on.")


if __name__ == "__main__":
    main()
