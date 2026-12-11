"""Download lane_drive recordings from the Raspberry Pi to runs/<name>/.

Usage: fetch_run.py [lane_run|lane_diag] [PID [PID [PID]]|all|every|last N] [--images | --frames A-B]
  no PID : the most recent recording with that prefix
  PID    : that recording; up to MAX_PIDS (5) PIDs in one call, one password prompt
  last N : the newest N (1..MAX_PIDS) recordings on the board
  all    : the newest RECENT (3) recordings on the board not yet downloaded to runs/
  every  : every recording on the board not yet downloaded to runs/
What is downloaded:
  (default)    trace.csv and state.json only (about 100 KB, a few seconds)
  --images     also every raw/view frame and the failure snapshot (the old behaviour;
               ~250 KB per PPM, often 100 MB+ per drive)
  --frames A-B also the raw/view frames A..B (frame numbers as in trace.csv), e.g. 180-220
Images go into the same runs/<name>/ folder, so a CSV-only download can be followed
later by --frames for the part worth looking at.
Converts PPM frames to PNG and writes view.mp4 (if ffmpeg is installed, --images only).
The failure snapshot (/tmp/lane_failure*, lane_history_*) is overwritten by
every drive, so it is attached only to the most recent recording.
"""
import collections
import csv
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent / "python_deps"))
import paramiko
from PIL import Image
from pi_host import pi_host

HOST = pi_host()
USER = "qnxuser"
ROOT = Path(__file__).resolve().parent.parent / "runs"
RECENT = 3  # recordings "all" looks at, newest first by CSV time on the board
MAX_PIDS = 5  # PIDs (or last N) accepted in one call
FAILURE_FILES = ["lane_last_good.ppm", "lane_failure.ppm", "lane_failure_state.json", "lane_trace.csv"]


class Unreadable(Exception):
    pass


def download(sftp, remote, local):
    # Download to a temporary name so a failed transfer never leaves an empty file.
    partial = local.with_name(local.name + ".part")
    try:
        sftp.get(remote, str(partial))
    except PermissionError:
        partial.unlink(missing_ok=True)
        raise Unreadable(remote)
    partial.replace(local)
    if local.suffix == ".ppm":
        Image.open(local).save(local.with_suffix(".png"))
        local.unlink()


def local_dir(stem, remote_size):
    """Folder for this recording on the PC.

    Process numbers restart after a board reboot, so an old folder of the same
    name may hold a different run. The trace size tells them apart: a folder whose
    trace.csv has the board CSV's size is this run (or a partial earlier copy is
    re-downloaded in place); otherwise <stem>_2, _3, ... is used. Old folders are
    never changed. Returns (folder, already_complete).
    """
    for n in range(1, 100):
        out = ROOT / (stem if n == 1 else f"{stem}_{n}")
        trace = out / "trace.csv"
        if not out.exists():
            return out, False
        if not trace.exists() or trace.stat().st_size == 0:
            return out, False
        if trace.stat().st_size == remote_size:
            return out, True
    raise SystemExit(f"Too many local folders named {stem}_N")


def fetch_one(sftp, entries, stem, attach_failure, images="none", frame_range=None):
    """images: "none" (CSV + state only), "all", or "range" (frames in frame_range)."""
    out, _ = local_dir(stem, entries[f"{stem}.csv"].st_size)
    out.mkdir(parents=True, exist_ok=True)
    frame_name = re.compile(rf"^{stem}_(\d+)_(raw|view)\.ppm$")

    def wanted(name):
        match = frame_name.match(name)
        if not match:
            return True  # trace CSV, state.json
        if images == "all":
            return True
        if images == "range":
            return frame_range[0] <= int(match.group(1)) <= frame_range[1]
        return False

    all_files = [n for n in entries if n.startswith(stem + "_") or n == f"{stem}.csv"]
    files = [n for n in all_files if wanted(n)]
    if any(frame_name.match(n) for n in files):
        (out / "raw").mkdir(exist_ok=True)
        (out / "view").mkdir(exist_ok=True)
    left_out = len(all_files) - len(files)
    print(f"\nDownloading {len(files)} files of {stem} to {out}"
          + (f" ({left_out} frame images left on the board)" if left_out else ""))
    if images == "range" and not any(frame_name.match(n) for n in files):
        print(f"  No frame images {frame_range[0]}-{frame_range[1]} on the board for {stem}.")
    unreadable = []
    for count, name in enumerate(sorted(files), 1):
        match = frame_name.match(name)
        if match:
            local = out / match.group(2) / f"{int(match.group(1)):06d}.ppm"
        else:
            local = out / "trace.csv" if name == f"{stem}.csv" else out / name[len(stem) + 1:]
        try:
            download(sftp, f"/tmp/{name}", local)
        except Unreadable:
            unreadable.append(name)
        if count % 50 == 0:
            print(f"  {count}/{len(files)}")
    if unreadable:
        print(f"\n{len(unreadable)} of {len(files)} files are not readable by {USER} "
              f"(created by root with mode 0600).")
        print(f"On the board, as root, run:  chmod 644 /tmp/{stem}*")
        print("Then run this download again.")
        if not (out / "trace.csv").exists():
            return

    failure = out / "failure"
    history = sorted(n for n in entries if re.match(r"^lane_history_\d+\.ppm$", n))
    present = [n for n in FAILURE_FILES if n in entries] + history
    if images != "all":
        present = []  # images only with --images (snapshot is ~17 PPMs)
    if attach_failure and present and entries[present[0]].st_mtime >= entries[f"{stem}.csv"].st_mtime:
        failure.mkdir(exist_ok=True)
        for name in present:
            try:
                download(sftp, f"/tmp/{name}", failure / name)
            except Unreadable:
                print(f"Not readable: /tmp/{name} (chmod 644 on the board)")

    views = sorted((out / "view").glob("*.png"))
    ffmpeg = shutil.which("ffmpeg")
    if views and ffmpeg and images == "all":
        listing = out / "view_list.txt"
        listing.write_text("".join(f"file 'view/{v.name}'\nduration 0.0667\n" for v in views), encoding="utf-8")
        subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0",
                        "-i", str(listing), "-vf", "scale=768:432:flags=neighbor",
                        "-pix_fmt", "yuv420p", str(out / "view.mp4")], check=False)

    with open(out / "trace.csv", newline="", encoding="utf-8", errors="replace") as handle:
        rows = list(csv.DictReader(handle))
    reasons = collections.Counter(r["reason"] for r in rows)
    print(f"Saved: {out}")
    print(f"CSV rows={len(rows)} view images={len(views)} failure snapshot={'yes' if failure.exists() else 'no'}")
    for reason, number in reasons.most_common():
        print(f"  {reason}: {number}")


def main():
    prefix = sys.argv[1] if len(sys.argv) > 1 else "lane_run"
    if prefix not in ("lane_run", "lane_diag"):
        raise SystemExit("prefix must be lane_run or lane_diag")
    args = sys.argv[2:]
    images, frame_range = "none", None
    if "--images" in args:
        args.remove("--images")
        images = "all"
    if "--frames" in args:
        at = args.index("--frames")
        spec = args[at + 1] if at + 1 < len(args) else ""
        match = re.fullmatch(r"(\d+)-(\d+)", spec)
        if not match or int(match.group(1)) > int(match.group(2)):
            raise SystemExit("--frames needs a range like 180-220")
        if images == "all":
            raise SystemExit("Use either --images or --frames, not both.")
        images, frame_range = "range", (int(match.group(1)), int(match.group(2)))
        del args[at:at + 2]
    unknown = [a for a in args if a.startswith("--")]
    if unknown:
        raise SystemExit(f"Unknown option(s): {unknown}. Options: --images, --frames A-B")
    wanted = args[0] if len(args) == 1 and args[0] in ("all", "every") else None
    last = None
    if len(args) == 2 and args[0] == "last":
        if not args[1].isdigit() or not 1 <= int(args[1]) <= MAX_PIDS:
            raise SystemExit(f"last N: N must be 1..{MAX_PIDS}")
        last = int(args[1])
    requested = [] if wanted or last else args
    if len(requested) > MAX_PIDS:
        raise SystemExit(f"At most {MAX_PIDS} PIDs per call (got {len(requested)}).")
    bad = [a for a in requested if not a.isdigit()]
    if bad:
        raise SystemExit(f"PIDs must be numbers, or use all / every alone: {bad}")
    password = os.environ.pop("QNX_PREVIEW_PASSWORD", None)
    if password is None:
        import getpass
        password = getpass.getpass(f"QNX {USER} password: ")

    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    print(f"Connecting to {HOST}")
    client.connect(HOST, username=USER, password=password,
                   allow_agent=False, look_for_keys=False, timeout=5)
    try:
        sftp = client.open_sftp()
        entries = {e.filename: e for e in sftp.listdir_attr("/tmp")}
        pattern = re.compile(rf"^{prefix}_(\d+)\.csv$")
        runs = sorted((entries[n].st_mtime, m.group(1)) for n in entries if (m := pattern.match(n)))
        if not runs:
            raise SystemExit(f"No /tmp/{prefix}_PID.csv on the board.")
        newest = runs[-1][1]
        if wanted in ("all", "every"):
            def complete(p):
                return local_dir(f"{prefix}_{p}", entries[f"{prefix}_{p}.csv"].st_size)[1]
            # "all" looks only at the RECENT newest recordings (by CSV time on the
            # board); older ones are left on the board. "every" checks them all.
            considered = runs if wanted == "every" else runs[-RECENT:]
            if len(considered) < len(runs):
                print(f"Only the newest {len(considered)} of {len(runs)} recordings on the board "
                      f"are considered (use 'every' for all).")
            pids = [p for _, p in considered if not complete(p)]
            skipped = len(considered) - len(pids)
            if skipped:
                print(f"Skipping {skipped} recording(s) already in {ROOT}")
            if not pids:
                print("Nothing new to download.")
        elif last:
            # The newest N recordings by CSV time on the board.
            pids = [p for _, p in runs[-last:]]
            print(f"Newest {len(pids)}: {pids}")
        elif requested:
            missing = [p for p in requested if f"{prefix}_{p}.csv" not in entries]
            if missing:
                raise SystemExit(f"Not on the board: {[f'/tmp/{prefix}_{p}.csv' for p in missing]}. "
                                 f"Available: {[p for _, p in runs]}")
            pids = list(dict.fromkeys(requested))
        else:
            pids = [newest]
        for pid in pids:
            fetch_one(sftp, entries, f"{prefix}_{pid}", attach_failure=pid == newest,
                      images=images, frame_range=frame_range)
        sftp.close()
    finally:
        client.close()


if __name__ == "__main__":
    main()
