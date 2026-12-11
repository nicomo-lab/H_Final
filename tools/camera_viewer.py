import os
import queue
import sys
import threading
import time
import tkinter as tk
from pathlib import Path

# Bundled paramiko/Pillow (built for Python 3.12) must be on the path before either import.
sys.path.insert(0, str(Path(__file__).parent / "python_deps"))
from PIL import Image, ImageDraw, ImageTk
import paramiko
from pi_host import pi_host

HOST = pi_host()

if "QNX_PREVIEW_PASSWORD" not in os.environ:
    import getpass
    os.environ["QNX_PREVIEW_PASSWORD"] = getpass.getpass("QNX qnxuser password: ")
root = tk.Tk()
root.title("QNX Lane Preview v14 - unit 4")
status = tk.StringVar(value=f"Connecting to Raspberry Pi at {HOST}...")
tk.Label(root, textvariable=status).pack()
label = tk.Label(root)
label.pack()
frames = queue.Queue(maxsize=1)
messages = queue.Queue()
done = threading.Event()
client = paramiko.SSHClient()
client.load_system_host_keys()
client.set_missing_host_key_policy(paramiko.RejectPolicy())

def exact(stream, count):
    result = bytearray()
    while len(result) < count:
        part = stream.read(count - len(result))
        if not part:
            raise EOFError("Camera stream ended.")
        result.extend(part)
    return bytes(result)

route = os.environ.get("LANE_ROUTE", "outer")
if route != "outer":
    raise ValueError("Only yellow-left, white-right lane is supported")

def receive():
    pid = None
    try:
        client.connect(HOST, username="qnxuser",
                       password=os.environ.pop("QNX_PREVIEW_PASSWORD"),
                       allow_agent=False, look_for_keys=False, timeout=5)
        sftp = client.open_sftp()
        sftp.put(str(Path(__file__).parent / "../build/aarch64le/camera_lane_preview"), "/tmp/camera_lane_preview")
        sftp.chmod("/tmp/camera_lane_preview", 0o755)
        sftp.close()
        _, output, errors = client.exec_command(f"LANE_ROUTE={route} /tmp/camera_lane_preview 4", timeout=5)
        header = output.readline().strip()
        if not header.startswith("PID "):
            raise RuntimeError(errors.read().decode(errors="replace") or header)
        pid = int(header.split()[1])
        messages.put("Gray=candidates | Yellow/Green=accepted yellow/white | Red=target | Yellow first")
        while not done.is_set():
            if output.readline().strip() != "P6":
                raise EOFError("Camera stream ended. Reopen preview if five minutes elapsed.")
            width, height = map(int, output.readline().split())
            if output.readline().strip() != "255" or width != 384 or height != 216:
                raise ValueError("Unexpected camera frame.")
            image = Image.frombytes("RGB", (width, height), exact(output, width * height * 3))
            # Keep one recent frame so the display does not build a backlog.
            if frames.full():
                frames.get_nowait()
            frames.put_nowait(image)
    except Exception as error:
        messages.put(str(error))
    finally:
        if pid:
            try:
                client.exec_command("kill -TERM " + str(pid), timeout=2)
            except Exception:
                pass
        client.close()

def update():
    while not messages.empty():
        status.set(messages.get_nowait())
    if not frames.empty():
        image = frames.get_nowait().resize((768, 432)).convert("RGB")
        photo = ImageTk.PhotoImage(image)
        label.configure(image=photo)
        label.image = photo
    root.after(50, update)

def close():
    done.set()
    client.close()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", close)
threading.Thread(target=receive, daemon=True).start()
update()
root.mainloop()
