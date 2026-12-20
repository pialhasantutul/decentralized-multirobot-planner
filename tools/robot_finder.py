"""
Find the robot on whatever WiFi the laptop is using (home router, any phone hotspot, or Robot-01).

Order: last known address (brain/robot_address.txt) -> robot hotspot 192.168.4.1 -> robot01.local
       -> scan every address of the laptop's own network(s) (x.x.x.1 - x.x.x.254) in parallel.
The address that answers is saved back to brain/robot_address.txt, so the next start is instant.
No extra packages needed.
"""
import json, os, socket, urllib.request
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
F_ADDR = os.path.join(ROOT, "brain", "robot_address.txt")


def is_robot(host, timeout=1.0):
    try:
        with urllib.request.urlopen(f"http://{host}/api/state", timeout=timeout) as r:
            return "fw" in json.loads(r.read().decode("utf-8", "replace"))
    except Exception:
        return False


def laptop_ips():
    ips = set()
    try:
        ips.update(socket.gethostbyname_ex(socket.gethostname())[2])
    except Exception:
        pass
    try:  # the address used for the internet (no packet is really sent)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.connect(("8.8.8.8", 80)); ips.add(s.getsockname()[0]); s.close()
    except Exception:
        pass
    return [ip for ip in ips if not ip.startswith(("127.", "169.254."))]


def saved_address():
    try:
        return open(F_ADDR, encoding="utf-8").readline().strip() or None
    except Exception:
        return None


def save_address(host):
    os.makedirs(os.path.dirname(F_ADDR), exist_ok=True)
    with open(F_ADDR, "w", encoding="utf-8") as f:
        f.write(host + "\n")


def scan(verbose=True):
    hosts = []
    for ip in laptop_ips():
        base = ip.rsplit(".", 1)[0]
        hosts += [f"{base}.{i}" for i in range(1, 255) if f"{base}.{i}" != ip]
    if verbose:
        print("searching for the robot on", ", ".join(sorted({h.rsplit('.', 1)[0] + '.x' for h in hosts})) or "no network", "...")
    with ThreadPoolExecutor(64) as ex:
        for host, ok in zip(hosts, ex.map(lambda h: is_robot(h, 0.8), hosts)):
            if ok:
                return host
    return None


def find_robot(verbose=True):
    for h in [saved_address(), "192.168.4.1", "robot01.local"]:
        if h and is_robot(h, 1.5):
            try:   # save the number, not the name: on Windows every robot01.local lookup can take seconds
                h = socket.gethostbyname(h)
            except Exception:
                pass
            save_address(h); return h
    h = scan(verbose)
    if h:
        save_address(h)
    return h


if __name__ == "__main__":
    h = find_robot()
    print("robot found at", h if h else "- not found (is it on, and on the same WiFi as this laptop?)")
