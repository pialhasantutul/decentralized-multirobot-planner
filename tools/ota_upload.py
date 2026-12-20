"""
Upload firmware to the robot over WiFi, wherever it is (home WiFi, any phone hotspot, or Robot-01).
Used by PlatformIO env "ota":  python tools/ota_upload.py <firmware.bin>
"""
import os, sys, uuid, urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_finder import find_robot


def main():
    fw = sys.argv[1]
    host = find_robot()
    if not host:
        sys.exit("Robot not found. Turn it on and put the laptop on the same WiFi (or on Robot-01).")
    data = open(fw, "rb").read()
    b = uuid.uuid4().hex
    body = (f"--{b}\r\nContent-Disposition: form-data; name=\"firmware\"; filename=\"firmware.bin\"\r\n"
            f"Content-Type: application/octet-stream\r\n\r\n").encode() + data + f"\r\n--{b}--\r\n".encode()
    print(f"uploading {len(data) // 1024} KB to http://{host} ... (about 1 minute, do not switch the robot off)")
    req = urllib.request.Request(f"http://{host}/update-robot1234", data=body, method="POST",
                                 headers={"Content-Type": f"multipart/form-data; boundary={b}"})
    with urllib.request.urlopen(req, timeout=240) as r:
        print(r.status, r.read().decode("utf-8", "replace")[:200])
    print("done - the robot restarts with the new firmware")


if __name__ == "__main__":
    main()
