"""
Robot brain bridge  (runs on the laptop, no extra packages needed)

Connects the laptop to the robot over WiFi and keeps files that Claude (the "brain") can read and write:

  brain/live_state.json   latest robot state + diagnosis + learning   (rewritten every 0.5 s)
  brain/robot_log.txt     every line the robot prints (Serial monitor over WiFi), kept forever
  brain/runs/<time>.csv   telemetry of each run (one row every 0.5 s while the robot is moving)
  brain/commands.txt      write robot commands here, one per line (e.g. "mission", "set obst 300")
                          -> the bridge sends each new line to the robot and logs the answer

Start:  python tools/robot_bridge.py            (or VS Code: Terminal > Run Task > Robot brain bridge)
Robot address: found automatically on any WiFi or phone hotspot (saved in brain/robot_address.txt)
"""
import json, os, sys, time, csv, urllib.request, urllib.parse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_finder import find_robot   # finds the robot on any WiFi / phone hotspot
from datetime import datetime

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRAIN = os.path.join(ROOT, "brain")
RUNS = os.path.join(BRAIN, "runs")
os.makedirs(RUNS, exist_ok=True)
F_STATE, F_LOG = os.path.join(BRAIN, "live_state.json"), os.path.join(BRAIN, "robot_log.txt")
F_CMD, F_ADDR = os.path.join(BRAIN, "commands.txt"), os.path.join(BRAIN, "robot_address.txt")
F_CMD_DONE = os.path.join(BRAIN, "commands_done.txt")

def get(host, path, timeout=3.0):
    with urllib.request.urlopen(f"http://{host}{path}", timeout=timeout) as r:
        return r.read().decode("utf-8", "replace")

def write_atomic(path, text):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f: f.write(text)
    os.replace(tmp, path)

def main():
    host, log_next, cmd_done, run_file, run_writer, last_diag, last_learn = None, 0, 0, None, None, [], {}
    fails, t_log = 0, 0
    if not os.path.exists(F_CMD): open(F_CMD, "w").close()
    cmd_done = len(open(F_CMD, encoding="utf-8").read().splitlines())   # ignore old commands
    print("Robot brain bridge started. Files in:", BRAIN)
    t_diag = 0
    while True:
        try:
            if host is None:
                host = find_robot()
                if host is None:
                    print(datetime.now().strftime("%H:%M:%S"), "robot not found - is it on, and on the same WiFi/hotspot as this laptop? (trying again)"); time.sleep(2); continue
                print("connected to robot at", host)
                with open(F_LOG, "a", encoding="utf-8") as f: f.write(f"\n===== bridge connected {datetime.now()} to {host} =====\n")
            st = json.loads(get(host, "/api/state"))
            fails = 0
            j = {"next": log_next, "lines": []}
            if time.time() - t_log > 1.0:                  # log once a second is enough (less load on the robot)
                t_log = time.time(); j = json.loads(get(host, f"/api/log?since={log_next}"))
            if j["next"] < log_next:                       # robot rebooted
                with open(F_LOG, "a", encoding="utf-8") as f: f.write(f"===== robot restarted (reset reason: {st.get('reset')}) =====\n")
            log_next = j["next"]
            if j["lines"]:
                with open(F_LOG, "a", encoding="utf-8") as f: f.write("\n".join(j["lines"]) + "\n")
                for l in j["lines"]: print("ROBOT", l)
            if time.time() - t_diag > 4:
                t_diag = time.time()
                last_diag = json.loads(get(host, "/api/diag"))
                try: last_learn = json.loads(get(host, "/api/learn"))
                except Exception: last_learn = {}
            moving = st["mode"] not in ("IDLE", "STOPPED")
            if moving and run_writer is None:
                name = datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + st["mode"].replace(" ", "_") + ".csv"
                run_file = open(os.path.join(RUNS, name), "w", newline="", encoding="utf-8")
                run_writer = csv.writer(run_file)
                run_writer.writerow(["time", "mode", "sub", "x", "y", "head", "dist", "dL", "dF", "dR", "vL", "vR", "tL", "tR", "pwmL", "pwmR", "bump", "obst", "avoided", "coll", "stall"])
            if run_writer is not None:
                run_writer.writerow([st["t"], st["mode"], st["sub"], st["x"], st["y"], st["head"], st["dist"], st["dL"], st["dF"], st["dR"], st["vL"], st["vR"],
                                     st["tL"], st["tR"], st["pwmL"], st["pwmR"], st["bump"], st["obst"], st["avoided"], st["coll"], st["stall"]])
                run_file.flush()
                if not moving: run_file.close(); run_file = run_writer = None
            write_atomic(F_STATE, json.dumps({"host": host, "updated": datetime.now().isoformat(timespec="seconds"),
                                              "state": st, "diagnosis": last_diag, "learning": last_learn}, indent=1))
            lines = open(F_CMD, encoding="utf-8").read().splitlines()
            if len(lines) < cmd_done: cmd_done = 0
            for line in lines[cmd_done:]:
                line = line.strip()
                if line and not line.startswith("#"):
                    ans = get(host, "/api/cli?c=" + urllib.parse.quote(line), 5)
                    print("CMD", line, "->", ans)
                    with open(F_CMD_DONE, "a", encoding="utf-8") as f: f.write(f"{datetime.now().strftime('%H:%M:%S')}  {line}  ->  {ans}\n")
            cmd_done = len(lines)
            time.sleep(0.5)
        except KeyboardInterrupt:
            break
        except Exception as e:
            fails += 1
            if fails < 4:                                  # one slow reply on a phone hotspot is normal - just retry
                time.sleep(0.5); continue
            print(datetime.now().strftime("%H:%M:%S"), "lost robot:", e)
            host = None; fails = 0; time.sleep(2)

if __name__ == "__main__":
    main()
