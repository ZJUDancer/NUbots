"""Run the native RCSS role once per player from the dedicated build tree."""

import argparse
import os
import re
import signal
import subprocess
import tempfile
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=60000)
    parser.add_argument("--vision", choices=("see", "rgb"), default="rgb")
    parser.add_argument("--players", type=int, choices=(3, 5), default=3)
    parser.add_argument("--only-team", choices=("a", "b"))
    parser.add_argument("--team-a", default="NUBlue")
    parser.add_argument("--team-b", default="NURed")
    parser.add_argument("--team-id-a", type=int, default=41)
    parser.add_argument("--team-id-b", type=int, default=42)
    args = parser.parse_args()
    if args.team_a == args.team_b or args.team_id_a == args.team_id_b:
        parser.error("teams need distinct names and IDs")
    if not all(re.fullmatch(r"[A-Za-z0-9_]+", name) for name in (args.team_a, args.team_b)):
        parser.error("team names must use letters, digits or underscores")
    if not all(1 <= i <= 255 for i in (args.team_id_a, args.team_id_b)) or not 1 <= args.port <= 65535:
        parser.error("expected team IDs in 1..255 and port in 1..65535")

    os.chdir(Path(__file__).resolve().parents[1] / "build-rcss")
    if not Path("bin/rcss").is_file():
        parser.error("run simulation/build_sim.sh first")
    logs = Path(tempfile.mkdtemp(prefix="match-", dir="."))
    print(f"Logs in build-rcss/{logs}")
    processes = {}
    pending = set()
    offsets = {}
    first = True

    def check_players():
        for log, process in processes.items():
            if process.poll() is not None:
                raise SystemExit(f"{log.stem} exited, check build-rcss/{log}")
            with log.open(errors="replace") as stream:
                stream.seek(offsets.get(log, 0))
                text = stream.read()
                offsets[log] = stream.tell()
            if args.vision == "rgb" and ("Failed to load YOLO" in text or "inference failed" in text):
                raise SystemExit(f"TensorRT inference unavailable, check build-rcss/{log}")
            if log in pending and "Placement complete" in text:
                pending.remove(log)
                print(next(line for line in text.splitlines() if "Placement complete" in line))

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        for side, name, team_id in (("a", args.team_a, args.team_id_a), ("b", args.team_b, args.team_id_b)):
            if args.only_team and side != args.only_team:
                continue
            for player in range(1, args.players + 1):
                log = logs / f"{name}-{player}.log"
                command = [
                    "bin/rcss", "--host", args.host, "--port", str(args.port), "--vision", args.vision,
                    "--team", name, "--team_id", str(team_id), "--player_id", str(player),
                ]
                with log.open("w") as output:
                    processes[log] = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT)
                pending.add(log)
                # Only the first player builds a cold TensorRT engine in the shared cache.
                if first and args.vision == "rgb":
                    print("Waiting for the first GPU player to initialise TensorRT...")
                    while pending:
                        time.sleep(0.1)
                        check_players()
                first = False
            # The first team registered becomes home. Wait before starting the other team.
            while pending:
                time.sleep(0.1)
                check_players()
        print("All requested players placed. Check sides before kickoff (K left, J right).")
        while True:
            time.sleep(0.5)
            check_players()
    except KeyboardInterrupt:
        pass
    finally:
        for process in processes.values():
            process.terminate()
        for process in processes.values():
            process.wait()


if __name__ == "__main__":
    main()
