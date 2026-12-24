"""Smoke test the built native role against a fresh, headless Middle match."""

import argparse
import re
import socket
import subprocess
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def stop(process):
    process.terminate()
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--players", type=int, choices=(3, 5), default=3)
    parser.add_argument("--vision", choices=("see", "rgb"), default="see")
    parser.add_argument("--timeout", type=int, default=600, help="wall seconds")
    args = parser.parse_args()
    common = ["--players", str(args.players), "--vision", args.vision]
    with socket.socket() as agent, socket.socket() as monitor:
        agent.bind(("127.0.0.1", 0))
        monitor.bind(("127.0.0.1", 0))
        aport, mport = str(agent.getsockname()[1]), str(monitor.getsockname()[1])

    logs = Path(tempfile.mkdtemp(prefix="check-", dir=ROOT / "build-rcss"))
    print(f"Server and launcher logs in {logs}", flush=True)
    deadline = time.monotonic() + args.timeout
    with ExitStack() as stack:
        running = []

        def start(name, *params):
            log = logs / f"{name}.log"
            stream = stack.enter_context(log.open("w"))
            proc = subprocess.Popen([f"simulation/start_sim_{name}.sh", *common, *params],
                                    cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
            stack.callback(stop, proc)
            running.append(proc)
            return log

        def wait_for(condition, description):
            while not condition():
                if time.monotonic() > deadline or any(p.poll() is not None for p in running):
                    raise SystemExit(f"Failed waiting for {description}, see {logs}")
                time.sleep(0.25)

        server = start("server", "--no-render", "--aport", aport, "--mport", mport)
        wait_for(lambda: "Listening for monitor" in server.read_text(), "server")
        launcher = start("game", "--port", aport, "--team-id-a", "181", "--team-id-b", "182")
        wait_for(lambda: "All requested players placed" in launcher.read_text(), "placement")
        directory = ROOT / launcher.read_text().split("Logs in ")[1].splitlines()[0]
        print(f"Player logs in {directory}", flush=True)
        players = sorted(directory.glob("*.log"))
        if len(players) != 2 * args.players:
            raise SystemExit("incomplete roster")
        subprocess.run(["simulation/start_sim_server.sh", "--mport", mport, "--kickoff", "left"], cwd=ROOT, check=True)
        wait_for(lambda: all(" PLAYING t " in p.read_text() for p in players), "Playing")

        check_players(players, args.vision)


def check_players(players, vision):
    for player in players:
        text = player.read_text()
        phases = re.findall(r"Match \w+ \d+ (\w+) t ", text)
        cycles = re.findall(r"Cycles (\d+) visual (\d+) motors (\d+) xyz", text)
        if phases[:4] != ["INITIAL", "READY", "SET", "PLAYING"] or not cycles or "RCSSServerMJ:" in text:
            raise SystemExit(f"{player}: missing native cycles or bad state sequence {phases}")
        if vision == "rgb" and (
            not re.search(r"Loading YOLO model .* on +gpu", text)
            or "Model loaded successfully" not in text
            or "inference failed" in text
        ):
            raise SystemExit(f"{player}: missing GPU detector or failed inference")
        # Position is diagnostic only. Check that Ready took the robot off the sideline.
        ready = text.split(" READY t ", 1)[1].split(" SET t ", 1)[0]
        if not any(abs(float(y)) < 4.0 for y in re.findall(r"xyz \S+ (\S+) ", ready)):
            raise SystemExit(f"{player}: no movement onto the field during Ready")
        if "Initialised field pose" not in text:
            raise SystemExit(f"{player}: no native field localisation")
        count, visual, commands = map(int, cycles[-1])
        if not 0 < visual < count or not 0 < commands <= count:
            raise SystemExit(f"{player}: bad counters {cycles[-1]}")
        print(player.stem, phases[:4], cycles[-1], "field:", "Initialised field pose" in text,
              "ball:", "First localised ball" in text)
    if not any("First localised ball" in p.read_text() for p in players):
        raise SystemExit("no native ball localisation")


if __name__ == "__main__":
    main()
