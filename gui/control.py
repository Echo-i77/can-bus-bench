"""Send a single command to a running --local-control GUI on macOS or Linux."""
import argparse
import json
from pathlib import Path
import socket

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("pid", type=int, help="GUI process ID from the local control path")
parser.add_argument("command", choices=("status", "load", "apply"))
parser.add_argument("profile", nargs="?")
args = parser.parse_args()
if (args.command == "load") != bool(args.profile):
    parser.error("only load takes a profile name")
line = args.command
if args.profile:
    if not all(c.isascii() and (c.isalnum() or c in "-_") for c in args.profile):
        parser.error("invalid profile name")
    line += " " + args.profile
path = Path.home() / f".can-bus-{args.pid}" / "control.sock"
with socket.socket(socket.AF_UNIX) as client:
    client.settimeout(3)
    client.connect(str(path))
    client.sendall((line + "\n").encode())
    with client.makefile() as stream:
        result = json.loads(stream.readline())
print(json.dumps(result, indent=2))
if "error" in result:
    raise SystemExit(1)
