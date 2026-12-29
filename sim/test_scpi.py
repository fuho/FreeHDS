"""Exercise the real SCPI parser through a pipe or the SDL event loop."""
from io import BytesIO
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading


def decode(exe, preset, protocol, expected):
    commands = [
        "*IDN?", "CHAN1:PROB 1", "CHAN1:SCAL 1", "CHAN2:DISP 1", "CHAN2:PROB 1",
        "CHAN2:SCAL 1", "TIM:SCAL 0.0002", "TRIG:EDGE:LEV 1.5", "DEC:UART:BAUD 115200",
        f"DEC:PROT {protocol}", "SING", "TRIG:STAT?", "DEC:RES?", "DEC:DATA?",
    ]
    run = subprocess.run([exe, "--scpi-stdio", "--preset", str(preset)], check=True,
                         input=("\n".join(commands) + "\n").encode(), stdout=subprocess.PIPE,
                         timeout=20)
    pipe = BytesIO(run.stdout.split(b"SCPI ready\n", 1)[1])
    replies = []
    for command in commands:
        size = int(pipe.readline())
        reply = pipe.read(size)
        if len(reply) != size or (not command.endswith("?") and size):
            raise ValueError(f"{command}: unexpected reply {reply!r}")
        replies.append(reply)
    if pipe.read() or not replies[0].startswith(b"FreeHDS,HDS272S,SIM"):
        raise ValueError("unexpected simulator identity or extra data")
    status, summary, block = replies[-3:]
    if status != b"STOP\n" or not summary.startswith(f"OK,{protocol},".encode()):
        raise ValueError((status, summary))
    # A definite-length block can itself contain many lines.
    start = 2 + int(block[1:2])
    if block[:1] != b"#" or not block.endswith(b"\n") or int(block[2:start]) != len(block) - start - 1:
        raise ValueError("invalid SCPI block framing")
    labels = [r.split(",")[-1] for r in block[start:-1].decode().splitlines()]
    if labels[:len(expected)] != expected:
        raise ValueError(labels)
    print(protocol, "decoded", *expected)


def loopback(exe):
    env = dict(os.environ, SDL_VIDEO_DRIVER="dummy", SDL_RENDER_DRIVER="software")
    # Ask the OS for a free port, so this never talks to a pre-existing server.
    with subprocess.Popen([exe, "--port", "0"], env=env, stdout=subprocess.PIPE) as process:
        timer = threading.Timer(20, process.kill)
        timer.start()
        try:
            for line in process.stdout:
                if line.startswith(b"sim: SCPI listening on 127.0.0.1:"):
                    port = int(line.rsplit(b":", 1)[1])
                    break
            else:
                raise RuntimeError("no loopback listener")
            for _ in range(2):
                with socket.create_connection(("127.0.0.1", port), timeout=5) as conn:
                    conn.sendall(b"*ID")
                    conn.sendall(b"N?\r\n*IDN?\n")
                    with conn.makefile("rb") as stream:
                        for _ in range(2):
                            if not stream.readline().startswith(b"FreeHDS,HDS272S,SIM"):
                                raise ValueError("unexpected SCPI reply")
            print("SDL event loop, SCPI queries and reconnect passed")
        finally:
            timer.cancel()
            process.kill()


if __name__ == "__main__":
    binary = str(Path(sys.argv[1]).resolve())
    if "--tcp" in sys.argv:
        loopback(binary)
    else:
        decode(binary, 1, "UART", ["46", "72", "65", "65"])
        decode(binary, 2, "I2C", ["S50W+", "DE+", "AD-P"])
