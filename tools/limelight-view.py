#!/usr/bin/env python3
"""Shows the Limelight's live video on this computer: `make limelight`, then
open http://127.0.0.1:5800.

The Limelight sits on the Control Hub's own USB network (172.29.0.1), which
devices on the hub's Wi-Fi can't reach. This fetches the video through adb
instead, so it works over USB or Wi-Fi adb, with or without an op-mode running.
"""
import http.server
import subprocess
import sys

LIMELIGHT = "172.29.0.1:5800"
PORT = 5800


def control_hub():
    """The Control Hub's adb serial, so a connected Driver Hub is never picked."""
    out = subprocess.run(["adb", "devices", "-l"], capture_output=True, text=True).stdout
    hubs = [line.split()[0] for line in out.splitlines()[1:] if " device " in line and "Control_Hub" in line]
    if not hubs:
        sys.exit("no Control Hub on adb: run `make connect` first")
    return hubs[0]


SERIAL = control_hub()


class Video(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        # The hub asks the Limelight for the stream and adb carries the reply,
        # headers included, straight back to the browser.
        host, port = LIMELIGHT.split(":")
        fetch = f"(printf 'GET / HTTP/1.0\\r\\n\\r\\n'; sleep 86400) | toybox nc {host} {port}"
        stream = subprocess.Popen(["adb", "-s", SERIAL, "exec-out", fetch], stdout=subprocess.PIPE)
        try:
            while data := stream.stdout.read1(65536):
                self.wfile.write(data)
        except OSError:
            pass
        finally:
            stream.kill()

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    print(f"Limelight video: http://127.0.0.1:{PORT}  (Ctrl-C to stop)", flush=True)
    try:
        http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Video).serve_forever()
    except KeyboardInterrupt:
        pass
