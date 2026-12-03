import math
import socket

from networking.protocol import decode, MINE, DONE


class NetworkingServer:
    """Primary drone: receives mine detections from the secondary drone as they arrive.

    The secondary drone sees the same mine in many frames, so detections
    within merge_radius meters of a known mine are averaged into it instead
    of being added as a new mine.

    on_new_mine(x, y, conf) is called once per newly found mine (not for
    repeats), so other code can react while the secondary is still flying.
    run() returns the final list of merged mines.

    host: "localhost" for testing on one machine, "0.0.0.0" to accept the
    secondary drone over the network.
    """

    def __init__(self, host="localhost", port=8000, merge_radius=0.4, on_new_mine=None):
        self.host = host
        self.port = port
        self.merge_radius = merge_radius
        self.on_new_mine = on_new_mine
        self.mines = []               # dicts: x, y, conf, count

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.listen()

        try:
            finished = False
            while not finished:
                print(f"[primary] waiting for secondary drone on {self.host}:{self.port}...", flush=True)
                conn, address = sock.accept()
                print(f"[primary] secondary drone connected from {address[0]}", flush=True)
                with conn, conn.makefile("r", encoding="utf-8") as reader:
                    finished = self._receive(reader)
                if not finished:
                    print("[primary] secondary disconnected without finishing; waiting for it to reconnect", flush=True)
        finally:
            sock.close()

        print(f"[primary] done: {len(self.mines)} mine(s)", flush=True)
        for m in self.mines:
            print(f"  ({m['x']:.2f}, {m['y']:.2f})  conf={m['conf']:.2f}  seen {m['count']}x", flush=True)
        return self.mines

    def _receive(self, reader):
        """Read messages until the secondary says it's done (True) or disconnects (False)."""
        for line in reader:
            try:
                msg = decode(line)
            except ValueError as e:
                print(f"[primary] bad message skipped: {e}", flush=True)
                continue
            if msg["type"] == DONE:
                return True
            if msg["type"] == MINE:
                self._add_detection(msg)
        return False

    def _add_detection(self, msg):
        x, y, conf = msg["x"], msg["y"], msg["conf"]

        nearest, nearest_dist = None, None
        for m in self.mines:
            d = math.hypot(m["x"] - x, m["y"] - y)
            if d <= self.merge_radius and (nearest is None or d < nearest_dist):
                nearest, nearest_dist = m, d

        if nearest is not None:
            n = nearest["count"]
            nearest["x"] = (nearest["x"] * n + x) / (n + 1)
            nearest["y"] = (nearest["y"] * n + y) / (n + 1)
            nearest["conf"] = max(nearest["conf"], conf)
            nearest["count"] = n + 1
            print(f"[primary] detection {msg['id']} merged into mine at "
                  f"({nearest['x']:.2f}, {nearest['y']:.2f}), seen {nearest['count']}x", flush=True)
            return

        self.mines.append({"x": x, "y": y, "conf": conf, "count": 1})
        print(f"[primary] NEW mine #{len(self.mines)} at ({x:.2f}, {y:.2f}) conf={conf:.2f}", flush=True)
        if self.on_new_mine is not None:
            self.on_new_mine(x, y, conf)


if __name__ == "__main__":
    # Run from the repo root:  python -m networking.networking_server
    NetworkingServer().run()
