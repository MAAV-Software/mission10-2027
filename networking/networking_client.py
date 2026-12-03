import socket
import time

from networking.protocol import encode_mine, encode_done


class NetworkingClient:
    """Secondary drone: streams mine detections to the primary drone as they happen.

    Usage:
        client = NetworkingClient("192.168.1.10", 8000)   # primary drone's IP
        client.connect()
        ...
        client.send_mine(x, y, conf)   # call whenever a mine is detected
        ...
        client.close()

    If the link drops, mines are held in memory and resent once a new
    connection succeeds (attempted on the next send_mine / close).
    """

    def __init__(self, host="localhost", port=8000, connect_timeout=2.0, retry_interval=1.0):
        self.host = host
        self.port = port
        self.connect_timeout = connect_timeout
        self.retry_interval = retry_interval
        self.sock = None
        self._next_id = 0
        self._pending = []            # encoded lines not yet sent, oldest first
        self._last_attempt = 0.0

    def connect(self):
        self._last_attempt = time.monotonic()
        self.sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout)
        self.sock.settimeout(None)    # blocking sends once connected
        print(f"[secondary] connected to primary at {self.host}:{self.port}", flush=True)

    def send_mine(self, x, y, conf):
        self._next_id += 1
        print(f"[secondary] mine {self._next_id}: ({x:.2f}, {y:.2f}) conf={conf:.2f}", flush=True)
        self._pending.append(encode_mine(self._next_id, x, y, conf))
        self._flush()

    def close(self):
        """Send anything still held, tell the server we're done, and disconnect."""
        self._pending.append(encode_done())
        self._last_attempt = 0.0      # allow an immediate reconnect attempt
        if not self._flush():
            lost = len(self._pending) - 1
            print(f"[secondary] could not reach primary drone; {lost} mine(s) not delivered", flush=True)
        self._drop_socket()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *exc):
        self.close()

    def _flush(self):
        """Try to send everything pending. Returns True if nothing is left."""
        while self._pending:
            if self.sock is None and not self._reconnect():
                return False
            try:
                self.sock.sendall(self._pending[0].encode("utf-8"))
            except OSError as e:
                print(f"[secondary] connection lost ({e}); holding {len(self._pending)} message(s)", flush=True)
                self._drop_socket()
                return False
            self._pending.pop(0)
        return True

    def _reconnect(self):
        # Don't stall the detection loop retrying on every single detection.
        if time.monotonic() - self._last_attempt < self.retry_interval:
            return False
        try:
            self.connect()
            return True
        except OSError as e:
            print(f"[secondary] primary drone unreachable ({e}); holding {len(self._pending)} message(s)", flush=True)
            return False

    def _drop_socket(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


if __name__ == "__main__":
    # Fake detections for testing the link alone. Run from the repo root:
    #   python -m networking.networking_client
    # The repeated points near (2, 3) should be merged into one mine by the server.
    FAKE_DETECTIONS = [(2.00, 3.00, 0.91), (2.10, 2.95, 0.88), (5.50, 1.20, 0.76),
                       (1.95, 3.05, 0.93), (8.00, 4.40, 0.81), (5.45, 1.25, 0.70)]

    with NetworkingClient() as client:
        for x, y, conf in FAKE_DETECTIONS:
            client.send_mine(x, y, conf)
            time.sleep(0.5)
