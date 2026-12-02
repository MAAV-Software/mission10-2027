import math
import queue
import time
from multiprocessing import Process, Queue

from pathfinding.pathfinding import a_star, render
from networking.networking_client import NetworkingClient
from networking.networking_server import NetworkingServer
from mapping.yolo_to_mines import detections_to_mines
from mapping.fake_detector import fake_flight

# --- Network --------------------------------------------------------------
# The primary drone listens; the secondary connects to it.
LISTEN_HOST = "localhost"           # primary binds to this: "0.0.0.0" in the field
PRIMARY_IP = "localhost"            # secondary connects to this: the primary drone's IP in the field
PORT = 8000

# --- Field grid -----------------------------------------------------------
# Both drones must report positions in this same field frame.
CELL_SIZE = 1.0                     # meters per grid cell
ORIGIN = (0.0, 0.0)                 # field position (meters) of the corner of cell (0, 0)
W, H = 10, 6                        # grid size in cells
START, GOAL = (0, 0), (9, 5)
SAFETY_MARGIN = 0.3                 # meters: also block neighboring cells this close to a mine

# --- Fake detector (stand-in for the real camera + YOLO) ------------------
# True mine positions in meters (same layout as the old hardcoded MINES, at cell centers).
FAKE_MINES = [(3.5, 0.5), (3.5, 1.5), (3.5, 2.5), (3.5, 3.5),
              (6.5, 2.5), (6.5, 3.5), (6.5, 4.5), (6.5, 5.5)]
# Secondary drone's flight: (cam_x, cam_y, heading) per frame. One pass along the
# bottom edge looking up the field (heading 0 = +y), then back along the top edge
# looking down it (heading 180), so every mine is in range on at least one pass.
FAKE_PATH = ([(-1.0 + 0.5 * i, -1.5, 0.0) for i in range(25)] +
             [(11.0 - 0.5 * i, 7.5, 180.0) for i in range(25)])
FAKE_DELAY = 0.1                    # seconds between frames


# ===== Secondary drone ====================================================

def run_detector(detection_queue):
    """Finds mines and puts (x, y, conf) in meters on detection_queue, then None when finished.

    Swap fake_flight for the real camera: for each frame, run YOLO and read
    the drone's pose at that moment, e.g.
        for frame, pose in camera_frames():
            for x, y, conf in detections_to_mines(model(frame)[0], pose):
                ...
    """
    for result, pose in fake_flight(FAKE_MINES, FAKE_PATH):
        for x, y, conf in detections_to_mines(result, pose):
            detection_queue.put((x, y, conf))
        time.sleep(FAKE_DELAY)
    detection_queue.put(None)


def run_sender(detection_queue):
    """Forwards each detection to the primary drone as soon as it arrives."""
    client = NetworkingClient(PRIMARY_IP, PORT)
    try:
        client.connect()
    except OSError:
        pass                        # send_mine keeps retrying, holding mines until it connects
    try:
        while True:
            detection = detection_queue.get()
            if detection is None:
                break
            client.send_mine(*detection)
    finally:
        client.close()


# ===== Primary drone ======================================================

def run_receiver(mine_queue):
    """Passes each newly found mine to the planner, then the final merged list."""
    def on_new_mine(x, y, conf):
        mine_queue.put(("new", x, y, conf))

    mines = []
    try:
        mines = NetworkingServer(LISTEN_HOST, PORT, on_new_mine=on_new_mine).run()
    finally:
        mine_queue.put(("done", mines))


def mine_cells(x, y):
    """Grid cells blocked by a mine at (x, y) meters: its own cell plus any within SAFETY_MARGIN."""
    lo_x = math.floor((x - SAFETY_MARGIN - ORIGIN[0]) / CELL_SIZE)
    hi_x = math.floor((x + SAFETY_MARGIN - ORIGIN[0]) / CELL_SIZE)
    lo_y = math.floor((y - SAFETY_MARGIN - ORIGIN[1]) / CELL_SIZE)
    hi_y = math.floor((y + SAFETY_MARGIN - ORIGIN[1]) / CELL_SIZE)
    return {(cx, cy)
            for cx in range(max(lo_x, 0), min(hi_x, W - 1) + 1)
            for cy in range(max(lo_y, 0), min(hi_y, H - 1) + 1)}


def plan(blocked):
    path = a_star(W, H, blocked, START, GOAL)
    print(render(W, H, blocked, path))
    print(f"Length: {len(path) - 1} steps\n" if path else "No path\n", flush=True)
    return path


if __name__ == "__main__":
    # For testing, both drones' processes run on this one machine.
    detection_queue = Queue()
    mine_queue = Queue()

    receiver = Process(target=run_receiver, args=(mine_queue,))
    receiver.start()
    time.sleep(0.5)                 # let the primary start listening before the secondary connects

    sender = Process(target=run_sender, args=(detection_queue,))
    sender.start()
    detector = Process(target=run_detector, args=(detection_queue,))
    detector.start()

    blocked = set()
    print("Initial plan (no mines known):", flush=True)
    path = plan(blocked)

    final_mines = None
    while final_mines is None:
        try:
            msg = mine_queue.get(timeout=1.0)
        except queue.Empty:
            if not receiver.is_alive():
                print("Primary drone's receiver stopped unexpectedly.", flush=True)
                break
            continue

        if msg[0] == "done":
            final_mines = msg[1]
            break

        _, x, y, conf = msg
        new_cells = mine_cells(x, y) - blocked
        if not new_cells:
            continue
        blocked |= new_cells
        if path and new_cells & set(path):
            print(f"Mine at ({x:.2f}, {y:.2f}) blocks the current path -- replanning:", flush=True)
            path = plan(blocked)
        else:
            print(f"Mine at ({x:.2f}, {y:.2f}) is off the current path.", flush=True)

    detector.join()
    sender.join()
    receiver.join()

    # Positions shift slightly as the primary averages repeat sightings, so rebuild from the final list.
    if final_mines is not None:
        blocked = set().union(*(mine_cells(m["x"], m["y"]) for m in final_mines))
        print(f"Final plan ({len(final_mines)} mines):", flush=True)
        plan(blocked)
        print("Found vs. true positions:")
        for m in final_mines:
            tx, ty = min(FAKE_MINES, key=lambda t: math.hypot(t[0] - m["x"], t[1] - m["y"]))
            err = math.hypot(tx - m["x"], ty - m["y"])
            print(f"  ({m['x']:.2f}, {m['y']:.2f})  true ({tx}, {ty})  off by {err:.2f} m  seen {m['count']}x")
