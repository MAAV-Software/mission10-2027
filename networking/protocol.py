import json
import time

MINE = "mine"
DONE = "done"


def encode_mine(mine_id, x, y, conf):
    """One detected mine in field coordinates (meters), as one JSON line."""
    return json.dumps({
        "type": MINE,
        "id": mine_id,          # counts detections, not physical mines (the primary merges repeats)
        "x": round(x, 3),
        "y": round(y, 3),
        "conf": round(conf, 3),
        "t": time.time(),
    }) + "\n"


def encode_done():
    return json.dumps({"type": DONE}) + "\n"


def decode(line):
    """Parse one line into a dict. Raises ValueError on anything malformed."""
    try:
        msg = json.loads(line)
        kind = msg.get("type")
        if kind == MINE:
            return {
                "type": MINE,
                "id": int(msg["id"]),
                "x": float(msg["x"]),
                "y": float(msg["y"]),
                "conf": float(msg.get("conf", 1.0)),
                "t": float(msg.get("t", 0.0)),
            }
        if kind == DONE:
            return {"type": DONE}
    except (AttributeError, KeyError, TypeError) as e:
        raise ValueError(f"malformed message: {line.strip()!r}") from e
    raise ValueError(f"unknown message type: {kind!r}")
