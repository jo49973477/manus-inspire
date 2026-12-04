import argparse
import json
import time

from hand import Hand, nudge


def emit(**values):
    print(json.dumps(values, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    args = argparse.ArgumentParser()
    args.add_argument("action", choices=["read", "nudge"])
    args.add_argument("--port", default="/dev/ttyUSB0")
    options = args.parse_args()
    hand = Hand(options.port)
    try:
        if options.action == "read":
            emit(actual_deg=[a/10 for a in hand.angles()])
        elif not nudge(hand, emit):
            emit(diagnostic={name:hand.read(address) for name,address in (
                ("index_target",1084), ("index_actual",1140), ("index_force_limit",1098),
                ("index_speed",1112), ("index_force",1154), ("index_current",1168),
                ("index_error",1182), ("index_status",1196), ("index_mode",1224),
                ("stop_flag",1301))})
            raise SystemExit(2)
    finally:
        hand.close()
