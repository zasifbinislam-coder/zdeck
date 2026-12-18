"""A DroneCAN node that behaves like AP_Bootloader during a firmware update, built on pydronecan
(an independent implementation of the protocol), to test the GCS's firmware server end to end.

It joins the multicast CAN bus of ArduPilot SITL, answers GetNodeInfo, accepts BeginFirmwareUpdate,
pulls the image with 4 `file.Read` requests in flight (the way the real bootloader does), writes it
to OUT, then broadcasts NodeStatus mode 0 (operational) like a node that started the new firmware.

  ~/.local/src/ap-venv/bin/python crates/gcs-core/examples/tools/fake_bootloader.py /tmp/received.bin [node_id] [fd]

With `fd` the node sends CAN FD frames (the autopilot needs CAN_D1_UC_OPTION bit 2, EnableCanfd).
"""
import hashlib
import sys
import time

import dronecan
from dronecan import uavcan

def main():
    out_path = sys.argv[1]
    node_id = int(sys.argv[2]) if len(sys.argv) > 2 else 77
    CHUNK = 256
    WINDOW = 4

    fd = len(sys.argv) > 3 and sys.argv[3] == "fd"
    node = dronecan.make_node("mcast:0", node_id=node_id, send_canfd=fd)
    node.node_info = uavcan.protocol.GetNodeInfo.Response()
    node.node_info.name = "org.ardupilot.fakeperiph"
    node.node_info.software_version.major = 1
    node.mode = uavcan.protocol.NodeStatus().MODE_OPERATIONAL

    state = {"server": None, "path": None, "begin": False}


    def on_begin(e):
        req = e.request
        state["server"] = req.source_node_id or e.transfer.source_node_id
        state["path"] = req.image_file_remote_path.path.decode() if isinstance(req.image_file_remote_path.path, (bytes, bytearray)) else str(req.image_file_remote_path.path)
        state["begin"] = True
        print(f"BeginFirmwareUpdate from node {e.transfer.source_node_id}: server={state['server']} path={state['path']!r}", flush=True)
        return uavcan.protocol.file.BeginFirmwareUpdate.Response(error=0)


    node.add_handler(uavcan.protocol.file.BeginFirmwareUpdate, on_begin)
    print(f"fake bootloader up as node {node_id}", flush=True)

    while not state["begin"]:
        node.spin(0.1)

    # Like the real bootloader: switch to "software update" mode while pulling.
    node.mode = uavcan.protocol.NodeStatus().MODE_SOFTWARE_UPDATE
    data = bytearray()
    pending = {}  # offset -> (data or None)
    next_off = 0
    want_off = 0
    end_at = None
    t_last = time.time()
    reads = 0
    stats = {"retries": 0}


    def make_cb(off):
        def cb(ev):
            if ev is None:
                pending.pop(off, None)  # lost: ask again, as the real bootloader does after a while
                stats["retries"] += 1
                return
            pending[off] = bytes(ev.response.data)
        return cb


    def send(off):
        pending[off] = None
        path = uavcan.protocol.file.Path()
        path.path = state["path"]
        node.request(uavcan.protocol.file.Read.Request(offset=off, path=path), state["server"], make_cb(off), timeout=1.0, priority=uavcan.protocol.file.Read.Request.PRIORITY_HIGH if hasattr(uavcan.protocol.file.Read.Request, "PRIORITY_HIGH") else 8)


    while end_at is None:
        for i in range(WINDOW):
            off = want_off + i * CHUNK
            if off not in pending and (end_at is None):
                send(off)
                next_off = max(next_off, off + CHUNK)
        node.spin(0.05)
        # consume in order
        while pending.get(want_off) is not None:
            chunk = pending.pop(want_off)
            data += chunk
            reads += 1
            t_last = time.time()
            want_off += CHUNK
            if len(chunk) < CHUNK:
                end_at = want_off
                break
        # drop stale (unanswered, > 2 s) requests so they are asked again
        if time.time() - t_last > 3:
            print("timed out waiting for data", flush=True)
            sys.exit(2)

    with open(out_path, "wb") as f:
        f.write(data)
    print(f"received {len(data)} bytes in {reads} reads ({stats["retries"]} retries), sha256 {hashlib.sha256(data).hexdigest()}", flush=True)

    # "Flash, check, start the new application": report in as operational.
    node.mode = uavcan.protocol.NodeStatus().MODE_OPERATIONAL
    t_end = time.time() + 15
    while time.time() < t_end:
        node.spin(0.1)
    print("done", flush=True)


if __name__ == "__main__":
    main()
