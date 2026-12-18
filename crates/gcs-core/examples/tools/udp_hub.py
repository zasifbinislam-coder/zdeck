"""Tiny MAVLink UDP hub (what mavlink-router does) for multi-vehicle SITL tests.

Vehicles (SITL `--serial0 udpclient:127.0.0.1:14560`) talk to port 14560. The hub forwards everything
they send to the GCS at 127.0.0.1:14550 and fans every GCS packet out to all vehicles; MAVLink target
ids decide who acts on it, exactly as on a shared radio network.
"""
import select
import socket

veh = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
veh.bind(("127.0.0.1", 14560))
gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
gcs.bind(("127.0.0.1", 0))
peers = set()
while True:
    r, _, _ = select.select([veh, gcs], [], [], 5)
    for s in r:
        data, addr = s.recvfrom(4096)
        if s is veh:
            peers.add(addr)
            gcs.sendto(data, ("127.0.0.1", 14550))
        else:
            for p in peers:
                veh.sendto(data, p)
