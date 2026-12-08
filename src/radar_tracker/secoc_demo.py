"""Attack demo: three attackers against the tracker's output message.

    PYTHONPATH=src python -m radar_tracker.secoc_demo

Legitimate sender: the tracker (real filtered range and speed).
Attacker has the bus but NOT the key. A plain receiver trusts everything;
a SecOC-style receiver checks the MAC and freshness.
"""
from __future__ import annotations

import numpy as np

from .run_demo import run
from .secoc import (PlainReceiver, SecOCReceiver, SecOCSender, pack_track,
                    unpack_track)

DATA_ID = 0x0123


def main():
    key = bytes.fromhex("000102030405060708090a0b0c0d0e0f")     # demo key only
    sc, est, _, _ = run(seed=14)
    tx = SecOCSender(key, DATA_ID)
    rx = SecOCReceiver(key, DATA_ID)
    plain = PlainReceiver()

    # Legitimate traffic: every 5th frame, to keep the output short.
    legit_ok = 0
    frames = []
    for k in range(0, len(sc.t), 5):
        f = tx.protect(pack_track(max(est[k, 0], 0.0), est[k, 1]))
        frames.append(f)
        legit_ok += rx.verify(f).ok
    print(f"Legitimate frames sent: {len(frames)}   accepted by SecOC receiver: {legit_ok}")

    # Attack 1: forged "road is clear" (range 80 m, opening) with a guessed MAC.
    forged = pack_track(80.0, +5.0) + bytes([frames[-1][6] + 1 & 0xFF]) + b"\xaa\xbb\xcc"
    # Attack 2: replay an old, genuine frame ("car is far away") during the braking event.
    replayed = frames[2]
    # Attack 3: tamper with a genuine frame (change range) but keep its MAC.
    genuine = tx.protect(pack_track(10.0, -9.0))
    tampered = pack_track(70.0, -9.0) + genuine[6:]

    print()
    print(f"{'attack':34s} {'plain bus receiver':36s} SecOC-style receiver")
    for name, frame in [("1. forged frame, no key", forged),
                        ("2. replay of an old genuine frame", replayed),
                        ("3. tampered range, original MAC", tampered)]:
        p = plain.verify(frame)
        s = rx.verify(frame)
        shown = ""
        if p.ok:
            r, v, *_ = unpack_track(p.payload)
            shown = f" -> acts on range {r:.0f} m"
        print(f"{name:34s} {('ACCEPTED' + shown):36s} {'accepted' if s.ok else 'REJECTED: ' + s.reason}")

    print()
    print("A blind forger has a 1 in 2^24 (about 1 in 16.8 million) chance per attempt "
          "with a 24-bit MAC.")
    print("Limits of this model: no key storage/HSM, no secure resync after more than "
          f"{128} lost frames, no protection against jamming the bus.")


if __name__ == "__main__":
    main()
