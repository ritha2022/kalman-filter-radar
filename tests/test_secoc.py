import pytest

from radar_tracker.secoc import (MAX_JUMP, SecOCReceiver, SecOCSender, cmac,
                                 pack_track, unpack_track)

KEY = bytes.fromhex("000102030405060708090a0b0c0d0e0f")
DID = 0x0123


def pair():
    return SecOCSender(KEY, DID), SecOCReceiver(KEY, DID)


def test_aes_cmac_matches_rfc4493_vectors():
    k = bytes.fromhex("2b7e151628aed2a6abf7158809cf4f3c")
    assert cmac(k, b"").hex() == "bb1d6929e95937287fa37d129b756746"
    m = bytes.fromhex("6bc1bee22e409f96e93d7e117393172a")
    assert cmac(k, m).hex() == "070a16b46b4d4144f79bdd9dd04a287c"


def test_track_message_roundtrip():
    assert unpack_track(pack_track(52.34, -7.5, 3, 1)) == (52.34, -7.5, 3, 1)


def test_legitimate_frames_are_accepted():
    tx, rx = pair()
    for i in range(300):                       # crosses the 8-bit rollover
        assert rx.verify(tx.protect(pack_track(50.0 - i * 0.1, -2.0))).ok


def test_forged_frame_is_rejected():
    tx, rx = pair()
    rx.verify(tx.protect(pack_track(50.0, -2.0)))
    forged = pack_track(80.0, 5.0) + bytes([2]) + b"\xaa\xbb\xcc"
    v = rx.verify(forged)
    assert not v.ok


def test_replay_is_rejected():
    tx, rx = pair()
    f1 = tx.protect(pack_track(50.0, -2.0))
    assert rx.verify(f1).ok
    assert rx.verify(tx.protect(pack_track(49.0, -2.0))).ok
    v = rx.verify(f1)                          # genuine, but old
    assert not v.ok and "replay" in v.reason


def test_exact_duplicate_is_rejected():
    tx, rx = pair()
    f = tx.protect(pack_track(50.0, -2.0))
    assert rx.verify(f).ok
    assert not rx.verify(f).ok


def test_tampered_payload_is_rejected():
    tx, rx = pair()
    f = tx.protect(pack_track(10.0, -9.0))
    tampered = pack_track(70.0, -9.0) + f[6:]
    assert not rx.verify(tampered).ok


def test_wrong_key_is_rejected():
    tx = SecOCSender(bytes(16), DID)
    rx = SecOCReceiver(KEY, DID)
    assert not rx.verify(tx.protect(pack_track(50.0, -2.0))).ok


def test_wrong_data_id_is_rejected():
    tx = SecOCSender(KEY, 0x0999)
    rx = SecOCReceiver(KEY, DID)
    assert not rx.verify(tx.protect(pack_track(50.0, -2.0))).ok


def test_a_few_lost_frames_are_tolerated():
    tx, rx = pair()
    rx.verify(tx.protect(pack_track(50.0, -2.0)))
    for _ in range(10):
        tx.protect(pack_track(50.0, -2.0))     # frames lost on the bus
    assert rx.verify(tx.protect(pack_track(49.0, -2.0))).ok


def test_too_many_lost_frames_need_resync():
    """Documented limitation: beyond MAX_JUMP the receiver cannot rebuild the
    freshness value and drops frames until a resync mechanism runs."""
    tx, rx = pair()
    rx.verify(tx.protect(pack_track(50.0, -2.0)))
    for _ in range(MAX_JUMP + 5):
        tx.protect(pack_track(50.0, -2.0))
    assert not rx.verify(tx.protect(pack_track(49.0, -2.0))).ok


def test_failed_check_does_not_advance_freshness():
    tx, rx = pair()
    f = tx.protect(pack_track(50.0, -2.0))
    rx.verify(pack_track(80.0, 5.0) + f[6:])   # forged attempt
    assert rx.verify(f).ok                     # genuine frame still accepted
