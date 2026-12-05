import struct
from types import SimpleNamespace

import pytest

from pluto_msp import MspClient, protocol
from pluto_msp import client as msp_client


def test_wall_clock_writer_skips_poll_slots_after_a_delay(monkeypatch):
    client = MspClient("localhost", rc_rate_hz=25, send_rc=False)
    sent_at = []
    now = 0.0

    def sleep(seconds):
        nonlocal now
        now += seconds
        if len(sent_at) == 1:
            now += 0.20

    def sendall(_data):
        sent_at.append(now)
        if len(sent_at) == 4:
            client._run = False

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    client._sock = SimpleNamespace(sendall=sendall)
    client._run = True
    client._writer()

    assert sent_at == pytest.approx([0.0, 0.24, 0.28, 0.32])


def _slotted_send_times(monkeypatch, slot, slots, start=0.013, delay_after=None, count=4):
    client = MspClient("localhost", rc_rate_hz=25, send_rc=False, send_slot=slot, send_slots=slots)
    sent_at = []
    now = start

    def sleep(seconds):
        nonlocal now
        now += seconds
        if delay_after is not None and len(sent_at) == delay_after:
            now += 0.05

    def sendall(_data):
        sent_at.append(now)
        if len(sent_at) == count:
            client._run = False

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    client._sock = SimpleNamespace(sendall=sendall)
    client._run = True
    client._writer()
    return sent_at


def test_next_send_slot_stays_on_the_offset_grid_half_a_period_ahead():
    assert msp_client.next_send_slot(0.000, 0.04, 0.02) == pytest.approx(0.02)
    assert msp_client.next_send_slot(0.001, 0.04, 0.02) == pytest.approx(0.06)   # 0.02 is too close
    assert msp_client.next_send_slot(0.050, 0.04, 0.00) == pytest.approx(0.08)


def test_slotted_drones_send_half_a_period_apart(monkeypatch):
    a = _slotted_send_times(monkeypatch, slot=0, slots=2)
    b = _slotted_send_times(monkeypatch, slot=1, slots=2)
    assert a == pytest.approx([0.04, 0.08, 0.12, 0.16])
    assert b == pytest.approx([0.06, 0.10, 0.14, 0.18])


def test_slotted_writer_skips_a_slot_after_a_late_wakeup(monkeypatch):
    sent = _slotted_send_times(monkeypatch, slot=1, slots=2, delay_after=2)
    assert sent == pytest.approx([0.06, 0.10, 0.19, 0.22])   # sent late at 0.19, then back on its grid


def test_msp_records_completed_send_and_receive_gaps(monkeypatch):
    client = MspClient("localhost")
    now = [0.0]
    sends = []

    def sendall(data):
        sends.append(data)
        client._run = len(sends) < 2

    def sleep(_seconds):
        now[0] = 0.8

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(
        monotonic=lambda: now[0], sleep=sleep, time=lambda: 123.0 + now[0],
    ))
    client._sock = SimpleNamespace(sendall=sendall)
    client._run = True
    client._writer()

    status = b"$M>" + protocol.encode(protocol.MSP_STATUS, bytes(6))[3:]
    imu = b"$M>" + protocol.encode(protocol.MSP_RAW_IMU, bytes(18))[3:]
    responses = iter(((1.0, status + imu), (1.75, status + imu), (1.76, b"")))

    def recv(_size):
        now[0], data = next(responses)
        return data

    client._sock = SimpleNamespace(recv=recv)
    client._run = True
    client._reader()

    assert client.drain_timing_gaps() == (
        ("TCP TX", 0.0, 0.8), ("RC TX", 0.0, 0.8),
        ("STATUS RX", 1.0, 1.75), ("IMU RX", 1.0, 1.75),
    )
    assert client.drain_timing_gaps() == ()


def test_send_stall_is_split_into_late_wake_lock_wait_and_sendall(monkeypatch):
    client = MspClient("localhost", rc_rate_hz=25)
    now = [0.0]
    sends = []

    def sendall(data):
        sends.append(data)
        if len(sends) == 2:
            now[0] += 0.05          # second send blocks in the kernel for 50 ms
        client._run = len(sends) < 2

    def sleep(seconds):
        now[0] += seconds + 0.3     # the thread wakes 0.3 s late

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(
        monotonic=lambda: now[0], sleep=sleep, time=lambda: 123.0 + now[0],
    ))
    client._sock = SimpleNamespace(sendall=sendall)
    client._run = True
    client._writer()

    (stall,) = client.drain_tx_stalls()
    assert stall.gap_s == pytest.approx(0.04 + 0.3 + 0.05)
    assert stall.late_wake_s == pytest.approx(0.3)
    assert stall.send_s == pytest.approx(0.05)
    assert stall.lock_wait_s == pytest.approx(0.0)
    assert stall.started_at == pytest.approx(0.0)
    assert client.drain_tx_stalls() == ()


def test_parser_accepts_reply_split_at_any_byte():
    payload = bytes(6)
    reply = b"$M>" + protocol.encode(protocol.MSP_STATUS, payload)[3:]
    for split in range(1, len(reply)):
        parser = protocol.Parser()
        assert parser.feed(reply[:split]) == []
        assert parser.feed(reply[split:]) == [(protocol.MSP_STATUS, True, payload)]


def test_altitude_wire_protocol_validates_reports_and_encodes_atomic_rc():
    channels = (1560, 1500, 1500, 1500, 1100, 1000, 1500, 1500)
    token = 0xFEDC1234
    frame = protocol.encode_altitude_rc(channels, token, ((-100, 2000), (150, 3000)))
    assert frame[:5] == b"$M<" + bytes((29, protocol.MSP_PLUTO_ALTITUDE_RC))
    assert struct.unpack("<8HIBhHhH", frame[5:-1]) == (*channels, token, 2, -100, 2000, 150, 3000)
    renewal = protocol.encode_altitude_rc(channels, token)
    assert struct.unpack("<8HI", renewal[5:-1]) == (*channels, token)

    telemetry = protocol.Telemetry()
    valid = struct.pack("<BBIhB", 2, protocol.AltitudeState.RUNNING, token, -100, 1)
    assert protocol.decode_into(telemetry, protocol.MSP_PLUTO_ALTITUDE_STATUS, valid)
    assert (telemetry.altitude_state, telemetry.altitude_id, telemetry.altitude_offset_mm,
            telemetry.altitude_reached) == (protocol.AltitudeState.RUNNING, token, -100, 1)
    for values in ((1, 2, token, 0, 0), (2, 9, token, 0, 0), (2, 2, 0, 0, 0),
                   (2, 1, token, 10, 0), (2, 2, token, 301, 0), (2, 2, token, -301, 0),
                   (2, 2, token, 10, 9), (2, 3, token, 0, 0)):
        assert not protocol.decode_into(telemetry, protocol.MSP_PLUTO_ALTITUDE_STATUS, struct.pack("<BBIhB", *values))
        assert telemetry.altitude_id == token
    assert not protocol.decode_into(telemetry, protocol.MSP_PLUTO_ALTITUDE_STATUS, valid[:-1])


@pytest.mark.parametrize(("offsets", "durations"), (
    ([], []), ([0.10], []), ([float("nan")], [2.0]), ([0.31], [5.0]),
    ([0.30], [1.0]), ([0.10], [10.01]), ([0.10] * 9, [2.0] * 9),
))
def test_rejects_invalid_waypoint_plans(offsets, durations):
    with pytest.raises(ValueError):
        protocol.quantize_waypoints(offsets, durations)


def request_commands(data):
    """Command ids of the request frames in one write, in order."""
    commands = []
    while data:
        assert data[:3] == b"$M<"
        commands.append(data[4])
        data = data[6 + data[3]:]
    return commands


def reply(cmd, payload=b"", ok=True):
    return (b"$M>" if ok else b"$M!") + protocol.encode(cmd, payload)[3:]


def run_writer(client, monkeypatch, cycles, now, on_sleep=None):
    """Run the wall-clock writer for `cycles` writes, 10 ms apart; return each write."""
    sent = []

    def sleep(_seconds):
        now[0] += 0.01
        if on_sleep:
            on_sleep(len(sent))

    def sendall(data):
        sent.append(data)
        client._run = len(sent) < cycles

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep,
                                                            time=lambda: 1000.0 + now[0]))
    client._sock = SimpleNamespace(sendall=sendall)
    client._run = True
    client._writer()
    return sent


def feed_replies(client, *chunks):
    data = iter((*chunks, b""))
    client._sock = SimpleNamespace(recv=lambda _size: next(data))
    client._run = True
    client._reader()


def test_poll_tiers_spread_slow_commands_over_cycles(monkeypatch):
    poll = ((protocol.MSP_STATUS, 3), protocol.MSP_ATTITUDE, (protocol.MSP_ALTITUDE, 2), (protocol.MSP_ANALOG, 10))
    client = MspClient("localhost", poll=poll, send_rc=False, max_in_flight_bytes=None)
    sent = run_writer(client, monkeypatch, 6, [0.0])
    S, A, L, N = protocol.MSP_STATUS, protocol.MSP_ATTITUDE, protocol.MSP_ALTITUDE, protocol.MSP_ANALOG
    assert [request_commands(data) for data in sent] == [[S, A], [A, L], [A, N], [S, A, L], [A], [A, L]]

    with pytest.raises(ValueError):
        MspClient("localhost", poll=((protocol.MSP_STATUS, 0),))


def test_unanswered_requests_pause_polls_but_not_rc(monkeypatch):
    client = MspClient("localhost", poll=(protocol.MSP_ATTITUDE, protocol.MSP_STATUS))
    now = [0.0]
    sent = run_writer(client, monkeypatch, 5, now)
    rc_id, att, status = protocol.MSP_SET_RAW_RC, protocol.MSP_ATTITUDE, protocol.MSP_STATUS
    # Each write is 34 bytes; the fifth starts with 136 unanswered bytes (> 128).
    assert [request_commands(data) for data in sent] == [[rc_id, att, status]] * 4 + [[rc_id]]
    stats = client.link_stats()
    assert (stats.polls_skipped, stats.in_flight, stats.in_flight_bytes) == (1, 13, 158)

    feed_replies(client, b"".join(reply(cmd, bytes(6)) for data in sent for cmd in request_commands(data)))
    stats = client.link_stats()
    assert (stats.in_flight, stats.in_flight_bytes, stats.lost_replies) == (0, 0, 0)
    assert stats.max_reply_latency_s == pytest.approx(0.05)  # oldest request queued at 0.00, answered at 0.05
    assert request_commands(run_writer(client, monkeypatch, 1, now)[0]) == [rc_id, att, status]


def test_requests_younger_than_the_baseline_reply_do_not_pause_polls(monkeypatch):
    # Hardware log: 172 B unanswered with 0 lost replies and an 18-57 B firmware backlog, i.e. the
    # bytes were on the Wi-Fi link. They must not hold back STATUS.
    client = MspClient("localhost", poll=(protocol.MSP_ATTITUDE, protocol.MSP_STATUS))
    now = [0.0]
    first = run_writer(client, monkeypatch, 1, now)[0]
    now[0] = 0.10
    feed_replies(client, b"".join(reply(cmd, bytes(6)) for cmd in request_commands(first)))
    assert client.link_stats().baseline_rtt_s == pytest.approx(0.10)

    sent = run_writer(client, monkeypatch, 8, now)
    assert all(len(request_commands(data)) == 3 for data in sent)
    stats = client.link_stats()
    assert (stats.polls_skipped, stats.in_flight_bytes, stats.backlog_bytes) == (0, 272, 0)


def test_backpressure_never_withholds_more_than_two_poll_cycles_in_a_row(monkeypatch):
    client = MspClient("localhost", poll=(protocol.MSP_ATTITUDE, protocol.MSP_STATUS))
    sent = run_writer(client, monkeypatch, 8, [0.0])
    full = [protocol.MSP_SET_RAW_RC, protocol.MSP_ATTITUDE, protocol.MSP_STATUS]
    rc_only = [protocol.MSP_SET_RAW_RC]
    assert [request_commands(data) for data in sent] == [full] * 4 + [rc_only, rc_only, full, rc_only]


def test_silent_link_fails_so_the_owner_reconnects(monkeypatch):
    client = MspClient("localhost", poll=(protocol.MSP_ATTITUDE,), send_rc=False)
    now = [0.0]
    sent = []

    def sleep(_seconds):
        now[0] += 0.5

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))
    client._sock = SimpleNamespace(sendall=sent.append)
    client._run = True
    client._writer()

    assert len(sent) == 5  # 0.0 .. 2.0 s; at 2.5 s nothing has answered for more than 2 s
    assert not client.connected
    assert client.disconnect_reason == "no MSP reply for 2.0 s"


def test_replies_resynchronise_after_lost_requests_and_expire_unanswered_ones(monkeypatch):
    client = MspClient("localhost", poll=(protocol.MSP_STATUS, protocol.MSP_ATTITUDE), send_rc=False)
    now = [0.0]
    run_writer(client, monkeypatch, 2, now)
    # STATUS(1), ATTITUDE(1), STATUS(2), ATTITUDE(2): the first STATUS reply went missing.
    feed_replies(client, reply(protocol.MSP_ATTITUDE, bytes(6)))
    stats = client.link_stats()
    assert (stats.lost_replies, stats.in_flight) == (1, 2)

    now[0] += msp_client.REPLY_TIMEOUT_S + 0.01
    run_writer(client, monkeypatch, 1, now)
    stats = client.link_stats()
    assert (stats.lost_replies, stats.in_flight) == (3, 2)


def test_crc_errors_are_counted():
    parser = protocol.Parser()
    frame = bytearray(reply(protocol.MSP_STATUS, bytes(6)))
    frame[-1] ^= 0xFF
    assert parser.feed(bytes(frame)) == []
    assert parser.crc_errors == 1


def test_rejected_altitude_lease_falls_back_to_plain_rc(monkeypatch):
    client = MspClient("localhost", poll=())
    now = [0.0]
    points = ((120, 2600),)
    renew = lambda _count: client.set_rc(throttle=1500, aux3=1500, aux4=1500, altitude_id=9, altitude_points=points)
    renew(0)
    sent = run_writer(client, monkeypatch, 1, now)
    assert request_commands(sent[0]) == [protocol.MSP_PLUTO_ALTITUDE_RC]

    feed_replies(client, reply(protocol.MSP_PLUTO_ALTITUDE_RC, ok=False))
    assert client.altitude_rejected_id == 9
    assert client.drain_errors() == {protocol.MSP_PLUTO_ALTITUDE_RC: 1}
    assert client.drain_errors() == {}

    renew(0)
    sent = run_writer(client, monkeypatch, 1, now)
    assert sent[0] == protocol.encode_raw_rc(1500, 1500, 1500, 1500, 1500, 1000, 1500, 1500)

    # A new lease ID is tried again as an altitude lease.
    client.set_rc(altitude_id=10, altitude_points=points)
    assert request_commands(run_writer(client, monkeypatch, 1, now)[0]) == [protocol.MSP_PLUTO_ALTITUDE_RC]


def test_polled_command_is_dropped_after_repeated_errors(monkeypatch):
    stats_id = protocol.MSP_PLUTO_LOOP_STATS
    client = MspClient("localhost", poll=(protocol.MSP_ATTITUDE, stats_id), send_rc=False)
    now = [0.0]
    for _ in range(msp_client.UNSUPPORTED_AFTER_ERRORS):
        assert request_commands(run_writer(client, monkeypatch, 1, now)[0]) == [protocol.MSP_ATTITUDE, stats_id]
        feed_replies(client, reply(protocol.MSP_ATTITUDE, bytes(6)) + reply(stats_id, ok=False))
    assert client.link_stats().unsupported == (stats_id,)
    assert request_commands(run_writer(client, monkeypatch, 1, now)[0]) == [protocol.MSP_ATTITUDE]


def test_loop_stats_decode():
    telemetry = protocol.Telemetry()
    payload = struct.pack("<BHHHHB", 1, 3510, 4200, 3500, 7, 96)
    assert protocol.decode_into(telemetry, protocol.MSP_PLUTO_LOOP_STATS, payload)
    assert (telemetry.loop_cycle_us, telemetry.loop_cycle_max_us, telemetry.looptime_us,
            telemetry.uart_rx_dropped, telemetry.msp_rx_backlog_max, telemetry.loop_stats_samples) == (
        3510, 4200, 3500, 7, 96, 1)
    assert not protocol.decode_into(telemetry, protocol.MSP_PLUTO_LOOP_STATS, payload[:-1])
    assert not protocol.decode_into(telemetry, protocol.MSP_PLUTO_LOOP_STATS, b"\x02" + payload[1:])


def test_writer_stops_stale_altitude_rc_and_resumes_legacy_on_takeover(monkeypatch):
    client = MspClient("localhost", poll=(protocol.MSP_PLUTO_ALTITUDE_STATUS,))
    now = [10.0]
    sent = []
    poll = protocol.encode(protocol.MSP_PLUTO_ALTITUDE_STATUS)

    def sleep(_seconds):
        now[0] += 0.21
        if len(sent) == 2:
            client.set_rc(throttle=1600)

    def sendall(data):
        sent.append(data)
        client._run = len(sent) < 3

    monkeypatch.setattr(msp_client, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))
    points = ((120, 2600),)
    client.set_rc(throttle=1500, aux3=1500, aux4=1500, altitude_id=123, altitude_points=points)
    client._sock = SimpleNamespace(sendall=sendall)
    client._run = True
    client._writer()

    assert sent[0] == protocol.encode_altitude_rc((1500, 1500, 1500, 1500, 1500, 1000, 1500, 1500),
                                                 123, points) + poll
    assert sent[1] == poll
    assert sent[2] == protocol.encode_raw_rc(1500, 1500, 1600, 1500, 1500, 1000, 1500, 1500) + poll
