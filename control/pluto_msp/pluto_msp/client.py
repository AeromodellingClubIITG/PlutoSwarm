"""
MSP-over-TCP client for a Pluto 1.2 running Magis V2 (physical drone or magis_sitl).

Hardware-facing: depends only on the Python standard library (no ROS, no Gazebo),
so it can be containerised for Drona's Airlink platform.

    c = MspClient("192.168.4.1", 23)   # physical drone (AP mode)
    c = MspClient("127.0.0.1", 5761)   # simulated drone pluto_1
    c.start()
    c.set_rc(roll=1500, pitch=1500, throttle=1000, yaw=1500, aux1=1500, aux2=1000, aux3=1500, aux4=1500)
    print(c.telemetry.alt_cm)

A background thread streams MSP_SET_RAW_RC at `rc_rate_hz` (default 45 Hz, like
plutocontrol / pluto_ros2_package: 22 ms) and polls telemetry.

Link budget. Stock Magis V2 answers one MSP command per control loop (3.5 ms, ~285/s); the
Primus V5 build from this project answers up to three. Every request waits in the firmware's
256-byte UART RX ring until it is answered, and an overfull ring loses frames. So:

* `poll` entries are a command id (sent every cycle) or `(command id, every)` (sent every
  `every`-th cycle). Slow commands are spread over different cycles.
* The client matches replies to requests (MSP answers in order). Requests younger than the link's
  baseline reply time (the fastest reply in the last few seconds) are normally still on the Wi-Fi
  link, not in the firmware. When the older unanswered requests exceed `max_in_flight_bytes`, polls
  are skipped (at most MAX_SKIPPED_CYCLES in a row) and only RC and queued one-shot commands go out.
* Sending for SILENT_LINK_S without any reply fails the link (wall-clock mode only), so the owner
  reconnects instead of holding a TCP socket the drone no longer answers on.
* Error replies are counted per command. A polled command answered with an error
  `UNSUPPORTED_AFTER_ERRORS` times in a row (e.g. MSP_PLUTO_LOOP_STATS on older firmware) is dropped.
* A rejected MSP_PLUTO_ALTITUDE_RC lease delivers no RC at all on the firmware side, so after a
  rejection the client streams that lease's channels as MSP_SET_RAW_RC and reports
  `altitude_rejected_id`.
"""
from collections import Counter, deque
from dataclasses import dataclass, replace
import math
import socket
import threading
import time

from . import protocol as P


TIMING_GAP_S = 0.25
ALTITUDE_RC_MAX_AGE_S = 0.20  # The writer cannot renew a lease from a stalled controller.
REPLY_TIMEOUT_S = 0.5         # An unanswered request older than this is counted lost.
MAX_IN_FLIGHT_BYTES = 128     # Half the firmware's 256-byte UART RX ring.
RTT_WINDOW_S = 3.0            # Window for the link's baseline (fastest) reply time.
MAX_SKIPPED_CYCLES = 2        # Backpressure never withholds more than this many poll cycles in a row.
SILENT_LINK_S = 2.0           # Sending this long without any reply fails the link, so the owner reconnects.
STATUS_MAX_GAP_S = 0.16       # A backpressured cycle still sends MSP_STATUS once this long since the last one.
UNSUPPORTED_AFTER_ERRORS = 3

DEFAULT_POLL = ((P.MSP_STATUS, 3), P.MSP_ATTITUDE, (P.MSP_ALTITUDE, 2), (P.MSP_ANALOG, 10), (P.MSP_RC, 5))


@dataclass(frozen=True)
class LinkStats:
    """Host-side view of the MSP request queue. Counters are cumulative for this connection."""
    in_flight: int = 0
    in_flight_bytes: int = 0
    backlog_bytes: int = 0            # unanswered bytes older than the baseline reply time
    baseline_rtt_s: float = 0.0       # fastest reply in the last RTT_WINDOW_S (Wi-Fi plus firmware)
    polls_skipped: int = 0
    lost_replies: int = 0
    error_replies: int = 0
    crc_errors: int = 0
    max_reply_latency_s: float = 0.0  # peak since the previous link_stats() call
    unsupported: tuple = ()


@dataclass(frozen=True)
class TxStall:
    """Where the writer thread spent a send gap (wall-clock seconds, summed over the gap).

    late_wake: time.sleep returned later than requested. The OS did not run the thread, or another
               thread of this process held the Python GIL (a sleeping thread needs it to resume).
    lock_wait: waiting for the client lock (held by the reader, set_rc or a telemetry read).
    send:      inside socket.sendall (kernel send buffer full: the network is not draining).
    """
    gap_s: float
    late_wake_s: float
    lock_wait_s: float
    send_s: float
    started_at: float


@dataclass
class _Request:
    cmd: int
    size: int
    sent_at: float
    altitude_id: int | None = None


def poll_schedule(poll):
    """Normalise poll entries to (cmd, every, phase), spreading slow commands over different cycles."""
    schedule, slot = [], 0
    for item in poll:
        cmd, every = (item, 1) if isinstance(item, int) else item
        if int(every) != every or every < 1:
            raise ValueError(f"poll interval for MSP command {cmd} must be a positive integer")
        schedule.append((int(cmd), int(every), slot % every))
        slot += every > 1
    return tuple(schedule)


def next_send_slot(now, period, offset):
    """First send time on the grid offset + k*period that is at least half a period after now.

    The grid lives on CLOCK_MONOTONIC, which every process on the host shares, so drones given
    different offsets send their bursts at different points of the cycle. Requiring half a period
    of spacing skips a slot after a late wakeup instead of sending two bursts back to back.
    """
    k = math.ceil((now + period / 2 - offset) / period)
    return offset + k * period


class MspClient:
    def __init__(self, host: str, port: int = 23, rc_rate_hz: float = 45.0, poll=DEFAULT_POLL,
                 connect_timeout: float = 5.0, stream_clock=None, send_rc=True,
                 max_in_flight_bytes: int | None = MAX_IN_FLIGHT_BYTES, send_slot: int = 0, send_slots: int = 1):
        self.host, self.port = host, port
        self.period = 1.0 / rc_rate_hz
        if send_slots < 1:
            raise ValueError("send_slots must be >= 1")
        # Hardware only: with send_slots > 1, send at send_slot * period / send_slots within each
        # cycle so several drones sharing one Wi-Fi network do not transmit at the same moment.
        self.send_slots = int(send_slots)
        self.send_offset = (int(send_slot) % self.send_slots) * self.period / self.send_slots
        self._schedule = poll_schedule(poll)
        self.poll = tuple(cmd for cmd, _, _ in self._schedule)
        self.connect_timeout = connect_timeout
        self.stream_clock = stream_clock
        self.send_rc = send_rc
        self.max_in_flight_bytes = max_in_flight_bytes
        self._rc = [1500, 1500, 1000, 1500, 1500, 1000, 1500, 1000]  # R P T Y AUX1..4 (wire order)
        self._pending = []
        self._altitude_id = None
        self._altitude_points = ()
        self._altitude_at = -float("inf")
        self._altitude_rejected_id = None
        self._lock = threading.Lock()
        self._tel = P.Telemetry()
        self._sock = None
        self._run = False
        self._threads = []
        self.rx_frames = 0
        self.disconnect_reason = None
        self.streaming = True
        self._last_timing_at = {}
        self._timing_gaps = deque(maxlen=64)
        self._tx_stalls = deque(maxlen=64)
        self._parser = P.Parser()
        self._reset_link_state()

    def _reset_link_state(self):
        self._poll_cycle = 0
        self._in_flight = deque()
        self._in_flight_bytes = 0
        self._latencies = deque()   # (received_at, request-to-reply seconds)
        self._skipped_in_row = 0
        self._unanswered_since = None  # first send after the last reply
        self._polls_skipped = 0
        self._status_sent_at = -float("inf")
        self._lost_replies = 0
        self._error_replies = 0
        self._max_latency = 0.0
        self._error_counts = Counter()
        self._consecutive_errors = Counter()
        self._unsupported = set()
        self._parser = P.Parser()

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        end = time.time() + self.connect_timeout
        last = None
        while time.time() < end:
            try:
                self._sock = socket.create_connection((self.host, self.port), timeout=2.0)
                break
            except OSError as e:
                last = e
                time.sleep(0.2)
        if self._sock is None:
            raise ConnectionError(f"cannot connect to {self.host}:{self.port}: {last}")
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock.settimeout(0.5)
        self.disconnect_reason = None
        self._last_timing_at.clear()
        self._timing_gaps.clear()
        self._tx_stalls.clear()
        self._reset_link_state()
        self._run = True
        self._threads = [threading.Thread(target=self._writer, daemon=True),
                         threading.Thread(target=self._reader, daemon=True)]
        for t in self._threads:
            t.start()
        return self

    def stop(self):
        self._run = False
        for t in self._threads:
            t.join(timeout=1.0)
        if self._sock:
            self._sock.close()
            self._sock = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *a):
        self.stop()

    # ------------------------------------------------------------------ commands
    def set_rc(self, roll=None, pitch=None, throttle=None, yaw=None, aux1=None, aux2=None, aux3=None,
               aux4=None, *, altitude_id=None, altitude_points=()):
        """Update the streamed RC channels (PWM-style 1000..2000). None keeps the current value."""
        with self._lock:
            self._altitude_id = altitude_id
            self._altitude_points = altitude_points
            if altitude_id is not None:
                self._altitude_at = time.monotonic()
            for i, v in enumerate((roll, pitch, throttle, yaw, aux1, aux2, aux3, aux4)):
                if v is not None:
                    self._rc[i] = int(max(900, min(2100, v)))

    def rc(self):
        with self._lock:
            return list(self._rc)

    def send_command(self, command: int):
        """MSP_SET_COMMAND (firmware take-off = 1, land = 2)."""
        self._queue(P.encode_set_command(command))

    def send(self, cmd: int, payload: bytes = b""):
        self._queue(P.encode(cmd, payload))

    @property
    def connected(self) -> bool:
        """True while the TCP link is up (reader/writer threads running)."""
        return self._run

    @property
    def telemetry(self) -> P.Telemetry:
        with self._lock:
            return replace(self._tel)

    @property
    def altitude_rejected_id(self):
        """Run ID of the last MSP_PLUTO_ALTITUDE_RC lease the firmware answered with an error."""
        with self._lock:
            return self._altitude_rejected_id

    def link_stats(self) -> LinkStats:
        """Snapshot of the request queue; resets the peak reply latency."""
        with self._lock:
            now = time.monotonic()
            stats = LinkStats(
                in_flight=len(self._in_flight), in_flight_bytes=self._in_flight_bytes,
                backlog_bytes=self._backlog_bytes(now), baseline_rtt_s=self._baseline_rtt(now),
                polls_skipped=self._polls_skipped, lost_replies=self._lost_replies,
                error_replies=self._error_replies, crc_errors=self._parser.crc_errors,
                max_reply_latency_s=self._max_latency, unsupported=tuple(sorted(self._unsupported)),
            )
            self._max_latency = 0.0
        return stats

    def drain_errors(self):
        """Return {command id: error replies} received since the previous call."""
        with self._lock:
            errors = dict(self._error_counts)
            self._error_counts.clear()
        return errors

    def drain_timing_gaps(self):
        """Return completed host-side send and reply gaps on the monotonic clock."""
        with self._lock:
            gaps = tuple(self._timing_gaps)
            self._timing_gaps.clear()
        return gaps

    def drain_tx_stalls(self):
        """Return TxStall breakdowns for send gaps of at least TIMING_GAP_S since the previous call."""
        with self._lock:
            stalls = tuple(self._tx_stalls)
            self._tx_stalls.clear()
        return stalls

    def _record_timing(self, channel, timestamp):
        """Record a sample while holding the client lock."""
        previous = self._last_timing_at.get(channel)
        self._last_timing_at[channel] = timestamp
        if previous is not None and timestamp - previous >= TIMING_GAP_S:
            self._timing_gaps.append((channel, previous, timestamp))

    # ------------------------------------------------------------------ request queue (client lock held)
    def _expire_requests(self, now):
        while self._in_flight and now - self._in_flight[0].sent_at > REPLY_TIMEOUT_S:
            self._in_flight_bytes -= self._in_flight.popleft().size
            self._lost_replies += 1

    def _match_reply(self, cmd, now):
        """Pop the oldest request for `cmd`; earlier requests were lost (MSP answers in order)."""
        for index, request in enumerate(self._in_flight):
            if request.cmd == cmd:
                break
        else:
            return None
        for _ in range(index):
            self._in_flight_bytes -= self._in_flight.popleft().size
            self._lost_replies += 1
        request = self._in_flight.popleft()
        self._in_flight_bytes -= request.size
        latency = now - request.sent_at
        self._max_latency = max(self._max_latency, latency)
        self._latencies.append((now, latency))
        return request

    def _baseline_rtt(self, now):
        while self._latencies and now - self._latencies[0][0] > RTT_WINDOW_S:
            self._latencies.popleft()
        return min((latency for _, latency in self._latencies), default=0.0)

    def _backlog_bytes(self, now):
        """Unanswered bytes older than the baseline reply time: what the firmware has not caught up on."""
        baseline = self._baseline_rtt(now)
        return sum(request.size for request in self._in_flight if now - request.sent_at > baseline)

    def _note_reply(self, cmd, ok, request):
        if ok:
            self._consecutive_errors.pop(cmd, None)
            return
        self._error_replies += 1
        self._error_counts[cmd] += 1
        if request is not None and request.altitude_id is not None:
            self._altitude_rejected_id = request.altitude_id
        self._consecutive_errors[cmd] += 1
        if cmd in self.poll and self._consecutive_errors[cmd] >= UNSUPPORTED_AFTER_ERRORS:
            self._unsupported.add(cmd)

    # ------------------------------------------------------------------ threads
    def _queue(self, frame: bytes):
        with self._lock:
            self._pending.append(frame)

    def _next_requests(self, now):
        """Build this cycle's requests as (frame, altitude_id) while holding the client lock."""
        requests = [(frame, None) for frame in self._pending]
        self._pending = []
        rc = list(self._rc)
        altitude_id = self._altitude_id
        altitude_fresh = altitude_id is None or now - self._altitude_at < ALTITUDE_RC_MAX_AGE_S
        includes_rc = self.streaming and self.send_rc and altitude_fresh
        if not includes_rc:
            self._last_timing_at.pop("RC TX", None)
        if not self.streaming:
            return requests, includes_rc
        if includes_rc:
            if altitude_id is None or altitude_id == self._altitude_rejected_id:
                requests.append((P.encode_raw_rc(*rc), None))
            else:
                requests.append((P.encode_altitude_rc(rc, altitude_id, self._altitude_points), altitude_id))
        if (self.max_in_flight_bytes is not None and self._skipped_in_row < MAX_SKIPPED_CYCLES
                and self._backlog_bytes(now) > self.max_in_flight_bytes):
            self._polls_skipped += 1
            self._skipped_in_row += 1
            # Skip routine telemetry only: the watchdog needs fresh STATUS replies most of all.
            if (P.MSP_STATUS in self.poll and P.MSP_STATUS not in self._unsupported
                    and now - self._status_sent_at >= STATUS_MAX_GAP_S):
                requests.append((P.encode(P.MSP_STATUS), None))
                self._status_sent_at = now
        else:
            self._skipped_in_row = 0
            cycle = self._poll_cycle
            self._poll_cycle += 1
            due = [cmd for cmd, every, phase in self._schedule
                   if cycle % every == phase and cmd not in self._unsupported]
            requests += [(P.encode(cmd), None) for cmd in due]
            if P.MSP_STATUS in due:
                self._status_sent_at = now
        return requests, includes_rc

    def _writer(self):
        clock = self.stream_clock or time.monotonic
        nxt = clock()
        slotted = self.stream_clock is None and self.send_slots > 1
        if slotted:
            time.sleep(max(0.0, next_send_slot(time.monotonic(), self.period, self.send_offset) - time.monotonic()))
        last_sent = None
        late_wake = lock_wait = 0.0    # summed since the previous send
        while self._run:
            now = clock()
            if self.stream_clock is not None and (now == 0.0 or now < nxt):
                time.sleep(0.005)
                continue
            lock_from = time.monotonic()
            with self._lock:
                queued_at = time.monotonic()
                lock_wait += queued_at - lock_from
                silent = (self.stream_clock is None and self._unanswered_since is not None
                          and queued_at - self._unanswered_since > SILENT_LINK_S)
                if not silent:
                    self._expire_requests(queued_at)
                    requests, includes_rc = self._next_requests(queued_at)
                    # Register before sending so a fast reply always finds its request.
                    for frame, altitude_id in requests:
                        self._in_flight.append(_Request(frame[4], len(frame), queued_at, altitude_id))
                        self._in_flight_bytes += len(frame)
                    if requests and self._unanswered_since is None:
                        self._unanswered_since = queued_at
            if silent:
                self._link_failed(f"no MSP reply for {SILENT_LINK_S:.1f} s")
                break
            out = b"".join(frame for frame, _ in requests)
            try:
                if out:
                    send_from = time.monotonic()
                    self._sock.sendall(out)
                    sent_at = time.monotonic()
                    with self._lock:
                        if last_sent is not None and sent_at - last_sent >= TIMING_GAP_S:
                            self._tx_stalls.append(TxStall(sent_at - last_sent, late_wake, lock_wait,
                                                           sent_at - send_from, last_sent))
                        last_sent = sent_at
                        late_wake = lock_wait = 0.0
                        self._record_timing("TCP TX", sent_at)
                        if includes_rc:
                            self._record_timing("RC TX", sent_at)
            except OSError as error:
                self._link_failed(f"TCP send failed: {error}")
                break
            if slotted:
                # Wait for this drone's next slot; a late wakeup skips slots rather than replaying them.
                now = time.monotonic()
                wake_at = next_send_slot(now, self.period, self.send_offset)
                time.sleep(max(0.0, wake_at - now))
                late_wake += max(0.0, time.monotonic() - wake_at)
            elif self.stream_clock is None:
                # Delay after each write so delayed wakeups do not replay missed polls.
                wake_at = time.monotonic() + self.period
                time.sleep(self.period)
                late_wake += max(0.0, time.monotonic() - wake_at)
            else:
                # Skip missed slots on a slow or paused simulator instead of filling the MSP queue.
                nxt = max(nxt + self.period, now + self.period / 2)

    def _reader(self):
        parser = self._parser
        while self._run:
            try:
                data = self._sock.recv(4096)
            except socket.timeout:
                continue
            except OSError as error:
                self._link_failed(f"TCP receive failed: {error}")
                break
            if not data:
                self._link_failed("TCP peer closed the connection")
                break
            for cmd, ok, payload in parser.feed(data):
                with self._lock:
                    received_at = time.monotonic()
                    self._unanswered_since = None
                    self._note_reply(cmd, ok, self._match_reply(cmd, received_at))
                    if not ok:
                        continue
                    if P.decode_into(self._tel, cmd, payload):
                        if cmd == P.MSP_ATTITUDE:
                            self._tel.attitude_received_at = received_at
                        elif cmd == P.MSP_ALTITUDE:
                            self._tel.altitude_received_at = received_at
                        elif cmd == P.MSP_RAW_IMU:
                            self._tel.imu_received_at = received_at
                            self._record_timing("IMU RX", received_at)
                        elif cmd == P.MSP_PLUTO_ALTITUDE_STATUS:
                            self._tel.altitude_status_received_at = received_at
                        elif cmd == P.MSP_STATUS:
                            self._tel.status_received_at = received_at
                            self._record_timing("STATUS RX", received_at)
                        self._tel.stamp = time.time()
                        self.rx_frames += 1

    def _link_failed(self, reason):
        with self._lock:
            if self._run:
                self.disconnect_reason = reason
                self._run = False
