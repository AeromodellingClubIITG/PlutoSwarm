#!/usr/bin/env python3
"""
Wi-Fi link simulator (doc 04 noise sources 1 and 8): a TCP proxy between drone_manager (ground station) and
the simulated firmware's MSP port, standing in for the drone's ESP Wi-Fi bridge.

    drone_manager --TCP--> 127.0.0.1:<listen_base+N> [this proxy] --TCP--> 127.0.0.1:<target_base+N> magis_sitl

The real link is MSP over TCP (ESP8266 <-> UART), so packets are never lost from the application's point
of view. 802.11 hides most frame loss with fast link-layer retries (a few ms); a frame that still fails
becomes a TCP retransmission STALL that also holds everything behind it (TCP is in order). Per direction,
per segment:
    release = max(previous release, arrival + delay + U(-jitter, +jitter) [+ U(mac_retry_ms) w.p. mac_retry_p]
                  [+ rto_ms w.p. loss], outage end)
Outages (both directions; interference, AP roaming) start at burst_rate_hz (per second) and last U(burst_ms).
Bytes that arrive within `coalesce_ms` of the previous ones belong to the same segment (the firmware's
115200-baud UART trickles replies out in small chunks).

Timing is WALL-CLOCK (the link is a real-time process); keep the simulation near real time (RTF ~1).
The MSP request/response rate itself comes from the unmodified ground-station client (pluto_msp).

    ros2 run pluto_sim_tools wifi_link_sim --drones 1 2 3 4 --profile nominal --seed 0
"""
import argparse
import asyncio
import random
import time

from pluto_sim_tools import noise_profile


class Link:
    def __init__(self, n, p, log_every=10.0):
        self.n = n
        self.p = p
        self.rng = random.Random(p.get("seed", n))
        self.outage_until = 0.0
        self.last_outage_check = 0.0
        self.stats = {"up_bytes": 0, "down_bytes": 0, "losses": 0, "outages": 0, "max_delay_ms": 0.0}
        self.log_every = log_every

    def schedule(self, d, now):
        """Release time for a new segment in direction d ('up' = ground->drone, 'down')."""
        p, rng = self.p, self.rng
        delay = p.get("cmd_delay_ms" if d.name == "up" else "tlm_delay_ms", 0.0)
        jit = p.get("cmd_jitter_ms" if d.name == "up" else "tlm_jitter_ms", 0.0)
        t = now + max(0.0, delay + (rng.uniform(-jit, jit) if jit else 0.0)) / 1000.0
        if p.get("mac_retry_p", 0.0) and rng.random() < p["mac_retry_p"]:
            lo, hi = p.get("mac_retry_ms", [2, 8])
            t += rng.uniform(lo, hi) / 1000.0
        if p.get("loss", 0.0) and rng.random() < p["loss"]:
            t += p.get("rto_ms", 200.0) / 1000.0
            self.stats["losses"] += 1
        rate = p.get("burst_rate_hz", 0.0)
        if rate and now >= self.outage_until:
            dt = now - self.last_outage_check if self.last_outage_check else 0.0
            if rng.random() < 1.0 - pow(2.718281828, -rate * dt):
                lo, hi = p.get("burst_ms", [100, 300])
                self.outage_until = now + rng.uniform(lo, hi) / 1000.0
                self.stats["outages"] += 1
        self.last_outage_check = now
        t = max(t, self.outage_until, d.last_release)
        self.stats["max_delay_ms"] = max(self.stats["max_delay_ms"], (t - now) * 1000.0)
        d.last_release = t
        return t


class Direction:
    def __init__(self, name, link, coalesce_ms):
        self.name = name
        self.link = link
        self.last_release = 0.0
        self.last_arrival = -1.0
        self.coalesce = coalesce_ms / 1000.0
        self.q = asyncio.Queue()

    async def pump_in(self, reader):
        while True:
            try:
                data = await reader.read(4096)
            except (ConnectionError, OSError):
                data = b""
            if not data:
                await self.q.put(None)
                return
            now = time.monotonic()
            if now - self.last_arrival <= self.coalesce and self.last_release >= now:
                t = self.last_release          # same segment: same fate
            else:
                t = self.link.schedule(self, now)
            self.last_arrival = now
            self.link.stats[f"{self.name}_bytes"] += len(data)
            await self.q.put((t, data))

    async def pump_out(self, writer):
        while True:
            item = await self.q.get()
            if item is None:
                writer.close()
                return
            t, data = item
            dt = t - time.monotonic()
            if dt > 0:
                await asyncio.sleep(dt)
            try:
                writer.write(data)
                await writer.drain()
            except (ConnectionError, OSError):
                return


async def serve_link(n, listen_port, target, params, coalesce_ms):
    link = Link(n, params)

    async def on_client(c_reader, c_writer):
        try:
            u_reader, u_writer = await asyncio.open_connection(*target)
        except OSError as e:
            print(f"[wifi_link_sim {n}] cannot reach firmware at {target}: {e}", flush=True)
            c_writer.close()
            return
        print(f"[wifi_link_sim {n}] client {c_writer.get_extra_info('peername')} <-> firmware {target[0]}:{target[1]}",
              flush=True)
        up, down = Direction("up", link, coalesce_ms), Direction("down", link, coalesce_ms)
        tasks = [asyncio.create_task(x) for x in (up.pump_in(c_reader), up.pump_out(u_writer),
                                                  down.pump_in(u_reader), down.pump_out(c_writer))]
        done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for t in pending:
            t.cancel()
        for w in (u_writer, c_writer):
            w.close()
        print(f"[wifi_link_sim {n}] connection closed", flush=True)

    server = await asyncio.start_server(on_client, "127.0.0.1", listen_port)
    print(f"[wifi_link_sim {n}] 127.0.0.1:{listen_port} -> {target[0]}:{target[1]}  delay {params.get('cmd_delay_ms', 0)}/"
          f"{params.get('tlm_delay_ms', 0)} ms +-{params.get('cmd_jitter_ms', 0)}, loss {params.get('loss', 0)}, "
          f"outages {params.get('burst_rate_hz', 0)}/s", flush=True)

    async def stats():
        while True:
            await asyncio.sleep(link.log_every)
            s = link.stats
            print(f"[wifi_link_sim {n}] up {s['up_bytes']} B, down {s['down_bytes']} B, losses {s['losses']}, "
                  f"outages {s['outages']}, max delay {s['max_delay_ms']:.0f} ms", flush=True)

    asyncio.create_task(stats())
    async with server:
        await server.serve_forever()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--drones", type=int, nargs="+", default=[1])
    ap.add_argument("--listen-base", type=int, default=5860)
    ap.add_argument("--target-base", type=int, default=5760)
    ap.add_argument("--target-host", default="127.0.0.1")
    ap.add_argument("--profile", default="nominal", help="noise profile name or path")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--coalesce-ms", type=float, default=2.0)
    a, _ = ap.parse_known_args(argv)          # ignore --ros-args when started from a launch file
    prof = noise_profile.load(a.profile)

    async def run():
        await asyncio.gather(*[
            serve_link(n, a.listen_base + n, (a.target_host, a.target_base + n),
                       noise_profile.per_drone(prof, n, a.seed)["wifi"], a.coalesce_ms) for n in a.drones])
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
