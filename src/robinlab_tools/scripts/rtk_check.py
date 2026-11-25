#!/usr/bin/env python3
"""rtk_check.py - quick go/no-go check of the RTK chain before a field run.

    python3 rtk_check.py          # listen 60 s
    python3 rtk_check.py 120      # listen 120 s

Needs: ublox_gps_node (+ ntrip_client) running, workspace sourced.
Exit code: 0 = OK (RTK fixed seen, enough satellites, corrections flowing)
           1 = WARNING (works but degraded)
           2 = FAIL

Style: every external name is used with its full module path (like rclcpp::Node in C++),
and every function has type annotations, so pyright/basedpyright can check compatibility.
"""
import os
import statistics
import sys
import time

import rclpy
import rclpy.node
from rtcm_msgs import msg as rtcm_msg      # rtcm_msg.Message
from ublox_msgs import msg as ublox_msg    # ublox_msg.NavPVT

NAVPVT_TOPIC: str = '/ublox_gps_node/navpvt'
RTCM_TOPIC: str = '/rtcm'

CARR_NONE, CARR_FLOAT, CARR_FIXED = 0, 1, 2   # NAV-PVT flags bits 6-7 (carrier solution)


class RtkCheck(rclpy.node.Node):
    """Collects NAV-PVT and RTCM statistics while it spins."""

    def __init__(self) -> None:
        super().__init__('rtk_check')
        self.num_sv: list[int] = []
        self.carr_soln: list[int] = []
        self.h_acc_m: list[float] = []
        self.rtcm_rx_s: list[float] = []      # monotonic receive times
        self.create_subscription(ublox_msg.NavPVT, NAVPVT_TOPIC, self.on_navpvt, 10)
        self.create_subscription(rtcm_msg.Message, RTCM_TOPIC, self.on_rtcm, 50)

    def on_navpvt(self, m: ublox_msg.NavPVT) -> None:
        self.num_sv.append(int(m.num_sv))
        self.carr_soln.append((int(m.flags) >> 6) & 3)
        self.h_acc_m.append(m.h_acc / 1000.0)   # mm -> m

    def on_rtcm(self, _m: rtcm_msg.Message) -> None:
        self.rtcm_rx_s.append(time.monotonic())

    def advertised(self) -> set[str]:
        return {name for name, _types in self.get_topic_names_and_types()}


def percent(values: list[int], state: int) -> float:
    return 100.0 * values.count(state) / len(values) if values else 0.0


def longest_gap_s(stamps: list[float]) -> float:
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    return max(gaps) if gaps else float('inf')


def evaluate(num_sv: list[int], carr: list[int], rtcm_rx_s: list[float]) -> tuple[list[str], list[str]]:
    """Returns (fails, warnings)."""
    fails: list[str] = []
    warns: list[str] = []
    if not num_sv:
        fails.append('no NAV-PVT received')
    else:
        med_sv = statistics.median(num_sv)
        if med_sv < 15:
            fails.append('few satellites: check gnss.* in the yaml (GPS only?) and the antenna')
        elif med_sv < 20:
            warns.append('fewer than 20 satellites: partial sky or not all constellations')
        if percent(carr, CARR_FIXED) == 0.0 and percent(carr, CARR_FLOAT) == 0.0:
            fails.append('no RTK solution at all (corrections not used)')
        elif percent(carr, CARR_FIXED) == 0.0:
            warns.append('only float: give it more time, open sky, check the antenna')
    if not rtcm_rx_s:
        fails.append('no /rtcm messages: ntrip_client or network down')
    elif longest_gap_s(rtcm_rx_s) > 4.0:
        warns.append(f'/rtcm gap of {longest_gap_s(rtcm_rx_s):.1f} s: unstable network')
    return fails, warns


def main() -> None:
    duration_s: float = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rmw: str = os.environ.get('RMW_IMPLEMENTATION', 'unset')
    if rmw != 'rmw_cyclonedds_cpp':
        print(f'WARNING: RMW_IMPLEMENTATION={rmw}')

    rclpy.init()
    node = RtkCheck()

    time.sleep(1.0)                              # let DDS discovery settle
    topics: set[str] = node.advertised()
    if NAVPVT_TOPIC not in topics:
        print(f'FAIL: {NAVPVT_TOPIC} not advertised: is ublox_gps_node running?')
        sys.exit(2)
    if RTCM_TOPIC not in topics:
        print(f'WARNING: {RTCM_TOPIC} not advertised: is ntrip_client running?')

    print(f'Listening {duration_s:.0f} s on {NAVPVT_TOPIC} and {RTCM_TOPIC} ...')
    end: float = time.monotonic() + duration_s
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)

    num_sv, carr, h_acc_m, rtcm_rx_s = node.num_sv, node.carr_soln, node.h_acc_m, node.rtcm_rx_s
    node.destroy_node()
    rclpy.shutdown()

    print(f'\nNAV-PVT messages : {len(num_sv)}')
    if num_sv:
        print(f'Satellites used  : median {statistics.median(num_sv):.0f}  '
              f'min {min(num_sv)}  max {max(num_sv)}')
        print(f'RTK state        : fixed {percent(carr, CARR_FIXED):.0f}%  '
              f'float {percent(carr, CARR_FLOAT):.0f}%  none {percent(carr, CARR_NONE):.0f}%')
        print(f'h_acc            : median {statistics.median(h_acc_m):.3f} m  (last {h_acc_m[-1]:.3f} m)')
    print(f'/rtcm            : {len(rtcm_rx_s)} msgs, {len(rtcm_rx_s) / duration_s:.1f} msg/s, '
          f'longest gap {longest_gap_s(rtcm_rx_s):.1f} s')

    fails, warns = evaluate(num_sv, carr, rtcm_rx_s)
    for f in fails:
        print('FAIL   :', f)
    for w in warns:
        print('WARNING:', w)
    print('VERDICT:', 'FAIL' if fails else ('WARNING' if warns else 'OK'))
    sys.exit(2 if fails else (1 if warns else 0))


if __name__ == '__main__':
    main()
