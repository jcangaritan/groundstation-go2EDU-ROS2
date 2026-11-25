# USING THE ARDUSIMPLE SIMPLERTK2B (U-BLOX ZED-F9P)

# Configuration as rover

`zed_f9p_rover.yaml` is the parameter file of the `ublox_gps_node` driver. At start-up the driver writes this configuration into the ZED-F9P (RAM layer), so the receiver behaves as an **RTK rover**: it does not act as a base station and it uses the RTCM3 corrections that `ntrip_client` publishes on `/rtcm` (ERVA caster, mountpoint `BORR00ESP0`).

| Parameter | Value | What it does |
| --- | --- | --- |
| `device` | `/dev/ttyACM0` | Serial (USB) port of the simpleRTK2B |
| `frame_id` | `gps` | Frame of the published `NavSatFix` |
| `rate` / `nav_rate` | `1.0` / `1` | Navigation solution at 1 Hz |
| `tmode3` | `0` | Time mode off: the receiver is **not** a base, so no survey-in (the upstream `zed_f9p.yaml` uses `1`, base mode) |
| `dgnss_mode` | `3` | Differential mode: RTK fixed allowed (float while ambiguities converge) |
| `gnss.gps / glonass / galileo / beidou` | `true` | Enables the four constellations. **Critical:** the driver defaults to GPS only and writes that to the receiver; without this block the F9P uses \~10 satellites instead of 25+ and RTK fixed is rare |
| `gnss.qzss` / `gnss.sbas` | `false` | QZSS is not useful in Spain; RTK does not use SBAS |
| `uart1.baudrate` | `9600` | UART1 speed |
| `uart1.in` / `uart1.out` | `32` / `0` | UART1 accepts RTCM3 input; no output |
| `inf.all` | `true` | Prints the receiver's INF messages in the log |
| `publish.all` | `true` | Publishes every supported message (`fix`, `navpvt`, `rxmrtcm`...), except `aid.hui` and `nav.posecef` |

```yaml
# ⛛ [RTK CONFIG] ZED-F9P as RTK rover: receives RTCM3 from ntrip_client via /rtcm
ublox_gps_node:
  ros__parameters:
    debug: 0
    device: /dev/ttyACM0
    frame_id: gps
    rate: 1.0
    nav_rate: 1

    tmode3: 0
    dgnss_mode: 3

    # ⛛ [CONSTELLATIONS] Satellite constellations
    gnss:
      gps: true
      glonass: true
      galileo: true
      beidou: true
      qzss: false
      sbas: false

    # ⛛ [PROTOCOL] Uart - USB
    uart1:
      baudrate: 9600
      in: 32
      out: 0

    inf: 
      all: true

    publish:
      all: true
      aid:
        hui: false

      nav:
        posecef: false

```

Add this to `~/drivers_ws/src/ublox_ros2_ardusimple/ublox_gps/config/`&#32;

Save the file there as `zed_f9p_rover.yaml`, next to the driver's own `zed_f9p.yaml` (do not overwrite that one: it is the base-station config).

- `gps.launch.py` (package `robinlab_go2`) loads it by default from this `src` path, so **no rebuild is needed** after editing it: restart the launch.
- If you load it from the `install` path instead (`ros2 run ublox_gps ublox_gps_node --ros-args --params-file $(ros2 pkg prefix ublox_gps)/share/ublox_gps/config/zed_f9p_rover.yaml`), run `colcon build --packages-select ublox_gps` after each change.
- Another file can be passed with `ros2 launch robinlab_go2 gps.launch.py ublox_params:=/path/to/file.yaml`.

**How to check it works** (outdoors, open sky): run \`python3 rtk\_check.py\` (60 s, or \`python3 rtk\_check.py 120\`) and expect \`VERDICT: OK\`. Inside the robot container, source \`/opt/ros/humble/setup.bash\` and \`\~/drivers\_ws/install/setup.bash\` first. The script, block by block:

### Python libraries

*System libraries*

```python
#!/usr/bin/env python3

import os
import statistics
import sys
import time
```

*ROS2 libraries *

```python
import rclpy
import rclpy.node
from rtcm_msgs import msg as rtcm_msg
from ublox_msgs import msg as ublox_msg
```

*Constants, with type annotations so it is clear what each one is. Carrier solution (NAV-PVT flags, bits 6-7): the carrier is the radio wave (L-band, \~1.2-1.6 GHz) that carries the satellite's codes and navigation data. Measuring its phase gives the range with millimetre precision, but with an unknown whole number of wavelengths (the integer ambiguity). The base station sends its own carrier-phase observations (RTCM); differencing them with the rover's cancels the errors both share (satellite clocks and orbits, atmosphere), so the rover can solve the ambiguity: NONE = no carrier-phase solution (code only, metres), FLOAT = ambiguities estimated as real numbers (decimetres), FIXED = resolved to integers (centimetres). *

| Carrier Solution | Value (flags bits 6-7) | Meaning |
| --- | --- | --- |
| NONE | 0 | No carrier-phase solution: position from the code only, metre precision&#32; |
| FLOAT | 1&#32; | Ambiguities estimated as real numbers, decimetre precision |
| FIXED | 2 | A phase integer solution \
provides cm precision |

```python
NAVPVT_TOPIC: str = '/ublox_gps_node/navpvt'
RTCM_TOPIC: str = '/rtcm'

# ⛛ Carrier solution
CARR_NONE = 0
CARR_FLOAT = 1
CARR_FIXED = 2
```

*Class declaration*

```python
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

```

The node only **collects** data: each callback appends one value to a list, and nothing is evaluated while it spins.

- `num_sv`: satellites used in the navigation solution.
- `carr_soln`: carrier solution, bits 6-7 of `flags` (0 none, 1 float, 2 fixed).
- `h_acc_m`: horizontal accuracy declared by the receiver, converted from mm to m.
- `rtcm_rx_s`: arrival time of each RTCM message (monotonic clock), used to find network gaps.
- `advertised()`: topics that exist right now, to fail early if the driver is not running.

*Helper functions*

```python
def percent(values: list[int], state: int) -> float:
    return 100.0 * values.count(state) / len(values) if values else 0.0


def longest_gap_s(stamps: list[float]) -> float:
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    return max(gaps) if gaps else float('inf')
```

`percent()` gives the share of epochs in one carrier-solution state. `longest_gap_s()` gives the longest time between two consecutive RTCM messages; with no messages it returns infinity, so an empty stream can never look healthy.

*Verdict rules*

```python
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
```

A pure function (no ROS inside), so it can be tested on its own with made-up lists. The rules:

| Check | FAIL | WARNING |
| --- | --- | --- |
| NAV-PVT received | none |  |
| Satellites (median) | < 15 (usually GPS-only config) | 15-19 |
| Carrier solution | never float nor fixed | float only, never fixed |
| `/rtcm` | no messages | a gap > 4 s |

*Main*

```python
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
```

In order: read the listening time (default 60 s) and warn if the DDS is not CycloneDDS; wait 1 s for discovery and stop at once if `/ublox_gps_node/navpvt` does not exist; spin for the listening time while the callbacks fill the lists; shut ROS down; print the summary; apply `evaluate()` and exit with **0 = OK, 1 = WARNING, 2 = FAIL**, so other scripts can use the result.

*Entry point*

```python
if __name__ == '__main__':
    main()
```

Runs `main()` only when the file is executed (`python3 rtk_check.py`), not when it is imported, for example by a test that only needs `evaluate()`.

## GPS Launch&#32;

Libraries from ROS2 launch

| Action (`launch.actions`) | What it does | Used in `gps.launch.py` for |
| --- | --- | --- |
| `LogInfo(msg=...)` | Prints a message in the launch output **when the action is executed**, not when the file is loaded, so it appears in order with the processes it describes. | Status and error messages, e.g. `[gps] ERROR: params file not found`, or `rtk:=false -> GPS only`. |
| `OpaqueFunction(function=f)` | Runs a Python function `f(context)` **at launch time** and adds the actions it returns. Inside it, `LaunchConfiguration('x').perform(context)` gives an argument's value as a plain string, so normal Python (`if`, `os.path.isfile`, `os.environ`) can decide what to launch. | `_build()`: reads the arguments, checks the yaml exists and `NTRIP_USER` / `NTRIP_PASS` are set, and adds `ntrip_client` only when `rtk:=true`. |
| `Shutdown(reason=...)` | Ends the **whole launch**: every process it started receives SIGINT, then SIGTERM if it does not stop. `reason` is printed in the log. | Stopping at once when the yaml is missing or the NTRIP credentials are not set, instead of starting a half-working system. |

```python
import os
import sys

import launch
import launch.actions
import launch.substitutions
import launch_ros.actions

sys.path.insert(
0,
os.path.dirname(os.path.abspath(__file__))
)

# E402 (import not at top of file) is expected: _chain is found through the sys.path line above
import _chain as C # noqa: E402

```

Launch arguments (default value in brackets):

- **`ublox_params`** (`zed_f9p_rover.yaml` in `drivers_ws/src`): parameter file of `ublox_gps_node`; it configures the ZED-F9P as an RTK rover.
- **`rtk`** (`true`): starts `ntrip_client` to receive RTCM3 corrections from the caster. `false` runs the GPS alone, without corrections. Needs `NTRIP_USER` and `NTRIP_PASS` exported.
- **`host`** (`icverva2.icv.gva.es`): hostname of the NTRIP caster, without `http://`. ERVA network of the Institut Cartogràfic Valencià.
- **`port`** (`2101`): TCP port of the caster. 2101 is the standard NTRIP port.
- **`mountpoint`** (`BORR00ESP0`): correction stream on the caster. Borriol reference station, RTCM 3.2, GPS + GLONASS + Galileo + BeiDou, about 9 km from the UJI. The closer the station, the better the RTK.
- **`t_gps`** (`30` s): maximum wait for the driver to advertise `/ublox_gps_node/navpvt`. If exceeded, the whole launch stops.
- **`t_rtcm`** (`30` s): maximum wait for the first `/rtcm` message. If exceeded, only a warning: the GPS keeps running and `ntrip_client` keeps retrying.

```python
DEFAULT_PARAMS = os.path.expanduser(
    '~/drivers_ws/src/ublox_ros2_ardusimple/ublox_gps/config/zed_f9p_rover.yaml')

# name: (default value, description shown by --show-args)
ARGS = {
    'ublox_params': (DEFAULT_PARAMS,        'rover yaml for ublox_gps_node'),
    'rtk':          ('true',                'start ntrip_client (needs NTRIP_USER / NTRIP_PASS)'),
    'host':         ('icverva2.icv.gva.es', 'NTRIP caster (ERVA)'),
    'port':         ('2101',                'NTRIP port'),
    'mountpoint':   ('BORR00ESP0',          'Borriol station, RTCM 3.2, GPS+GLO+GAL+BDS'),
    't_gps':        ('30',                  'max seconds waiting for the u-blox driver'),
    't_rtcm':       ('30',                  'max seconds waiting for the first /rtcm message'),
}
```

*Building the launch at start-up*

```python
def _build(context):
    c = {k: launch.substitutions.LaunchConfiguration(k).perform(context) for k in ARGS}
    if not os.path.isfile(c['ublox_params']):
        return [launch.actions.LogInfo(msg='[gps] ERROR: params file not found: ' + c['ublox_params']),
                launch.actions.Shutdown(reason='ublox params not found')]

    # Step 1: the receiver driver (critical)
    steps = [dict(
        name='u-blox ZED-F9P driver',
        main=launch_ros.actions.Node(
            package='ublox_gps', executable='ublox_gps_node', name='ublox_gps_node',
            output='screen', parameters=[c['ublox_params']]),
        gate=C.gate(C.topic_exists('/ublox_gps_node/navpvt', c['t_gps'])))]

    pre = []
    if c['rtk'].lower() in ('true', '1', 'yes'):
        user, pwd = os.environ.get('NTRIP_USER', ''), os.environ.get('NTRIP_PASS', '')
        if not user or not pwd:
            return [launch.actions.LogInfo(
                        msg='[gps] ERROR: export NTRIP_USER and NTRIP_PASS first (or use rtk:=false).'),
                    launch.actions.Shutdown(reason='missing NTRIP credentials')]

        # Step 2: the corrections client (non-critical, restarts itself)
        steps.append(dict(
            name='NTRIP corrections', critical=False, watch=False,   # respawn handles its exits
            main=launch_ros.actions.Node(
                package='ntrip_client', executable='ntrip_ros.py', name='ntrip_client', output='screen',
                respawn=True, respawn_delay=5.0,                   # also covers "no network at start"
                parameters=[{
                    'host': c['host'], 'port': int(c['port']), 'mountpoint': c['mountpoint'],
                    'ntrip_version': 'Ntrip/2.0', 'authenticate': True,
                    'username': user, 'password': pwd, 'ssl': False,
                    'rtcm_message_package': 'rtcm_msgs',           # ublox_gps expects rtcm_msgs
                    'rtcm_frame_id': 'odom',
                    'reconnect_attempt_max': 1000000, 'reconnect_attempt_wait_seconds': 5,
                    'rtcm_timeout_seconds': 4}]),
            gate=C.gate(C.topic_has_data('/rtcm', c['t_rtcm']))))
    else:
        pre.append(launch.actions.LogInfo(msg='[gps] rtk:=false -> GPS only, no corrections.'))

    return pre + C.chain('gps', steps, 1.0,
                         'ready. RTK state: ros2 topic echo /ublox_gps_node/navpvt --field flags '
                         '(67 = float, 131 = fixed; carrSoln is bits 6-7 of flags)')
```

`_build()` runs inside `OpaqueFunction`, at launch time, so the arguments are plain strings and normal Python decides what to start. In order:

1. **Reads every argument** of `ARGS` as a string (`c['rtk']`, `c['port']`...).
2. **Checks the yaml exists.** If not: error message and `Shutdown`, nothing is started.
3. **Step 1, the driver** (`ublox_gps_node`, critical). Its gate only requires `/ublox_gps_node/navpvt` to be **advertised**, not to carry a fix: indoors there is no fix and that is not an error.
4. **Step 2, the corrections** (only with `rtk:=true`). Without `NTRIP_USER` / `NTRIP_PASS` the launch stops. Otherwise `ntrip_client` starts after the driver is ready, and its gate waits for data on `/rtcm`; it is **non-critical**: if no correction arrives within `t_rtcm`, only a warning is printed.
5. **`C.chain()`** (from `_chain.py`) turns the steps into the sequence: start step 1, wait for its gate, then start step 2; stop everything if a critical step fails or dies.

Parameters passed to `ntrip_client`:

| Parameter | Value | Why |
| --- | --- | --- |
| `host` / `port` / `mountpoint` | from the launch arguments | caster and correction stream |
| `ntrip_version` | `Ntrip/2.0` | protocol version accepted by the ERVA caster |
| `authenticate`, `username`, `password` | `True`, from the environment | ERVA account; never written in the file |
| `rtcm_message_package` | `rtcm_msgs` | **critical**: the client defaults to `mavros_msgs`, which `ublox_gps_node` does not read |
| `reconnect_attempt_max` | `1000000` | the default (10, about 50 s) kills the node on a network drop |
| `reconnect_attempt_wait_seconds` | `5` | wait between reconnection attempts |
| `rtcm_timeout_seconds` | `4` | seconds without RTCM before reconnecting |
| `respawn=True`, `respawn_delay=5.0` |  | relaunches the node if it still exits, including when there is no network at start |

*Entry point*

```python
def generate_launch_description():
    return launch.LaunchDescription(
        [launch.actions.DeclareLaunchArgument(k, default_value=v, description=d)
         for k, (v, d) in ARGS.items()]
        + C.dds_env()
        + [launch.actions.OpaqueFunction(function=_build)])
```

The function `ros2 launch` calls. It declares every argument of `ARGS` (that is what `--show-args` lists), forces CycloneDDS with `C.dds_env()` (a `docker exec` shell does not inherit the entrypoint's variables), and leaves the real work to `_build()`.

*Usage*

```bash
export NTRIP_USER=...  NTRIP_PASS=...                        # never in a file that goes to git
ros2 launch robinlab_go2 gps.launch.py                        # driver + corrections
ros2 launch robinlab_go2 gps.launch.py rtk:=false             # GPS only
ros2 launch robinlab_go2 gps.launch.py mountpoint:=BORR3M     # another stream
ros2 launch robinlab_go2 gps.launch.py --show-args            # list the arguments
```

Expected output, in order: `[gps] starting: u-blox ZED-F9P driver`, `[gps] OK: u-blox ZED-F9P driver`, `[gps] starting: NTRIP corrections`, `[gps] OK: NTRIP corrections`, `[gps] ready...`. Then run `python3 rtk_check.py` to confirm the RTK state.

*When something fails*

| Message | Cause | What to do |
| --- | --- | --- |
| `params file not found` | wrong `ublox_params` path | check the yaml is in `ublox_gps/config/` |
| `export NTRIP_USER and NTRIP_PASS first` | credentials not exported in this shell | export them, or `rtk:=false` |
| `gate: topic /ublox_gps_node/navpvt not advertised` | driver did not start (USB, port busy) | check `/dev/ttyACM0` and that no other process uses it |
| `WARNING: NTRIP corrections not ready` | no internet or caster unreachable | check the network; the client keeps retrying on its own |
