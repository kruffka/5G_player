# 5g_player

**A 5G NR / NTN simulation model built on OpenAirInterface5G**

[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![Language](https://img.shields.io/badge/language-C17%20%2B%20C%2B%2B17-blue.svg)](#requirements)

5g_player simulates a 5G NR network with a satellite link. The PHY, MAC, RLC
and RRC code comes from
[OpenAirInterface5G](https://gitlab.eurecom.fr/oai/openairinterface5g), and the
nFAPI glue is based on open-nFAPI. On top of that, the project adds orbital
geometry, an NTN channel with propagation delay and link budget, adaptive
MCS, and RLC AM timers that follow the current RTT. It runs as one process,
or as separate gNB and UE processes connected over ZMQ.

## What it looks like

<p align="center">
  <img src="assets/gifs/ntn_map_3d_beams.gif" width="820"
       alt="3D NTN map with beam cells moving over the coverage area">
</p>

<p align="center"><em>The NTN map in the GUI, recorded live. Beam cells and
DL/UL labels move as the MAC beam schedule advances.</em></p>

| | |
|---|---|
| <img src="assets/screens/map_2d_two_gnb.png" width="420" alt="Flat 2D map with two gNBs"><br>Flat 2D map, two gNBs | <img src="assets/screens/ntn_metrics_tab.png" width="420" alt="NTN Metrics tab"><br>NTN Metrics tab |
| <img src="assets/screens/resource_grid_tab.png" width="420" alt="Resource Grid tab, full-buffer round-robin"><br>Resource Grid, full buffer and round robin | <img src="assets/screens/waterfall_tab.png" width="420" alt="Waterfall tab"><br>Waterfall tab, gNB PHY transmit data |

<p align="center">
  <img src="assets/screens/statistics_tab.png" width="820"
       alt="MAC scheduler statistics tab">
</p>

<p align="center"><em>The resource grid is a full-buffer round-robin run with
10 UEs at t = 5 s. Every PRB is allocated (DL 98.1 %, UL 93.3 %), and each UE
has its own colour. The statistics and NTN Metrics tabs show the per-UE
scheduler, Doppler, RTT and BLER figures. The waterfall needs a PHY-enabled
configuration.</em></p>

## Features

- The 5G NR stack: PHY, MAC, RLC (AM/UM/TM) and RRC from OAI, wired through
  nFAPI. The gNB and UE exchange FAPI messages inside the model, so MAC and RLC
  behaviour comes from the protocol code, not from a simplified model.
- NTN channel: satellite position from orbital elements, then slant range,
  elevation and RTT. The link budget (EIRP, G/T, FSPL, atmospheric loss) gives
  SINR and BLER for the selected MCS.
- Adaptive MCS keeps the first-transmission BLER inside a configured band. With
  `disable_harq`, RLC AM carries the reliability.
- RLC AM timers: `t-PollRetransmit`, `t-StatusProhibit` and `t-Reassembly` are
  derived from the ephemeris RTT, checked against the `t-PR ≥ RTT + t-SP`
  invariant, and rounded to the TS 38.331 grid.
- Per-UE metrics: SINR, BLER, RTT, `N_HARQ,req`, MCS, mean and D95 SDU delay,
  poll to STATUS latency, and `t-Reassembly` holes. The console also prints the
  `[AM timer adaptation]`, `[RLC counters]` and RLF tables.
- Reproducible runs: fixed tick order and seeded traffic. `SIM_STATS_THREAD=0`
  gives stable counters for A/B comparisons.
- Two transports: one process with local exchange, or gNB and UE split over
  ZMQ. Small exchange tests cover the transport layer.
- Optional ImGui viewer with the NTN map, resource grid, waterfall,
  constellation and statistics, a browser dashboard from `web_run`, and a
  console mode for machines without a display.

## Model scope

The model advances one slot per tick. MAC, RLC and RRC run on the OAI code, and
the gNB and UE exchange FAPI messages inside the process. The radio link is the
NTN channel model: geometry, link budget, SINR and the SINR-to-BLER mapping. It
is not an RF or waveform simulator; the OAI interface leaves room for attaching
a real PHY over ZMQ or USRP.

The same config, tick order and traffic seed reproduce the same counters. That
is what makes A/B comparisons of timer or scheduler settings meaningful.

## Requirements

- Linux, CMake 3.22 or newer, a C17 compiler for the 5G stack, a C++17 compiler
  for the simulation controller, examples and GUI, and `asn1c` in `PATH`. Pass
  `-DINSTALL_ASN1C=ON` if you want CMake to build `asn1c` for you.
- For the GUI build: GLFW 3 and OpenGL.
- The first CMake configure downloads cJSON. The GUI build also fetches ImGui
  and H3, so it needs network access.

## Build

```bash
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

Useful CMake options:

| Option | Default | Meaning |
|---|---|---|
| `ENABLE_GUI` | `ON` | Build the ImGui viewer. Set to `OFF` for a headless console build; `test_mac` then runs its command-line mode. |
| `SANITIZE_ADDRESS` | `OFF` | Build with AddressSanitizer. |
| `INSTALL_ASN1C` | `OFF` | Download and install `asn1c` from source. |
| `MAX_NUM_CCS` | `4` | Maximum number of component carriers per gNB. |
| `NFAPI_TX_TLV_WORDS` | `4096` | Size of the inline nFAPI TX TLV buffer, in 32-bit words. |

Main targets are `run_sim`, `test_mac`, `web_run` and the unit-test binaries
`test_bler`, `test_sdm`, `test_rule_lut`, `test_ul_inflight`,
`test_cell_hop_ul_gate` and `test_rlc_am`. Run the tests directly after a build:

```bash
./build/test_bler && ./build/test_sdm
```

## Quick start

```bash
./build/examples/run_sim configs/leo600_1ue_1gnb_pass_timers_q3gpp.json 60 300
```

The arguments are the config, the simulated seconds and a wall-clock timeout.
`sim_seconds` is simulated time, not wall time. The model runs as fast as the
machine allows.

The example is a LEO satellite at 600 km with one gNB and one UE. The satellite
passes with a rising elevation angle, and the RLC AM timers follow the
ephemerides. During the run the simulator prints `[UE radio quality + RLC delay]`
and `[AM timer adaptation]` once per simulated second. At the end it prints
`[RLC counters]` and the final counters.

## Examples

### test_mac

`test_mac` takes a config on the command line. With the GUI it opens the ImGui
viewer with the NTN map, resource grid, waterfall, constellation and statistics.
With a console build it reads commands and writes the log to the terminal.

```bash
cmake -S . -B build-nogui -DENABLE_GUI=OFF
cmake --build build-nogui -j"$(nproc)"
./build-nogui/examples/test_mac configs/pass_10_90_10ue_4beam_pf.json
```

Console keys: `p` pauses, `r` resumes, `s` advances one slot, `q` quits.
`1`, `0.5` and `0.25` set the simulation speed. The run starts at maximum
speed; lower speeds are easier to read.

<p align="center">
  <img src="assets/gifs/test_mac_two_configs.gif" width="860"
       alt="test_mac console: two many-UE scenarios running in parallel">
</p>

<p align="center"><em>Two console runs side by side: a 10-UE PF pass at
10–90° elevation and a 16-UE run with four beams and K_offset 14 ms. The last
frames pan through each pane's paused scrollback so the full per-UE tables fit
on screen.</em></p>

<p align="center">
  <img src="assets/gifs/test_mac_ue_stats.gif" width="860"
       alt="test_mac console: per-UE radio quality and RLC AM timer tables">
</p>

<p align="center"><em>A paused 10-UE run. The viewport moves across the
<code>[UE radio quality + RLC delay]</code> and <code>[AM timer adaptation]</code>
tables, then the run resumes with <code>r</code>.</em></p>

### web_run

```bash
./build/examples/web_run configs/pass_10_90_10ue_4beam_pf.json 8080
```

The dashboard is served at `http://127.0.0.1:8080/` and polls the simulator
through a small JSON API:

```
GET  /                 dashboard (web/index.html)
GET  /api/stats        cell and per-UE telemetry
GET  /api/state        paused / ticks / sim time / speed / target
ANY  /api/control?...  pause|resume|step|toggle|speed|target
```

The page has tabs for statistics, NTN metrics, the resource grid, the map and
the config in use. The resource grid feed needs a build with the GUI enabled.
The other tabs work in any build.

### Low-level harnesses

`examples/` also contains transport and stack probes: `test_transport`,
`test_link_hal`, `test_exchange`, `test_pdu_codec`, `test_mac2mac_zmq`,
`test_pss_search` and `test_usrp`.

## Split gNB and UE over ZMQ

In split mode the model runs in two processes and exchanges FAPI and transport
messages over ZMQ. Both processes need the same config. Start the gNB first:

```bash
# gNB process, binds to ports 5555 and 5556 by default
./build/examples/run_sim configs/leo600_1ue_1gnb_pass_timers_q3gpp.json 60 300 \
    --role gnb --transport zmq

# UE process in another terminal
./build/examples/run_sim configs/leo600_1ue_1gnb_pass_timers_q3gpp.json 60 300 \
    --role ue --transport zmq
```

Other flags: `--gnb-ip`, `--dl-port`, `--ul-port`, `--timeout-ms`. The
combination `--role both --transport zmq` is rejected, because a single process
has to use the local transport.

## Configuration

A scenario is a JSON file with two arrays, `gNBs` and `UEs`.

A gNB entry has the orbital elements (`altitude_km`, `inclination_deg`,
`raan_deg`, `arg_perigee_deg`, `mean_anomaly_deg`, `eccentricity`,
`initial_latitude`, `initial_longitude`), plus `mac_config` and `rlc_config`.
The MAC config also holds the component carriers, the beam setup
(`beam_config.num_beams`, `duration_slots`, `beam_mac_hyst_db`), the NTN delay
mode (`ntn_delay_mode`) and the ephemeris used for SIB19.

A UE entry has `latitude`, `longitude`, `mac_config`, `rlc_config` and
`channel_model` with SINR, static or dynamic mode, shadowing, and `seed`.

Frequently used keys:

| Key | Where | Meaning |
|---|---|---|
| `adaptive_mcs_dl`, `adaptive_mcs_ul` | gNB `mac_config` | Enable adaptive MCS per direction. |
| `dl_bler_lower`, `dl_bler_upper`, `ul_*` | gNB `mac_config` | Target band for first-transmission BLER. |
| `disable_harq` | gNB `mac_config` | Run without HARQ feedback; RLC AM carries reliability. |
| `max_retx_threshold` | `rlc_config` | RLC AM retransmission limit. Exhaustion raises RLF. |
| `rlf_watchdog_slots` | UE `mac_config` | Watchdog for missing DL activity, in slots. Default 8000. |
| `timer_quantum_ms` | `rlc_config` | `0.0` uses the TS 38.331 timer grid, `1.0` uses a 1 ms grid. |
| `traffic_mode` | `rlc_config` (`srb` or `drb`) | `off`, `full`, `poisson`, `pareto` or `cbr`. |
| `seed` | `channel_model`, `rlc_config` | Makes traffic and loss patterns reproducible. |
| `rtt_source` | `rlc_config` | Take RTT from the ephemeris or from measurement. |

Ready-made scenarios are in `configs/`: 38 top-level profiles plus directories
such as `beam_screen/`, `cellhop/`, `rlc_scenarios_ntn*/` and `final_f*/`.

## NTN channel and RLC AM timers

For a satellite at position r and a UE at u, the model computes the slant range,
the elevation angle ε and the propagation RTT. The link budget maps the
resulting SINR to a BLER for the current MCS. At each adaptation step the RLC AM
timers are recalculated from the ephemeris RTT:

- `t-Reassembly` and `t-PollRetransmit` follow targets derived from the RTT and
  stay inside their legal ranges.
- The model enforces `t-PollRetransmit ≥ RTT + t-StatusProhibit`.
- Values are rounded to the TS 38.331 grid, or to 1 ms when
  `timer_quantum_ms = 1.0`. A hysteresis band avoids needless reconfigurations.

The number of HARQ processes needed at elevation ε is

```
N_HARQ,req(ε) = ceil((RTT(ε) + T_proc) / T_slot) + K1
n_HARQ(ε)     = min(1, N_HARQ,max / N_HARQ,req(ε))
```

with `T_proc = 0`, `K1 = 6` slots and `N_HARQ,max = 32`. When `n_HARQ(ε) < 1`,
the scheduler waits for feedback. That limit comes from the geometry and shows
up in the per-UE table.

## Reproducible RLC AM timer scenarios

The adaptive timer campaign lives in three directories, one per traffic mode:

- `configs/rlc_scenarios_ntn/` for CBR traffic;
- `configs/rlc_scenarios_ntn_poisson/` for Poisson traffic;
- `configs/rlc_scenarios_ntn_ulff/` for a saturated uplink.

Each directory has a `MANIFEST.json` that maps a scenario number to its config
and timer values. Files ending in `_q3gpp.json` use the TS 38.331 timer grid;
`_q1ms.json` uses the 1 ms grid.

To reproduce a campaign:

```bash
mkdir -p logs
for f in configs/rlc_scenarios_ntn/*_q3gpp.json; do
  ./build/examples/run_sim "$f" > "logs/$(basename "$f" .json).log"
done
```

The `[RLC counters]` table gives retransmissions and STATUS PDU counts.
`[UE radio quality + RLC delay]` gives mean and D95 delay per elevation, and
`[AM timer adaptation]` gives the RTT and the target and applied timer values.
Traffic seeds are part of the configs, so a repeated run gives the same
counters.

## Logs and metrics

The first line (`[BUILD]`) reports the binary SHA-256, the config SHA-256, the
build timestamp and the git revision. Keep it with the log if you need to know
which build produced the numbers.

Once per simulated second the simulator prints `[UE radio quality + RLC delay]`
and `[AM timer adaptation]`. The first table has per-UE elevation, SINR, BLER,
RTT, `N_HARQ,req`, MCS, delay percentiles, poll and STATUS counters and
`t-Reassembly` holes. The second has the current and target timer values per
UE and RB.

At the end of a run you get `[RLC counters]`, the per-UE RLC delay summary and
the final statistics, followed by
`===== FINAL COUNTERS ABOVE THESE LINES =====`.

Environment variables that change a run:

| Variable | Effect |
|---|---|
| `SIM_STATS_THREAD=0` | Disable the periodic statistics thread so counters stay stable for A/B comparison. |
| `SIM_STATS_PERIOD_MS` | Statistics snapshot period when the thread is enabled. |
| `SIM_UE_THREADS=N` | Process UEs with N worker threads. |
| `SIM_ASYNC_LOG=0` | Use synchronous logging instead of the asynchronous logger. |
| `SIM_ROLE`, `SIM_TRANSPORT`, `SIM_ZMQ_*` | Split-mode role, transport and ZMQ addresses. `run_sim` sets these from its flags. |

## Repository layout

```
src/          NTN channel and orbital geometry, simulation controller, GUI
stack/        PHY/MAC/RLC/RRC from OpenAirInterface5G with NTN extensions
nfapi/        open-nFAPI and its integration with the simulator
examples/     run_sim, test_mac, web_run, and low-level harnesses
tests/        stand-alone unit tests and correctness checks
configs/      simulation scenarios (JSON)
web/          static dashboard served by web_run
assets/       textures for the NTN map, demo GIFs and screenshots
cmake/        CMake helper macros
third-party/  SIMDe and ZMQ headers
```

## License and provenance

The project code is under the Apache License 2.0; see [`LICENSE`](LICENSE).
The parts taken from OpenAirInterface5G stay under the OAI Public License 1.1
([`LICENSES/OAI-Public-License-1.1.txt`](LICENSES/OAI-Public-License-1.1.txt)).
[`NOTICE`](NOTICE) has the copyright notices, and
[`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) lists the changes made to OAI
files. The OAI snapshot is from 2025, before OAI moved to CSSL 1.0.

Third-party components: `nfapi/open-nFAPI` is Apache 2.0, `third-party/simde`
is MIT with some files under CC0-1.0, the Intel CRC and LDPC code in
`stack/phy_nr/PHY/CODING` is BSD 3-Clause, and the libzmq headers in
`third-party/zmq` are LGPL 3.0 or later with the libzmq linking exception.
Full texts are in [`LICENSES/`](LICENSES/).

The Earth textures in `assets/` are open imagery from NASA and similar
public-domain sources.

## Citation

If you use OpenAirInterface in a publication, the usual references are:

- F. Kaltenberger et al. OpenAirInterface: Democratizing innovation in the 5G
  Era. Computer Networks, 176 (2020) 107284.
  [doi:10.1016/j.comnet.2020.107284](https://doi.org/10.1016/j.comnet.2020.107284)
- N. Nikaein et al. OpenAirInterface: A Flexible Platform for 5G Research.
  ACM SIGCOMM Computer Communication Review, 44(5) (2014) 33–38.
  [doi:10.1145/2677046.2677053](https://doi.org/10.1145/2677046.2677053)
