# navaid-sim-bridge

Aircraft pose → JSON over HTTP. Two interchangeable backends for **X-Plane 12** that expose the same `GET http://<host>:2020/` endpoint, designed to feed [NavAid](https://navaid.supino.org/) and the [cvfr-map](https://msupino.github.io/cvfr-map/) iPad/web moving-map app (or anything else that wants live aircraft state on a LAN). It can also take changes from NavAid's instructor station (see [Control API](#control-api-instructor-station)).

> **Formerly `cvfr-bridge`.** The plugin is now `navaid-sim-bridge.xpl`, the Python bridge
> `navaid-sim-bridge.py` and the fake `navaid-sim-fake.py`; the wire format and port are unchanged.
> Upgrading the plugin: delete the old `Resources/plugins/cvfr-bridge/` folder (or untick it in
> XLauncher), or both plugins will try to listen on port 2020.

```bash
$ curl http://localhost:2020/
{"latitude":32.0055,"longitude":34.8854,"altitude":135,"heading":4.6,
 "variation":4.7,"pitch":-1.20,"roll":0.45,"ias":102.5,"vsi":0,
 "wind_dir":270,"wind_speed":8.5,"qnh":29.92,"sim_ready":true}
```

## Two backends, same wire format

| | [`c/`](c) — X-Plane plugin | [`python/`](python) — UDP bridge |
|---|---|---|
| What it is | `navaid-sim-bridge.xpl` loaded inside X-Plane | `navaid-sim-bridge.py` external Python script |
| Update rate | 10 Hz (flight-loop) | 5 Hz (UDP RPOS+RREF poll) |
| Latency to client | ~50 ms | ~250 ms |
| Process model | Lives inside X-Plane, no separate program | Separate `python3` process |
| Setup | Build once, drop into `Resources/plugins/` | Just `python3 navaid-sim-bridge.py` |
| Auto start/stop | Yes, with X-Plane | Manual or via launcher script |
| Portability | macOS arm64+x86_64 / Linux / Windows (build per-platform) | Anywhere with Python 3.10+ |
| Code size | ~310 LOC C | ~250 LOC Python |
| External deps | X-Plane SDK (build only) | None (stdlib only) |
| Network access | Direct dataref reads, no network needed | UDP to `localhost:49000` (or remote X-Plane) |
| Original use case | Local sim on the same Mac | Remote sim, plugin-restricted environments |

**The wire format is identical.** Switching backends doesn't require any client-side change. Both backends derive their field list, types, and LLBG fallback values from a single source of truth — see [Schema-driven architecture](#schema-driven-architecture) below.

## JSON schema (both backends)

| field | unit | meaning |
|---|---|---|
| `latitude` | deg WGS84 | aircraft position |
| `longitude` | deg WGS84 | |
| `altitude` | feet MSL | |
| `heading` | deg magnetic | what the compass shows |
| `variation` | deg | magnetic variation, E positive |
| `pitch` | deg | nose-up positive |
| `roll` | deg | right-wing-down positive |
| `ias` | knots | indicated airspeed |
| `vsi` | fpm | vertical speed |
| `wind_dir` | deg magnetic | surface wind direction (FROM) |
| `wind_speed` | kt | surface wind speed |
| `qnh` | inHg | altimeter setting |
| `sim_ready` | bool | `false` when sim hasn't placed the aircraft yet (`lat==lon==0`) |
| `speed_factor` | multiplier | how much faster than real time the reporting clock is running (`1` = real time). Always `1` from a real backend — only `tools/navaid-sim-fake.py --speed-factor` reports anything else. A client timing something against wall-clock time (not a fresh fix every poll) needs this to scale that timing to match. |

When `sim_ready: false`, position falls back to LLBG (Ben Gurion) so the iPad map shows something sensible at startup.

## Control API (instructor station)

Besides reading the pose, a client can change the simulator: put the aircraft somewhere, set the
weather or the time, fail a system, or clear it all. NavAid's instructor station uses this.

**It is off until you allow it**, because anyone on the network can reach the port:

- C plugin: tick **Plugins > navaid-sim-bridge > Allow NavAid to control the sim** in X-Plane. The tick
  is kept across runs (`Output/preferences/navaid-sim-bridge.prf`).
- Python bridge: start it with `--allow-control`.
- Fake: allowed by default; `--deny-control` to test the refusal.

### `GET /control`

What this bridge can change and what is changed now:

```json
{"control": true, "api": 1, "backend": "plugin",
 "caps": {"place": true, "airport": true, "weather": true, "time": true,
          "fail": ["engine", "vacuum", "pitot", "static", "gps", "radios", "electrical"]},
 "failed": ["vacuum"], "weather": true, "zulu_sec": 43200}
```

A bridge from before this API answers `/control` with the pose (no `control` key), so a client
can tell the user to update.

### `POST /control`

One JSON command per request (`Content-Type: text/plain` keeps browsers from preflighting; the
bridge answers `OPTIONS` with CORS and `Access-Control-Allow-Private-Network: true` anyway):

| `op` | Fields | What it does |
| --- | --- | --- |
| `place` | `lat`, `lon`, `alt_ft`, `hdg_true`, `kt` | Puts the aircraft there, flying (`XPLMPlaceUserAtLocation`) |
| `airport` | `icao` | On the runway at that airport (`XPLMPlaceUserAtAirport`) |
| `weather` | `wind_dir_true`, `wind_kt`, `gust_kt`, `vis_m`, `qnh_hpa`, `temp_c`, `cloud_cover` (0–1), `cloud_base_ft`, `cloud_top_ft`, `radius_nm` | Sets the weather around the aircraft (X-Plane 12.3+ weather API), at once; the plugin then runs `sim/operation/regen_weather` so the clouds are redrawn instead of building up over minutes |
| `time` | `zulu_sec`, optional `day` | Sets the time of day |
| `fail` | `item`, `on` | Fails (`on: true`) or restores one of `caps.fail` |
| `reset` | — | Restores every failure and takes the bridge's weather away |

Answers: `200 {"ok":true}`; `400` bad request; `403` control is off; `404` unknown path;
`501` this backend can't (`{"error":"unsupported"}`); `503` busy.

What each backend can do:

| | C plugin | Python bridge | Fake |
| --- | --- | --- | --- |
| place / airport | yes | no | place (flies on from the point) |
| weather | X-Plane 12.3+ | no | wind and QNH in the pose |
| time | yes | yes (UDP `DREF`) | yes |
| fail | the items X-Plane has (checked at load) | yes (UDP `DREF`) | yes |

The C plugin's control code is tested without the SDK: `c/test/run.sh` builds `plugin.c`
against stub headers and a stand-in X-Plane and checks every command over real HTTP.

## Which backend should you use?

Decision tree:

```
Are you running X-Plane locally on the same machine as the bridge?
├── YES  → use c/ (the plugin) - lower latency, auto-start/stop, no separate process
│
└── NO   → use python/ (the script) - works over the network, no install on the X-Plane host
                                       Set XP_HOST in navaid-sim-bridge.py to the sim's IP.
```

For the typical "Mac + X-Plane on the same machine" setup, the C plugin is the better default. The Python bridge stays useful for:
- Talking to a remote X-Plane on another machine (set `XP_HOST` in the script)
- Environments where you can't install plugins (some shared-rig setups)
- Quick experiments without rebuilding
- Other sims that speak the X-Plane UDP protocol via a shim

## Quick start: C plugin (preferred)

```bash
cd c/
./build.sh
# → installs to ~/Library/Application Support/XPlaneLauncher/Plugins/navaid-sim-bridge/
#   (or legacy ~/XPlane-Plugins-Available/) if you use XLauncher,
#   otherwise into X-Plane 12/Resources/plugins/navaid-sim-bridge/
```

Launch X-Plane. The plugin auto-starts on port 2020. See [`c/README.md`](c/README.md) for build details, datarefs, and architecture.

## Quick start: Python script (fallback)

```bash
cd python/
python3 navaid-sim-bridge.py
# → NavAid sim bridge
# →   iPad/browser IP : 192.168.1.42
# →   Listening on    : http://192.168.1.42:2020
# →   X-Plane         : 127.0.0.1:49000 (waiting for RPOS/RREF)
```

In X-Plane: `Settings → Network → Receive External Datarefs` must be enabled (default port `49000`). See [`python/README.md`](python/README.md) for remote-sim setup, schema details, and the `RPOS` vs `RREF` protocol breakdown.

## Develop the web UI without X-Plane

[`tools/navaid-sim-fake.py`](tools/navaid-sim-fake.py) is a dev-only "third backend" that serves the same JSON shape on the same port (`2020`) as the real backends, but with no X-Plane and no UDP. Use it to develop the [cvfr-map](https://msupino.github.io/cvfr-map/) web UI, tweak gauges, demo the page, or feed NavAid's own "Connect to simulator" (it polls this exact port/shape too) for testing in-flight features without a real flight. It reads `schema.json` for the port, field order, and fallbacks, so new schema fields appear in its output automatically.

By default it flies a real planned route — [`tools/routes/LLHZ-to-LLHA.json`](tools/routes/LLHZ-to-LLHA.json), a NavAid route export — straight legs at each leg's own planned altitude and speed, looping back to the start once it reaches the end:

```bash
python3 tools/navaid-sim-fake.py
# → navaid-sim-bridge / fake (dev simulator)
# →   serving : http://0.0.0.0:2020/
# →   route   : tools/routes/LLHZ-to-LLHA.json (LLHZ -> BAZRA -> DEROR -> ... -> LLHA)
# →   flight  : 46.2 nm, 31 min/lap, loops indefinitely -- per-leg altitude/speed from the route
```

`--route PATH` flies a different route (any NavAid route export — Save/Load route in the app, or the Route Library's export). `--figure-eight` goes back to the original synthetic pattern (two rate-1 loops over LLBG, 240 s/cycle, level at 2500 ft, 90 KIAS) instead of flying a route at all.

`--reverse` (route mode only): after the last waypoint, fly the same route backwards to the first before looping — "there and back" instead of teleporting straight back to the start. The reversed leg between two waypoints uses that leg's `outboundAltitude` — the altitude *departing* a point, flying forward, is the altitude *arriving* at that same point, flying in reverse — and a freshly-computed reciprocal bearing (not just the forward heading + 180, which only exactly matches on a rhumb line).

`--wind-dir DEG --wind-speed KT` reports a constant surface wind (both fields, `wind_dir`/`wind_speed`) instead of the schema's 0/0 fallback — a CLI flag, not part of the route JSON: the route is a flight plan (waypoints + per-leg altitude/speed), wind is a session-level condition, not something a specific route should carry with it. In route mode it does more than just get reported: the simulated aircraft actually **drifts** with it. `heading` stays the leg's own planned bearing — the compass reading of a pilot holding that heading and never correcting for wind — while `latitude`/`longitude` follow the *resultant* ground track that heading actually produces through the wind, which is off the plotted line whenever there's a crosswind component. That's what gives NavAid's own drift-off-course alert something real to detect; a wind-corrected/on-track position never would.

`--speed-factor N` scales the simulated clock (5 = fly 5x faster than real time) without changing how often a client polls — useful for covering a whole route, or waiting out the drift alert's 2-minute check, much sooner than real time would allow.

Then point the cvfr-map page at `http://localhost:2020/` as usual. The fake is a development tool only — it's intentionally not listed in the [Two backends, same wire format](#two-backends-same-wire-format) table above.

## Schema-driven architecture

Both backends consume **[`schema.json`](schema.json)** at the repo root as the single source of truth for the JSON wire format. Add, remove, or rename a field there and both backends pick it up:

```
schema.json (canonical, hand-edited)
├──► python/navaid-sim-bridge.py    (X-Plane UDP backend)
│      derives:
│        - the LLBG fallback dict
│        - the RREF dataref subscriptions
│        - the JSON serialization order
│
├──► tools/gen_c_schema.py  ─►  c/schema.h  ─►  c/plugin.c  (X-Plane plugin backend)
│      generates (CMake custom_command, before compile):
│        ├── BRIDGE_PORT, BRIDGE_SCHEMA_VERSION
│        ├── BRIDGE_FIELD_<NAME>          string-literal field names
│        ├── BRIDGE_FORMAT_<NAME>         per-field printf format
│        ├── BRIDGE_FALLBACK_<NAME>       LLBG fallback constants
│        └── BRIDGE_JSON_TEMPLATE         single printf template for JSON body
│
└──► tools/navaid-sim-fake.py       (dev simulator, no X-Plane required)
       reads schema.json at startup; every field initialised from its
       fallback, then a synthetic orbit overlays the moving fields.
```

`c/schema.h` is `.gitignore`d — every clean build regenerates it from `schema.json` so what's in the binary always matches the canonical source. To verify the generator output without compiling:

```bash
python3 tools/gen_c_schema.py --schema schema.json --output /tmp/schema.h
cat /tmp/schema.h
```

When you change `schema.json`:

1. Run `c/build.sh` — picks up changes via CMake's dependency tracking.
2. Restart the Python script — re-reads `schema.json` at startup.
3. Update the README's [JSON schema](#json-schema-both-backends) field table to match (this is the only doc that's hand-maintained).

The one bit of manual coupling that survives codegen is the **argument list to `snprintf` in `c/plugin.c`'s `format_json()`**: if you reorder fields in `schema.json`, you must also reorder the snprintf args to match the new template's positional argument order. The template itself regenerates correctly; only the argument values have no codegen.

## Relation to the original cvfr-map server

[cvfr-map](https://arielbider.github.io/cvfr-map/) by Ariel Bider ships with its **own** backend server — a Windows-only, PyInstaller-bundled `.exe` that reads aircraft state from **Microsoft Flight Simulator** (and FSX / Prepar3D) via FSUIPC and serves the same JSON shape on the same port. **That server is the right choice for MSFS users on Windows; this repo doesn't replace it.**

This repo is a **sibling implementation for X-Plane**: same wire format and same iPad/web client, but reading from X-Plane's UDP API (Python flavor) or its plugin SDK (C flavor) instead of FSUIPC. The two backends pair this way:

| If you fly | Use |
|---|---|
| MSFS / FSX / P3D on Windows | [Bider's original cvfr-map server](https://arielbider.github.io/cvfr-map/cvfr-map/server/CVFRMAP-SERVER.zip) |
| X-Plane 12 (any platform) | this repo (`c/` for local sim, `python/` for remote/no-plugin) |

Both speak the same JSON to the same iPad/web cvfr-map app, so users can switch sims without re-configuring the client.

## License

MIT — see [LICENSE](LICENSE).
