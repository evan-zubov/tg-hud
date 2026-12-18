# TinkerGlass HUD — Pitch Ladder (`evan_zubov_hud`)

A standalone [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) mod: an
aircraft-referenced, HUD-style pitch ladder drawn over DJI Goggles 3 video.

The mod is ported from the built-in `pitch_ladder` mod in
[tinkerglass](https://github.com/tinkerglass-org/tinkerglass) into a standalone repository
following [tinkerglass-mod-template](https://github.com/tinkerglass-org/tinkerglass-mod-template).
Its mod ID is `evan_zubov_hud` (the `<owner>_<name>` convention for third-party
mods avoids colliding with the built-in `pitch_ladder` mod).

## What it does

- Draws a HUD-style pitch ladder in the selected OSD colour (default white): horizon line,
  10° pitch rungs above and below it (dashed below the horizon), claws at the inner ends,
  degree labels outside, and the fixed flight-path/waterline symbol in the middle.
- Adds vertical side bars for battery (left, from pack voltage 2.5–4.2 V) and throttle stick
  (right) as percentages, shifting from the selected colour to red as the battery empties or
  the throttle nears full.
- **Flight-OSD tint at plugin level:** the `color` setting selects `green` (`#38FF7A`),
  `orange` (`#FF9A28`) or `white` (DJI's white). The plugin applies it to its own HUD and
  interposes `EwLoadResource` to recolour DJI's original flight-controller OSD atlases
  (`MxDisplayPort{BF,INAV}{HD,Auto}Font`) on the fly; changing the setting live reloads the
  DisplayPort view. White passes DJI's atlases through untouched. Don't combine with another
  mod that interposes `EwLoadResource`/`DuDisplayPortView_onConfigChanged` for the same OSD
  atlases (e.g. a modified OSD Fonts build) — only one plugin should own that hook.
  The goggles' own corner readouts (`DuFontOSDFontSize*`, e.g. battery/timer) use 8-bit
  alpha-coverage glyphs without a palette and stay DJI's white; tinting those needs a
  separate text-draw hook.
- Default `Aircraft` attitude reads the flight controller's exact pitch and roll from the
  OSD inside DJI's process (turn on the pitch and roll readouts in the Betaflight/INAV OSD
  layout); nothing is sent on the bus and DJI's head tracking keeps working. `Head` mode
  uses the goggles' own IMU from `core.hub` for aircraft whose OSD has no such readout.
- Detects the connected camera (O4 Air Unit `140` / O4 Air Unit Pro `141`, from DJI's own UI
  value binding) and the selected live-view aspect ratio (`16:9` / `4:3`, from the camera's
  Video Ratio binding), then scales the ladder with the matching vertical FOV and shifts it
  for camera uptilt. The projection table is:

  | Camera | Aspect | Horizontal FOV | Vertical FOV |
  |---|---|---|---|
  | O4 | 16:9 | 110.4° | 78.0° |
  | O4 | 4:3 | 110.4° | 94.4° |
  | O4 Pro | 16:9 | 151.5° | 131.3° |
  | O4 Pro | 4:3 | 151.5° | 142.5° |
  | fallback (unknown camera/aspect) | 16:9 | 110.4° | 78.0° |

  The 16:9 values are the Flight Path Vector presets. A 4:3 frame uses the full sensor height
  at the same horizontal FOV, so `tan(v43/2) = 4/3 · tan(v169/2)`. For an unknown camera the
  O4 row is used; an unknown aspect assumes 16:9; if both are unknown the fallback is O4 16:9.
  The selection is live: switching Aspect Ratio in DJI's camera settings updates the ladder
  within half a second.
- Degree labels use the goggles' own OSD font through Embedded Wizard, falling back to
  built-in seven-segment vector digits. Colour matching with the flight controller's OSD is
  intentionally not coupled to other mods for now.

The overlay renders one frame per new UI frame (tracking `core.display`'s `frames()` counter),
so the card advances in step with the goggles' GUI instead of beating against it with a
free-running timer; if the UI is idle for 250 ms it publishes one card anyway, and without
the frame counter it falls back to the `frame_ms = 16` timer. The pitch/roll attitude is
linearly interpolated between source updates (OSD readout or head-IMU samples) and then
filtered with a One Euro filter (`min_cutoff = 0.6` Hz at rest, `beta = 0.02` Hz per deg/s of
angular rate, `d_cutoff = 1.0` Hz on the speed estimate) so noise is suppressed at rest while
fast maneuvers pass with little lag. The filter runs on a fixed tick grid at the panel's
actual refresh rate, read from `/proc/display/timing` (e.g. 59.94 Hz or 100.08 Hz, 60 Hz
fallback), and the rendered value is advanced to the exact UI frame time; each rendered frame
therefore shows the correctly timed state even though the card itself is published at the UI
frame rate.

The picture is a real composited overlay card published through the official
`core.display` overlay-file mechanism (`run/display/overlay` in `tg_popup.h` format while
holding `flock(LOCK_EX)` on `run/display/overlay.lock`) and disappears while a DJI menu,
panel or another app's picture is shown.

## Requirements

- DJI Goggles 3 (`zv902`), firmware `01.00.1600`.
- tinkerglass SDK `^1.1.0`, `core.display ^1.1.0`, `core.hub ^1.0.0` — official
  `tinkerglass-org/tinkerglass` platform, no platform fork changes needed.

## Settings

| Key | Type | Default | Meaning |
|---|---|---|---|
| `enabled` | bool | `true` | Draw the ladder. |
| `color` | enum | `white` | Flight-OSD and HUD tint: `green` (`#38FF7A`), `orange` (`#FF9A28`), `white`. |
| `source` | enum | `Aircraft` | `Aircraft` = FC OSD pitch/roll; `Head` = goggles IMU. |
| `angle` | int | `0` | Camera uptilt in degrees (`-30…60`), Aircraft mode only. |
| `span` | int | `30` | Degrees of pitch above/below the horizon to draw (`10…40`). |
| `width` | int | `50` | Ladder width in % (`10…100`). |
| `opacity` | int | `100` | Opacity in % (`10…100`). |
| `gauges` | bool | `true` | Battery and throttle bars. |
| `labels` | bool | `true` | Degree labels on rungs. |
| `flip_pitch` | bool | `false` | Invert pitch direction. |
| `flip_roll` | bool | `false` | Invert roll direction. |

## Building and testing locally

Place this checkout under `mods-external/` in a
[tinkerglass platform checkout](https://github.com/tinkerglass-org/tinkerglass) (requires
Node ≥ 24, pnpm, and Android NDK r25+):

```sh
git clone https://github.com/tinkerglass-org/tinkerglass
git clone https://github.com/evan-zubov/tg-hud tinkerglass/mods-external/tg-hud
cd tinkerglass && pnpm install
./tg dev build
./tg dev push evan_zubov_hud
./tg logs -f --mod evan_zubov_hud
```

The checkout's `mod.json` is picked up automatically from `mods-external/` regardless of
maturity. To build the standalone release archive:

```sh
./tg dev pack --dir=mods-external/tg-hud
# → out/tinkerglass-mod.zip
```

`gen/tg_evan_zubov_hud_contract.h` is generated from `contract.json` by
`./tg dev build` / `./tg dev pack` and committed here.

## Repository layout

```text
mod.json                              # schema 3 standalone manifest
contract.json                         # mod-specific constants
gen/tg_evan_zubov_hud_contract.h      # generated from contract.json
pitch_ladder.c                        # preload library source
tint_ew.h                             # self-contained EW LZW stream codec for OSD tinting
.github/workflows/ci.yml              # tinkerglass reusable mod-build / mod-release CI
LICENSE, NOTICE, THIRD-PARTY-NOTICES  # AGPL-3.0-or-later and attributions
```

## Publishing

The repository follows the template's publishing setup: `.github/workflows/ci.yml` builds
PRs/pushes with the reusable `mod-build.yaml` workflow and publishes releases from `v*` tags
with `mod-release.yml`. For marketplace discovery, add the `tinkerglass-mod` topic in the
GitHub repository settings and tag a release matching `version` in `mod.json`:

```sh
git tag v1.16.1
git push origin main v1.16.1
```

## License and credits

AGPL-3.0-or-later. Ported from the Pitch Ladder mod in
[tinkerglass](https://github.com/tinkerglass-org/tinkerglass) (Copyright (c) 2026 Zuim and
contributors). See `LICENSE`, `NOTICE` and `THIRD-PARTY-NOTICES`.
Not affiliated with, authorized, or endorsed by DJI.
