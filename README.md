# TinkerGlass HUD — Pitch Ladder (`evan_zubov_pitch_ladder`)

A standalone [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) mod: an
aircraft-referenced, HUD-style pitch ladder drawn over DJI Goggles 3 video.

The mod is ported from the built-in `pitch_ladder` mod in
[tinkerglass](https://github.com/tinkerglass-org/tinkerglass) into a standalone repository
following [tinkerglass-mod-template](https://github.com/tinkerglass-org/tinkerglass-mod-template).
Its mod ID is `evan_zubov_pitch_ladder` (the `<owner>_<name>` convention for third-party
mods avoids colliding with the built-in `pitch_ladder` mod).

## What it does

- Draws a HUD-style pitch ladder in the OSD Fonts colour (green, or DJI's white): horizon
  line, 10° pitch rungs above and below it (dashed below the horizon), claws at the inner
  ends, degree labels outside, and the fixed flight-path/waterline symbol in the middle.
- Adds vertical side bars for battery (left, from pack voltage 2.5–4.2 V) and throttle stick
  (right) as percentages, shifting from the OSD colour to red as the battery empties or the
  throttle nears full.
- Default `Aircraft` attitude reads the flight controller's exact pitch and roll from the
  OSD inside DJI's process (turn on the pitch and roll readouts in the Betaflight/INAV OSD
  layout); nothing is sent on the bus and DJI's head tracking keeps working. `Head` mode
  uses the goggles' own IMU from `core.hub` for aircraft whose OSD has no such readout.
- Scales the ladder with the selected camera's vertical FOV (O4 78.0° / O4 Pro 131.3°) and
  shifts it for camera uptilt, matching Flight Path Vector.
- When OSD Fonts is installed, degree labels use the overlay typeface chosen there and
  follow its colour; without it, labels fall back to the goggles' OSD font or seven-segment
  digits.

The picture is a real composited overlay card via `core.display` version 3 and disappears
while a DJI menu, panel or another app's picture is shown.

## Requirements

- DJI Goggles 3 (`zv902`), firmware `01.00.1600`.
- tinkerglass SDK `^1.2.0`, `core.display ^1.2.0`, `core.hub ^1.0.0`.

> **Platform note:** The Pitch Ladder uses the version-3 overlay-card API
> (`overlay_open`, `overlay_draw`, `overlay_close`) introduced in SDK `1.2.0` /
> `core.display 1.2.0` (in the `evan-zubov/tinkerglass` fork at the time of porting).
> To remain buildable in standalone CI against older platform headers that do not yet
> declare those fields, `pitch_ladder.c` reads them through the layout-compatible
> `pitch_ladder_display_api` view of the same display service pointer; `mod.json`
> still requires `core.display ^1.2.0`, so the mod only loads on a platform with the
> overlay-card API.

## Settings

| Key | Type | Default | Meaning |
|---|---|---|---|
| `enabled` | bool | `true` | Draw the ladder. |
| `source` | enum | `Aircraft` | `Aircraft` = FC OSD pitch/roll; `Head` = goggles IMU. |
| `camera` | enum | `O4` | Vertical FOV preset: `O4` (78.0°) or `O4 Pro` (131.3°). |
| `angle` | int | `0` | Camera uptilt in degrees (`-30…60`), Aircraft mode only. |
| `span` | int | `30` | Degrees of pitch above/below the horizon to draw (`10…40`). |
| `width` | int | `50` | Ladder width in % (`10…100`). |
| `opacity` | int | `70` | Opacity in % (`10…100`). |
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
./tg dev push evan_zubov_pitch_ladder
./tg logs -f --mod evan_zubov_pitch_ladder
```

The checkout's `mod.json` is picked up automatically from `mods-external/` regardless of
maturity. To build the standalone release archive:

```sh
./tg dev pack --dir=mods-external/tg-hud
# → out/tinkerglass-mod.zip
```

`gen/tg_evan_zubov_pitch_ladder_contract.h` is generated from `contract.json` by
`./tg dev build` / `./tg dev pack` and committed here.

## Repository layout

```text
mod.json                              # schema 3 standalone manifest
contract.json                         # mod-specific constants
gen/tg_evan_zubov_pitch_ladder_contract.h  # generated from contract.json
pitch_ladder.c                        # preload library source
osd_fonts/dpf.h                       # vendored header-only DPF reader from tinkerglass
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
