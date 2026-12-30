# Need for Speed: Porsche Unleashed for the PSP

<img src="docs/screenshots/title.png" width="720" alt="Need for Speed: Porsche Unleashed PSP">

A native PSP port of **Need for Speed: Porsche Unleashed** (PC, 2000; *Porsche 2000* in Europe). The PSP engine is
written in C. The game's systems that matter for how it plays (vehicle physics, AI, engine sound mixer, contact
sounds, camera, careers) are ported from the original `Porsche.exe`. The port was made with the help of AI
(Claude Code).

**Status: v0.2 alpha.** Most of the single-player game runs. Expect bugs, rough edges and missing details. Please
report what you find (see [Reporting problems](#reporting-problems)).

**No game code and no game data are included.** You need your own PC copy of the game. The converter in this
repository turns it into the PSP data folder on your own computer.

## Screenshots

Taken on a PSP-3000.

<img src="docs/screenshots/race.png" width="480" alt="Race on the PSP"> <img src="docs/screenshots/cockpit.png" width="480" alt="Cockpit view">
<img src="docs/screenshots/quick-race.png" width="480" alt="Quick race menu with the car in the garage"> <img src="docs/screenshots/menu.png" width="480" alt="Front end menu">

## Supported game version

Only **one** version is supported: the **PC version with the community patch 3.5**
("Need For Speed - Porsche 2000 v3.5", enhanced version 3.5.20040310, multi-language). The converter checks
`Porsche.exe` and refuses any other file:

| File | Size | SHA-256 |
|---|---|---|
| `Porsche.exe` | 2,129,965 bytes | `e4684948ca9bfb552a0fc0eeb7024a13bfe67f2e40ebb6ba121ae6a81dd166bb` |

This is the same executable the [nfs5-web](https://github.com/12dm1/nfs5-web) project expects. The original 2000
retail executables (v1.0 and others) and the PlayStation 1 game are **not** supported. Use a full installation:
the converter needs `GameData/` and `FEData/` with the movies. The text and voice language is English.

To check your file:

- Windows (PowerShell): `Get-FileHash Porsche.exe`
- macOS / Linux: `shasum -a 256 Porsche.exe`

## What you need

- A PSP that can run homebrew with extended memory: **PSP-2000, PSP-3000 or PSP Go** with custom firmware
  (e.g. ARK-4/5 or PRO/LME). The PSP-1000 is not
  supported: it has too little memory (32 MB) for most tracks.
  - All measurements were made on a PSP-3000 with ARK-5 at 333 MHz.
- About **600 MB** free on the memory stick.
- A computer with **Python 3.9 or newer** (Windows, macOS or Linux). The converter installs the two Python packages
  it needs (numpy, Pillow) by itself if they are missing.
- About 1.2 GB of free disk space while the converter runs.

## Install

1. Download the release package (`NFS5PSP-v0.2-alpha.zip`) from the
   [Releases](https://github.com/gutster95/nfs5-psp-port/releases) page and unpack it.
2. Start the converter:
   - Windows: double-click `convert.bat`.
   - macOS: double-click `convert.command`.
   - Linux: run `./convert.sh`.

   A page opens in your browser.
3. Pick your game folder (the one with `Porsche.exe`). The converter checks the version.
4. Optional: connect the PSP by USB, start *USB Connection* and pick the memory stick (*Find PSP*).
5. Press **Start**. It takes about 10–20 minutes. The result is `output/PSP/GAME/NFS5PSP`. If you picked the PSP, it
   is installed right away. Otherwise copy that folder to `PSP/GAME/NFS5PSP` on the memory stick.
6. On the PSP, go to *Game → Memory Stick → Need for Speed Porsche Unleashed PSP*.

Your game folder is only read, never changed. **The converted files come from your copy of the game: do not share
them.**

Updating: run the converter of the new version and install again. Only changed files are copied. Your profiles,
records and options (`save/` in the game folder on the PSP) stay.

## What works

- **Game modes:**
  - Quick race, knockout and quick knockout on all 15 tracks, in both directions and mirrored.
  - **Evolution** (career): tournaments, garage, dealer, used car market, parts, repairs, paint and stripes, race
    numbers.
  - **Factory Driver**: all 34 missions.
  - Test drive, car setup, track records, replays (save, load, TV cameras), showcase and chronicle with the films.
- **Cars:** all of the game's cars and body styles, paint bands and stripe packages, cockpit view with animated
  hands, needles and steering wheel, damage (dents, broken lights), car reflections, light glares.
- **Physics, AI, collision:** the original vehicle model, AI and track collision, ported from `Porsche.exe`. Cones,
  signs and crates react to hits as in the original.
- **Tracks:** traffic and police patrols, rain, snow, lightning and fog from the weather data, original skies,
  animated track objects.
- **Sound:**
  - Engines through the original mixer.
  - Tyre, surface and contact sounds as in the original.
  - Music with the CD player, speech, the original mix table.
- **Menus and HUD:** the original front end (layouts, fonts, transitions, 3D rooms with car reflections, the film
  loop behind the main menus), loading screens, intro movie, the PSP keyboard for player names, and the original
  race HUD (dials, map, damage, opponents).
- **Performance** (PSP-3000, 8 cars, 800 m view): 48–60 fps on all 15 tracks. No frame drops below 30 fps.

## Not done yet / known issues

- No multiplayer (and no police pursuit mode, which only exists in multiplayer).
- Night missions use an approximation of the original's lighting. Translucent car glass is not done yet.
- Rain does not change grip. Barrier sparks and ground contact sounds are missing.
- Foothills, forest and the Monaco tracks run below 60 fps at times (the PSP's graphics chip is the limit).
- The car shadow on the ground flickers or is partly missing at places (e.g. the Côte d'Azur tunnels).
- If the memory runs out, the game says so and returns to the menu: use fewer or equal cars, or a smaller track.
- Load times of several seconds per race.
- The game can quit to the XMB now and then without an error message (seen once in the menus, cause unknown).
- The options for PC graphics, force feedback and keyboard keys are hidden. The race HUD layout is fixed.

## Controls

| In a race | |
|---|---|
| Analog stick | steer |
| X | accelerate |
| Square | brake / reverse |
| Circle | handbrake |
| L / R | gear down / up (manual gearbox) |
| Triangle | change camera |
| D-pad down | horn |
| START | pause |

In the menus: D-pad and X / Circle. Triangle opens the options. L / R switch option pages. X on the name field
of a new profile opens the PSP keyboard.

## Reporting problems

Open an [issue](https://github.com/gutster95/nfs5-psp-port/issues). Please include:

- your PSP model and firmware;
- the track, car and mode;
- what happened, ideally with a photo.

If the game stops with an error, include the file `me_error.txt` from the game folder on the memory stick, if there
is one.

## For developers

| Path | Contents |
|---|---|
| `converter/` | The converter: local web app (`server.py`, `web/index.html`), `run_tool.py` |
| `tools/convert.py` | Cars, tracks, sounds, music, movies, AI and collision data |
| `tools/fe_data.py`, `hud_data.py`, `room_data.py`, `engine_levels.py` | Front end, race HUD, 3D rooms, engine loudness |
| `tools/xmb_images.py` | XMB pictures of the EBOOT |
| `proto/src/` | PSP engine (C, PSPSDK): renderer, Media Engine offload, physics, AI, audio, front end, careers |
| `proto/build.sh` | Build (pspdev toolchain in `/opt/pspdev`) |
| `proto/run_ppsspp_test.ps1`, `proto/psp-run.sh` | Autotests in PPSSPP and on a real PSP via PSPLink |

```bash
python -I tools/convert.py <game folder> proto/data
python -I tools/fe_data.py <game folder> proto/data/fe
python -I tools/hud_data.py <game folder> proto/data
python -I tools/room_data.py <game folder> proto/data
python -I tools/engine_levels.py <game folder> proto/data
bash proto/build.sh              # development build: debug overlay (SELECT), debug keys, screenshots
bash proto/build.sh RELEASE=1    # release build -> build/release/EBOOT.PBP
python tools/make_release.py     # release/NFS5PSP-v0.2-alpha.zip
```

## Credits

- [prsche-disasm](https://github.com/xfynx/prsche-disasm) by xfynx (MIT): the recovered original code of physics,
  AI, sound mixer, weather and many more systems this port follows.
- [nfs5-web](https://github.com/12dm1/nfs5-web) (MIT): reference for the 3.5 executable.
- [me-core](https://github.com/mcidclan/psp-media-engine-custom-core) by mcidclan (MIT): Media Engine helper.
- EA MAD video format as documented by FFmpeg's eamad decoder and multimedia.cx (own implementation).
- Title and XMB pictures: fan art of the 996 Turbo and the game's logo from the
  [LaunchBox Games Database](https://gamesdb.launchbox-app.com/games/details/11835), upscaled.

Need for Speed is a trademark of Electronic Arts. Porsche is a trademark of Dr. Ing. h.c. F. Porsche AG. This is an
unofficial fan project, not affiliated with or endorsed by Electronic Arts, Porsche or Sony Interactive
Entertainment.

## License

MIT, see `LICENSE`. It covers the code in this repository only. The game and its data stay the property of their
owners.
