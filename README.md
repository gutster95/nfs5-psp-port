# NFS5 PSP

Need for Speed: Porsche Unleashed (PC, 2000) brought natively to the PSP. Work in progress.

This is a native PSP engine written in C that reads the PC game's tracks and cars after converting them
with the tools in this repository. **No game code and no game data are included.** You need your own copy
of the PC game; the converter turns it into a PSP data folder on your own computer.

Target hardware: PSP-3000 with custom firmware (333 MHz, extended memory).

## Status

- All 15 tracks and 44 cars convert and render (textures, paint colours, sky).
- Engine: software clipping against the near/side planes, sorting by texture, CPU/GE overlap,
  scene building on the Media Engine, VSync pacing (60/30 fps auto).
- Driving: 4-wheel physics on the road mesh with the original car data (mass, gears, torque curve,
  top speed), AI opponents, car-to-car collisions, engine sounds from the game's own sample banks, the game's music (streamed EA-XA), traffic in both directions, damage (the game's dent shapes), crash/skid/scrape sounds, race HUD.
- Measured on a real PSP-3000 with 8 cars racing: 55–60 fps on 13 of 15 tracks, 40 fps on the two
  heaviest ones, never below 30 fps. Game logic and audio use about 3 ms of the main CPU per frame.
- Not yet: menus and game modes, gear shift/horn sounds, damage effects on handling.

## Layout

| Path | Contents |
|---|---|
| `tools/convert.py` | Converter: game folder â†’ `data/tracks/*.trk`, `data/cars/*.car` |
| `tools/` | RefPack decompressor, CRP/FSH readers, asset statistics, car render checks |
| `proto/src/` | PSP engine (C, PSPSDK): renderer, Media Engine offload, physics, AI, audio, HUD |
| `proto/build.sh` | Build script (pspdev toolchain) |
| `proto/run_ppsspp_test.ps1`, `proto/psp-run.sh` | Autotests in PPSSPP and on real hardware via PSPLink |
| `analysis/` | Asset measurements (polygon/texture budgets) |

## Usage (developer preview)

```bash
python -I tools/convert.py <path to your game folder> proto/data
bash proto/build.sh        # needs pspdev in /opt/pspdev
```

Copy `EBOOT.PBP` and `data/` into `PSP/GAME/NFS5PSP/` on the memory stick.

## Credits

- Media Engine helper: [me-core](https://github.com/mcidclan/psp-media-engine-custom-core) by mcidclan (MIT).
- Need for Speed and Porsche Unleashed are trademarks of Electronic Arts. This project is not affiliated
  with or endorsed by EA or Porsche.

## License

MIT, see `LICENSE`. Covers the code in this repository only.
