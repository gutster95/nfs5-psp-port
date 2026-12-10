# Content plan: everything of the PC game except multiplayer

Goal (user, 2026-12-04): the game 1:1 on the PSP, content-complete, multiplayer excluded.
Sources: the game's own data (layouts, strings, catalogues, art), the prsche-disasm recovery (`ref/`), and the
Porsche.exe pseudo-C export (`ref/pexe/decompiled.c`, from prsche-disasm research/v2; another exe build, same
game logic) for rules that the data does not hold.

## Front end
The original front end is data-driven: 99 layouts (`FEData/Layouts/*.lay`, 640x480, INI sections, one per
control), 70 control types (`FEData/Controls/*.ctr`), strings (`festrings`), Univers bitmap fonts (`*.ffn`),
FSH art, 3D rooms (`FEData/Models`: garage, dealer, factory, track, victory). The port interprets the original
layouts instead of redrawing menus:
- `tools/fe_data.py` compiles each layout: static graphics (pictures, gouraud boxes, rectangles, glinty
  lines) are pre-rendered into a 480x272 background; dynamic controls (buttons, combo sliders, lists, accessor
  watches, labels, 3D car) go into a control table with positions scaled by 0.75 / 0.567.
- Fonts are substituted by the original font closest to 0.6x size (UniversC11b -> Univers7b, 17b -> 10b ...),
  so text stays crisp.
- The runtime (`fe.c`) implements the control types, the accessors (`Track1.Track`, `OwnedCars.Car`, ...) and
  the callbacks (`SETTYPEQUICKRACE`, `BUYCAR`, ...), navigation by d-pad between focusable controls.

## Checklist
Status: [ ] open, [~] partial, [x] done.

### Infrastructure
- [x] FE data converter (strings, fonts, layouts, art) + previewer
- [~] FE runtime (screens, controls, navigation, music per screen; no transitions)
- [~] Profiles: create/select player (name entry), save/load as `save/<name>.sav` (own format, not the PC `.sav`) (`.sav` sections: PlayerInfo, Tournament, Missions,
      PartsMarket, UsedCarMarket, TrackRecords, Personalities, Knockout, CDPlayer)
- [~] 3D rooms behind menus (`tools/room_data.py` -> `data/fe/room/`, `car3d_room`): garage, dealer, factory, track
      (flip-panel wall with the selected track's TrackArt pictures), victory; car in the room, view turning as the
      original's room classes. Open: dealer's three rooms/slide between cars (dealer2b/c, cardif/XOff/ZOff), flip
      animation of the panels, victory room movie page (`ser*pc_av.mad`), room lighting on the car (ambient/sun/spot)

### Racing
- [x] Original vehicle model, collision, AI (racers)
- [x] Race session rules: countdown, laps, finish, results screen, pause menu (restart/quit)
- [x] Direction forward/backward/mirrored (`<t>_b.ai`, original REVERSE/MIRROR handling), traffic on/off, laps setting
- [~] Car settings: damage on/off, traction control, ABS, transmission (ABS/traction/roof only on cars that have them, record +0x2e2/+0x2e3/+0x1bf; physics res+0x24/+0x20). Open: roof (cabrio geometry variant)
- [x] Car setup: brake bias, toe, suspension, shocks, ride height, gear ratios, tyre pressure, downforce (carsetup.lay + gearratio.lay panel; FE record +0x6d0 17 floats, save/load copy +0x714; config keys 0x227..0x238 -> res+0xf0..0x140; profile NF5S v4 per owned car)
- [x] Damage affecting handling (original zones; with parts: original damage helpers 0x4938a0..0x493bc0)
- [x] Track records as the original: 8 per track in a copy of nfs5.trk in save/ (+0x1b0, 0x4c-byte entries), best lap on circuits / race time point-to-point, not in Evolution/Factory, trackrecords screen + reset (0x4fae20/0x4fafc0/0x4fb1a0)
- [~] Cameras: original modes/offsets, 4 slots + options camera page, driver eye per car (.tpg), replay set; cockpit in
      the driver's view (interior, steering wheel turning, arms/hands; `cockpit.c`). Open: gauge needles, mirrors,
      translucent glass; race HUD done: original dials per car, map, opponent
      list, splits, damage, place digits and the Display.* options, rear view mirror (second scene on the main CPU)
- [x] Replays: recorded every race (pose samples at 20 Hz instead of the original's input log + re-simulation), "view replay" / "save replay" in the race summary, load replay screen (list, load, delete with confirmation), viewer with the tracks' TV cameras (<track>_cameras.scn, trigger -> camera as 0x413b80/0x413960), chase/far/bumper cameras, pause, speed x0.25..x2, observe next/previous car
- [~] All 109 car variants from `nfs5.car`: models, own .sim, colours, body styles (record +0x1c0 = .tpg style k+1 -> `cars/<model>_s<k>.car`). Roof down (Car.Roof /
      CABRIODOWN: folded top, open cockpit with seats and driver in the scene). Interior colour (CarInt grey pixels, second CLUT). Paint/glass reflections (CarExtEnv sphere maps SPC1..3, LOD 0/1). Open: trim/stripe packages

### Modes
- [x] Quick race (single race)
- [x] Knockout, quick knockout
- [x] Test drive (dealer, used car, owned car: location list, drive alone, no career effects)
- [~] Evolution: eras, tournaments/events (`nfs5.trn`), money, new car dealer, used car market, garage,
      parts (`nfs5.prt`, original part modifiers on the physics), repair, paint shop (paint/interior option),
      prize cars (bonus race), end of era, car setup, advanced repair (fix/replace per part, quote, accept;
      approx costs), victory room after an era (prize car of the bonus race: practice run, info, decline).
      Open: used car market rules (approx), stripe packages, endofera.lay (empty layout, not used)
- [~] Factory driver: 34 missions (`nfs5.fac`, `*_st*.scn` scenarios: props, start pose, trigger sequence with
      the original predicate, arrows), briefings, team profiles, levels/badges, result rules (0x429390).
      Prize cars: factoryvictory at each level end with the level's car (fac +0x10: 911 Carrera RS,
      Boxster, 911 Turbo in factory colours), ACCEPTPRIZECAR puts it into the garage.
      Course map: the scenario's gates in sequence (start green, end red), cones and props (own drawing).
      Night (approx: dark tint, headlights, night dials). Rain/snow from the tracks' sky keys (all modes).
      Police on patrol (.cop start points, traffic AI; pursuit AI not ported).
      Open: mission weather index (+0x54), original night lighting, original cone
      physics (cones tip over as an approximation), prop collision

### Extras
- [~] Porsche Chronicle: timeline per family (year slider, 356/911/914/924/race buttons), beauty shots and print
      media (`FEData/Chron/<p|m><CBADE><yy><n><a..>.fsh`, 0x5074a0) in the box and the viewer. Open: videos (MAD)
- [x] Showcase (per-car photos `FEData/Showcase/<+0xe3>.fsh`, stats `FEData/Locale/<+0x4d>.loc`; tabbed pages
      sc_<leaf>; from dealer, used cars and garage) and car compare (record +0x324: 5 ratings 0..100)
- [x] Options (TRIANGLE in the front end): tabbed pages built from the Options.lay panels (`opt_<leaf>`);
      audio levels drive the mixer/music, Display.* HUD options, view distance, PSP button map; saved in
      `save/options.cfg`. CD player: playlist of the in-race songs (available/play list, add/remove/clear/reset,
      continuous or random order, view elapsed/remaining/total remaining, play/stop/skip); races play the
      playlist as in the original (config key 0x3c, 0x4155f4). Credits: festrings 6000..6467 ('#' section, '!' role)
      scroll through the movie oval, forwards/backwards jump a page (buttons found by name ID_CREDSFWD/BACK)
- [~] Movies (`FEData/Movies/*.mad`, EA MAD, played as they are by `movie.c`): intro, demo loop, career, chronicle family films. Open: victory room era films, thunder

## Not planned
- Multiplayer (all `Comms`, `PeerToPeer`, `udpip`, `serverlist`, chat screens).
