# Asset-Analyse NFS5 (PC v3.5) und PSP-Budget

Stand: 03.12.2026. Datenquelle: `NFS5/GameData` (nur gelesen). Werkzeuge: `tools/refpack.py`, `tools/analyze_assets.py` und `tools/track_geometry.py`. Rohdaten: `analysis/asset_stats.json` und `analysis/track_geometry.json`.

## Formate (selbst ermittelt)
- `.crp` und `.fsh` sind mit **RefPack** (EA, Kennung `10FB`) komprimiert. `alps.fsh` wächst beim Entpacken von 8,6 auf 16,1 MB.
- **CRP:** Kopf `Car ` bzw. `Trak`, darauf folgt eine Tabelle aus `Arti`-Einträgen. **Die Bereiche dieser Tabelle überlappen sich.** Deshalb werden alle Einträge einmalig nach Adresse gesammelt und an `Name`-Einträgen in Teile getrennt. Einträge sind 16 Bytes groß: u16 level, 2 Zeichen ID, u32 (Länge<<8 | Flags), u32 Anzahl, u32 Offset relativ zum Eintrag.
  - `vt`: Vertices als float4
  - `mn`: Normalen
  - `vu`: UV-Koordinaten als float2
  - `fs`: eingebettete Texturen
  - `rp`: Dreiecksliste. Die Anzahl im Eintrag ist die Indexzahl; das ist geprüft, sie stimmt mit dem Wert nach `uI` überein. Am Blockende liegen zuerst die Vertex-Indizes, dann die UV-Indizes, jeweils 8 Bit. Bei 99,8 % der Strecken-Dreiecke zeigen alle Indizes auf gültige Vertices. Bei `rp` steht die Detailstufe in `level >> 12`, Bounding-Sphere ab +8.
- **LOD:** Autos haben **7 LOD-Stufen**. Bei `vt` stehen im oberen Nibble 16 Varianten, vermutlich **Schadens-Morphs**. Diese Deutung ist noch nicht verifiziert.
- **FSH-Texturen:**
  - Strecken: fast alles **32 Bit (0x7D) mit kompletter Mipmap-Kette**, maximal 256×256.
  - Autos: überwiegend schon **8 Bit mit Palette (0x7B)**.
- **Einheiten:** Die Koordinaten sind offenbar Meter. Die Strecken sind einige Kilometer lang.

## Autos (Dreiecke pro LOD-Stufe, alle Teile inkl. Innenraum/Fahrer)

| Auto | LOD1 | LOD2 | LOD3 | LOD4 | LOD5 |
|---|---|---|---|---|---|
| 356A (Maximum) | 10.276 | 7.145 | 3.491 | 1.886 | 985 |
| 996 | 8.472 | 5.967 | 3.056 | 1.388 | 830 |
| 993 | 7.729 | 5.177 | 2.575 | 1.175 | 772 |
| 550 (Minimum) | 5.620 | 3.390 | 1.748 | 718 | 374 |
| Verkehrsautos (eas/eden) | ca. 450–650 | ca. 170–230 | ca. 50 | – | – |

- Spielbare Autos haben **5.500 bis 10.300 Dreiecke** in der höchsten Stufe und 106 bis 218 Teile.
- Texturen pro Auto: PC ca. 120 KB. Für die PSP sind es ca. **60 bis 80 KB**.
- `gt2.crp` ist bitgleich mit `993.crp`.

## Strecken: Umfang und Texturen

| Strecke | Dreiecke LOD0 (ganze Strecke) | Texturen PC | Texturen PSP 4 bpp |
|---|---|---|---|
| castle (Maximum) | 107.623 | 13,2 MB | 2,69 MB |
| industrial | 82.782 | 9,8 MB | 2,05 MB |
| forest | 61.828 | 15,0 MB | 1,88 MB |
| autobahn | 61.583 | 14,4 MB | 1,80 MB |
| alps | 57.157 | 16,1 MB | 2,01 MB |
| monaco1–5 | 30.561–45.637 | 9,7–15,5 MB | 1,9–2,2 MB |
| skidpad | 9.698 | 6,6 MB | 0,83 MB |

Zusätzlich gibt es grobe Stufen (`level >> 12` = 1/2) mit 1.000 bis 30.000 Dreiecken, vermutlich für die Fernsicht.

## Strecken: Dreiecksgrößen (Near-Plane-Problem)

Gemessen wurde die längste Kante jedes Dreiecks:

| Strecke | Median | 95 % | Anteil > 5 m | > 10 m | > 20 m | > 50 m |
|---|---|---|---|---|---|---|
| alps | 10,2 m | 62 m | 84 % | 51 % | 31 % | 8 % |
| autobahn | 8,5 m | 84 m | 92 % | 38 % | 18 % | 9 % |
| canyon | 17,7 m | 74 m | 91 % | 64 % | 48 % | 24 % |
| castle | 9,2 m | 43 m | 79 % | 46 % | 20 % | 2 % |
| forest (Maximum) | 29,0 m | 68 m | 94 % | 77 % | 64 % | 20 % |
| monaco1–5 | 9–13 m | 46–47 m | 80–85 % | 48–59 % | 25–39 % | 3 % |

**Bewertung:** Die Dreiecke sind groß. Die Hälfte hat Kanten über 10 m. Große Dreiecke direkt an der Kamera erzeugen auf der PSP Fehler: Teile liegen hinter der Kamera oder ihre Bildschirmkoordinaten überschreiten den Guard-Band-Bereich der GE. Die GE verwirft solche Dreiecke dann, statt sie sauber zu beschneiden. Ergebnis: **Löcher in Straße und Kulisse direkt am Auto**. Wie stark die GE das genau tut, muss ein früher Hardware-Test auf der PSP-3000 bestätigen.

### Fahrbahn vs. Kulisse (anhand der Teilenamen)
Die Teile tragen sprechende Namen:
- `RD####C (… PRIMARY)` ist die **Fahrbahn**, ein Teil alle 8 Slices.
- `CNK####L/R` sind Kulissenblöcke links und rechts, alle 16 Slices.
- Dazu kommen benannte Objekte (`OBJ…`, `TREEWALL…`, `HOUSE…` usw.).

| Strecke | Dreiecke gesamt | davon Fahrbahn | Kante Fahrbahn Median / 95 % |
|---|---|---|---|
| alps | 57.138 | 8.846 | 7,2 / 9,0 m |
| autobahn | 61.583 | 14.720 | 8,5 / 10,8 m |
| castle | 107.533 | 13.124 | 8,4 / 10,9 m |
| forest | 61.739 | 7.850 | 8,5 / 10,0 m |
| monaco1–5 | 30.478–45.452 | 3.594–5.084 | 8,5 / 10,9–11,7 m |

- **Die Fahrbahn ist ein regelmäßiges Gitter mit ca. 8,5 m Kantenlänge.** Die großen Dreiecke (bis 50–300 m) sind Kulisse: Felsen, Hänge, Gelände.
- **Pauschales Unterteilen im Konverter scheidet aus.** Wenn man Fahrbahn und Kulisse in Fahrbahnnähe auf 6 m unterteilt, wächst die Strecke um **+160 % (skidpad) bis +2.900 % (forest)**, bei 4 m noch stärker. Schuld sind die riesigen Kulissendreiecke.
- **Pro Kameraposition liegen nur wenige Dreiecke im kritischen Nahbereich:** Median 46–161, 95 % 150–280, Maximum 503 (castle). Davon sind ca. 16–20 Fahrbahn.

### Gewählte Lösung
1. **Frustum-Clipping in Software nur für den Nahbereich.** Für Gruppen, deren Bounding-Sphere (steht schon in den Daten) die Kamera bzw. Nahebene berührt, werden die Dreiecke auf der CPU bzw. VFPU gegen Nah- und Seitenebenen geclippt. Pro Bild sind das ca. 50–300 Dreiecke, also geschätzt deutlich unter 1 ms. Aus jedem werden 1 bis 3 Dreiecke.
2. **Alles andere geht unverändert an die GE.**
3. **Optional:** Für die Fahrbahn eine fein unterteilte Variante (4 bis 6 m, ca. 35.000 statt 8.800 Dreiecke bei alps) für die 1 bis 3 Fahrbahnteile direkt am Auto. Sie wird nur bei Bedarf genutzt, falls das Clipping allein Artefakte zeigt, zum Beispiel bei Vertex-Farben.

Damit kostet das Near-Plane-Problem **kaum zusätzliche Dreiecke**, aber etwas CPU-Zeit.

## Strecken: Last pro Bild

Gezählt wurden die Dreiecke (LOD0) innerhalb eines Radius um Stichproben-Positionen, jede 8. Gruppenmitte. Angegeben sind Median und 95-%-Wert. Verdeckung und Sichtkegel sind noch nicht berücksichtigt.

| Strecke | ≤ 200 m | ≤ 400 m | ≤ 800 m |
|---|---|---|---|
| alps | 2.635 / 4.641 | 5.548 / 7.600 | 12.792 / 18.010 |
| autobahn | 2.857 / 4.212 | 5.786 / 7.476 | 12.689 / 21.185 |
| castle | 3.676 / 6.528 | 9.017 / 14.767 | 25.363 / 42.030 |
| forest | 3.631 / 7.041 | 9.176 / 16.896 | 25.393 / 36.365 |
| monaco4 (Maximum) | 6.331 / 9.913 | 16.101 / 23.344 | 35.548 / 45.383 |
| coastal | 2.777 / 4.262 | 5.523 / 6.884 | 11.032 / 12.717 |

### Genauere Messung entlang der Fahrbahn
Die Kamera steht dabei an jedem Fahrbahnteil und blickt entlang der Straße in beide Richtungen. Gezählt wurden alle LOD0-Dreiecke im **90°-Sichtfeld** bis zur Distanz D, zusätzlich alles im Umkreis von 15 m. Verdeckung ist nicht berücksichtigt, die Werte sind also eine **Obergrenze**.

| Strecke | D = 400 m Median / 95 % | D = 800 m Median / 95 % |
|---|---|---|
| alps | 1.764 / 3.025 | 3.990 / 6.641 |
| autobahn | 1.857 / 2.951 | 4.362 / 6.779 |
| canyon | 2.228 / 3.959 | 4.580 / 10.056 |
| castle | 2.282 / 4.861 | 5.847 / 12.924 |
| forest | 2.176 / 4.754 | 4.760 / 13.052 |
| industrial | 2.513 / 3.746 | 5.456 / 8.886 |
| monaco1–5 (Maximum monaco4) | 2.716–3.830 / 5.095–6.594 | 5.068–7.870 / 11.228–16.496 |
| skidpad | 1.607 / 2.470 | 1.621 / 2.481 |

**Ergebnis:**
- Bei **400 m Sichtweite** sind typisch **ca. 2.000–4.000 Streckendreiecke** im Bild, im schlechtesten Fall ca. 6.600.
- Bei **800 m** sind es ca. 4.000–8.000 bzw. bis 16.500.
- Für die PSP bieten sich **400–600 m mit Nebel** an. Darüber übernehmen die groben LOD-Stufen 1/2 der Strecke.
- Eine eigene Sichtbarkeitstabelle habe ich in den Streckendateien nicht gefunden. `.scn` enthält Audio, Kameras und Startpositionen, `.map` die Fahrbahn-Texturierung pro Slice-Abschnitt, `.edg` vermutlich Kollisionskanten. Das Original wählt die sichtbaren Teile wahrscheinlich über die Slice- bzw. Chunk-Nummern (`CNK####` in 16er-Schritten). Das ist eine Hypothese, die über den rekompilierten Code geprüft werden kann.

## Gesamtbudget PSP-3000 (aktualisiert)

**Dreiecke pro Bild bei 30 fps:**

| Posten | Dreiecke |
|---|---|
| Eigenes Auto, LOD2 ohne Innenraum | ca. 3.500–5.000 |
| 7 Gegner, LOD3/LOD4 je nach Entfernung | ca. 6.000–14.000 |
| Verkehr | ca. 1.000–3.000 |
| Strecke (400–600 m Sicht, inkl. Clipping im Nahbereich) | ca. 2.500–7.000 |
| **Summe** | **ca. 13.000–29.000** |

Das sind ca. 0,4–0,9 Mio. Dreiecke pro Sekunde. Das ist **anspruchsvoll, liegt aber im Bereich** dessen, was PSP-Spiele praktisch erreichen. Mit sparsamer LOD-Wahl für die Gegner sind eher 15.000–20.000 realistisch. **Die Autos sind der größte Posten, nicht die Strecke.** Die wichtigste Stellschraube ist deshalb die LOD-Wahl der Gegner. Die Stufen dafür existieren schon.

**Speicher pro Rennen** (Schätzung, Format nach der Umwandlung):

| Posten | PSP |
|---|---|
| Strecken-Texturen 4 bpp (mit CLUT8 für bessere Qualität) | 2,0–2,7 MB (4–5 MB) |
| Strecken-Geometrie (16-Bit-Vertices, 16-Bit-Indizes, inkl. Unterteilung) | ca. 2,5–3,5 MB |
| 8 Autos mit 2 LOD-Stufen, Schaden als Deltas, Texturen | ca. 4–5 MB |
| Verkehr, Himmel, HUD, Effekte | ca. 1–2 MB |
| **Summe** | **ca. 10–15 MB** |

Mit dem Code (10–15 MB) und dem Rest des Spielpools passt das in die ca. 52 MB der PSP-3000.

## Offene Punkte
- **Hardware-Test Near-Plane/Guard-Band:** Ein Mini-EBOOT, das eine Strecke mit und ohne Software-Clipping zeichnet, bestätigt auf der PSP-3000 die gewählte Lösung und misst den echten Dreiecksdurchsatz. Das ist der wichtigste nächste Schritt.
- **Sichtbarkeitslogik des Originals** (Slices/Chunks) im rekompilierten Code nachvollziehen.
- Die Deutung der Morph-Sätze bei Autos und die Bedeutung der Strecken-LOD 1/2/3 sind noch nicht verifiziert.
- Welche Autoteile zum Innenraum gehören (`CarInt`) und nur im Cockpit gebraucht werden, ist noch nicht ausgewertet.
