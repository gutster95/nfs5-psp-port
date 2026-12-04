# Machbarkeitsanalyse: Need for Speed: Porsche Unleashed (PC, 2000) auf der PSP

Stand: 03.12.2026

## 1. Kurzfazit

**Ja, technisch ist es möglich, aber nur auf PSP-2000/3000/Go. Auf der PSP-1000 wird es sehr eng.** Der Port wäre ein großes Projekt von mehreren Monaten bis Jahren. Die Ausgangslage ist inzwischen aber deutlich besser als noch vor einem Jahr:

- Die PC-Fassung war für einen **Pentium 200, 32 MB RAM und eine 3D-Karte mit 4 MB** ausgelegt. Das liegt grob in der Liga der PSP. Bei NFSU2 (PS2/Xbox, 2004) ist der Abstand viel größer.
- Seit Herbst 2026 gibt es **mehrere Reverse-Engineering-Projekte zu NFS5**. Eines davon, `nfs5-web`, übersetzt die PC-EXE vollständig nach C und baut sie für ein **32-Bit-Ziel (wasm32)**. Das ist strukturell sehr nah an der PSP.
- Das NFSU2-PSP-Projekt zeigt, wie ein solcher Port organisiert und rechtlich sauber aufgezogen werden kann.

Die größten Risiken sind **Rechenleistung** (der übersetzte x86-Code ist langsamer als handgeschriebener Code), der **Grafikspeicher** (2 MB VRAM) und die **Gleitkomma-Genauigkeit** der Physik.

---

## 2. Zielhardware PSP im Vergleich zur PC-Mindestausstattung

| | NFS5 PC (Mindestanforderung) | NFS5 PC (empfohlen) | PSP-1000 | PSP-2000/3000/Go |
|---|---|---|---|---|
| CPU | Pentium 200 | Pentium II 300 | Allegrex (MIPS32) 333 MHz | wie links |
| Zweiter Kern | – | – | Media Engine 333 MHz (eingeschränkt nutzbar) | wie links |
| RAM | 32 MB (davon ein großer Teil für Windows) | 64 MB | 32 MB, davon ca. 24 MB für Homebrew | 64 MB, davon ca. 52 MB für Homebrew |
| Grafik | 3D-Karte mit 4 MB | 16 MB | GE mit Hardware-T&L, **2 MB eDRAM** | wie links |
| Auflösung | 640×480 (4:3) | höher | 480×272 (16:9) | wie links |
| Gleitkomma | x87 (80 Bit, double) | | **nur Single Precision** plus VFPU | wie links |
| Byte-Reihenfolge / Wortbreite | Little Endian, 32 Bit | | Little Endian, 32 Bit | wie links |

Quellen für die PC-Werte: ESPN/NZ Herald nennen P200, 32 MB und eine 4-MB-3D-Karte; empfohlen sind PII 300 und 64 MB. Der Hauptspeicher-Pool des Spiels ist laut `nfs5-web` (Commit „MEM64“) **24 MB** groß. `nfs5-web` hat ihn für 16 Autos auf 64 MB erhöht.

**Einordnung:**
- **CPU:** Der Allegrex ist ein In-Order-Kern. Pro Takt schafft er weniger als ein Pentium II. Grob geschätzt liegt er etwa auf dem Niveau eines Pentium 200 bis PII 233. Das ist eine Schätzung, kein Messwert. Damit wäre er gerade so auf Mindestniveau, solange der Code effizient ist. Die Physik läuft fest mit **64 Schritten pro Sekunde** (laut nfs5-web). Bei 8 Autos ist das gut machbar, vor allem wenn die Vektor-Mathematik auf die VFPU ausgelagert wird.
- **RAM:** Ein 24-MB-Pool plus Code plus Puffer passt in die ca. 52 MB einer PSP-2000. Auf der PSP-1000 mit ca. 24 MB passt es nicht ohne starke Kürzungen.
- **Wortbreite und Endianness sind ein großer Vorteil.** Die PSP ist wie x86 ein 32-Bit-Little-Endian-System. Zeiger, Strukturlayouts und Dateiformate (FSH, CRP usw.) lassen sich **1:1 übernehmen**. Bei 64-Bit-PC-Ports und bei Big-Endian-Konsolen (Xbox 360, PS3, Wii) ist genau das eine der größten Fehlerquellen.

---

## 3. Was existiert bereits für NFS5? (Stand Dezember 2026)

| Projekt | Ansatz | Status | Bedeutung für einen PSP-Port |
|---|---|---|---|
| [12dm1/nfs5-web](https://github.com/12dm1/nfs5-web) | Statische Rekompilierung: `Porsche.exe` v3.5 → C (8.711 Funktionen, ca. 50 MB C-Code) → WebAssembly. Win32, DirectSound, DirectInput 5 und der **THRASH-Renderer** sind neu implementiert. | **Spielbar**, sehr aktiv, MIT-Lizenz | **Bester Ausgangspunkt.** Es gibt bereits ein 32-Bit-Ziel (wasm32) und eine austauschbare Runtime. Für die PSP müsste das WebGPU-Backend durch ein sceGu-Backend ersetzt werden. |
| [paintenzero/nfspu-recomp](https://github.com/paintenzero/nfspu-recomp) | Statische Rekompilierung (pcrecomp) mit Win32-HLE, Renderer über SDL3 GPU | Teilweise spielbar, seit Ende Oktober ruhend | Zweiter Recomp-Ansatz, aber auf 64-Bit-Desktop ausgerichtet |
| [xfynx/prsche-disasm](https://github.com/xfynx/prsche-disasm) | Manuelle Quellcode-Rückgewinnung in C/C++ mit Differentialtests | Noch keine lauffähige EXE, sehr aktiv | Langfristig der eleganteste Weg: echter C-Code lässt sich gezielt für die PSP optimieren |
| [GermanAizek/nfs5-decomp](https://github.com/GermanAizek/nfs5-decomp) | Bitgenaue Dekompilierung der **Demo** | Früh, keine Lizenzdatei | Interessant, aber für einen Port noch nicht nutzbar |
| [Second-Boot/Open-Unleashed](https://github.com/Second-Boot/Open-Unleashed) | Neuimplementierung in Rust (wgpu) | Spielbar, GPL-3.0 | Gute Referenz für das Verhalten. Rust plus wgpu auf der PSP ist aber unrealistisch. |

Bekannte Fakten zum Original aus diesen Projekten: Die Engine heißt „Eagle“, der Renderer „THRASH“ und läuft auf DirectX 7 (`dx7z.dll`). Dazu kommen DirectInput 5 und DirectSound. Die Physik läuft mit 64 Hz. Texturen liegen im FSH-Format vor, Modelle in CRP. Das Frontend ist auf 640×480 ausgelegt.

Die PS1-Fassung (Eden Studios) ist ein **komplett anderes Spiel**. Sie läuft auf der PSP schon heute über den eingebauten PS1-Emulator (POPS). Das ist aber genau nicht die gewünschte PC-Version.

---

## 4. Wie hat NFSU2 es auf die PSP geschafft? ([OpenUG2-PSP](https://github.com/jussimir-labs/OpenUG2-PSP))

- **Neue Engine statt Rekompilierung.** Sie ist in C mit PSPSDK und sceGu geschrieben und basiert auf dem MIT-Projekt OpenUG2. Der Konsolen-Code wird nicht übernommen.
- **Daten aus der eigenen Disc.** Ein lokaler Generator (Python, 81 Schritte) wandelt die US-PS2- oder Xbox-ISO in ein PSP-Paket um. Dabei werden Stadt, Strecken, Barrieren, Physik- und Straßendaten, Karriere, Audio, Ideallinien und 28 Videos umgewandelt. **Im Download stecken keine EA-Daten.** Das ist das rechtliche Modell, das man übernehmen sollte.
- **Zwei Speicherprofile.** Ab 32 MB läuft das Profil „Extended“ (PSP-2000/3000/Go), auf der PSP-1000 das Profil „Compact“. Auf einer echten PSP-1000 wurde es noch nie getestet.
- **Streaming.** Die Stadt besteht aus mehr als 3.000 Kartenzellen, die nachgeladen werden, während das Auto fährt.
- **Vereinfachungen.** Seitliche Kollisionen sind nur eine 2D-Anpassung. Das Lenkverhalten erreicht etwa 88 % der PS2-Drehrate. Der Hall (DSP) ist nicht vollständig nachgebaut, Drift/Drag/URL und das Tuning fehlen noch.
- **Leistung.** Angestrebt waren 60 fps. In schweren Szenen fällt es auf rund 45 fps oder weniger, und **stabile 30 fps sind noch offen** (KNOWN_ISSUES). Getestet wurde vor allem in PPSSPP und auf einer PSP-3000.

**Lehren für NFS5:**
1. NFSU2 konnte **Konsolendaten** (PS2/Xbox) als Quelle nutzen, die schon für 32 MB RAM optimiert waren. Bei NFS5 gibt es keine Konsolenfassung der PC-Daten. Die Reduktion der Assets müsste deshalb vollständig selbst gebaut werden.
2. Im Gegenzug ist NFS5 **vier Jahre älter und deutlich schlanker**: geschlossene Strecken statt offener Stadt, 8 Autos, kein Streaming nötig.
3. Selbst mit einer Engine, die gezielt für die PSP geschrieben wurde, kämpft UG2 um stabile 30 fps. Ein reiner Recomp-Ansatz bekommt also keinen Leistungs-Bonus geschenkt.

---

## 5. Drei mögliche Wege für einen PSP-Port

### Weg A: Statische Rekompilierung (x86 → C → MIPS) auf Basis von nfs5-web
- **Vorgehen:** Den Lifter und die Runtime von nfs5-web nehmen und mit dem PSP-GCC kompilieren. Die Backends werden ersetzt: THRASH auf sceGu, Web Audio auf sceAudio mit eigenem Mixer (eventuell auf der Media Engine), Eingabe auf sceCtrl, OPFS auf den Memory Stick.
- **Vorteile:** Das Original-Verhalten mit Physik, KI, Karriere und Menüs bleibt 1:1 erhalten. Der schnellste Weg zu einem ersten Bild auf dem Gerät.
- **Probleme:**
  - **Codegröße.** Aus ca. 50 MB generiertem C wird schätzungsweise ein MIPS-Binary von 8 bis 20 MB. Das verbraucht einen großen Teil des Speichers.
  - **Geschwindigkeit.** Rekompilierter Code emuliert x86-Flags, Speicherzugriffe und die Aufrufkonventionen. Typisch ist ein Faktor 1,5 bis 3 gegenüber nativem Code. Auf 333 MHz ist das kritisch.
  - **x87-Gleitkomma.** Das Original rechnet teilweise mit `double` oder 80 Bit. Der Allegrex kann `double` nur per Software, und das ist sehr langsam. Man muss auf `float` herunterbrechen und dann prüfen, ob sich das Fahrverhalten ändert.
  - **Grafik ohne Anpassung zu schwer.** Siehe Abschnitt 6.
- **Einschätzung:** gut als **Proof of Concept** („läuft, aber mit 10 bis 20 fps“), wahrscheinlich nicht als Endprodukt.

### Weg B: Hybrid aus Rekompilierung und handoptimierten Hotspots (Empfehlung)
- Mit Weg A starten und dann per Profiling die heißen Funktionen gezielt **durch nativen C- bzw. VFPU-Code ersetzen**: Transformation, Culling, Physik-Integration, Mixer. Die Funktionsnamen und die Semantik liefert prsche-disasm.
- Kosmetische Teile (Menüs, Karriere-Logik) bleiben als Recomp-Code, denn sie sind nicht zeitkritisch.
- Dazu kommt ein **Offline-Konverter** nach dem UG2-Vorbild, der Texturen, Strecken und Modelle aus der eigenen Installation für die PSP aufbereitet.
- So machen es die meisten erfolgreichen Recomp-Ports (N64: Recompiled, XenonRecomp-Projekte). Das ist der realistischste Weg zu spielbaren 30 fps.

### Weg C: Eigene PSP-Engine, die NFS5-Daten liest (UG2-Weg)
- Komplett neuer Code mit Open-Unleashed und prsche-disasm als Verhaltensreferenz.
- Bringt die maximale Leistung, braucht aber den größten Aufwand. Außerdem ist das Fahrgefühl nur so originalgetreu, wie man es nachbaut. Bei UG2 sind es zum Beispiel 88 % Lenkrate und eine 2D-Kollision.
- Sinnvoll, wenn sich Weg A/B als zu langsam herausstellt.

---

## 6. Technische Knackpunkte im Detail

### 6.1 Grafik (GE / sceGu)
- **VRAM 2 MB.** Ein Framebuffer mit 480×272 bei 16 Bit braucht ca. 255 KB. Front-, Back- und Z-Puffer zusammen brauchen ca. 0,8 MB. Für Texturen bleibt also nur etwa 1 MB im VRAM. Die GE kann **Texturen direkt aus dem Hauptspeicher** lesen. Das ist langsamer, aber Standard in PSP-Spielen.
- **Texturen umwandeln (Konverter).** FSH-Texturen (16/32 Bit, oft 256×256) werden zu **CLUT4/CLUT8 oder DXT1/DXT3** (die GE kann DXT). Dazu werden sie geswizzelt und mit Mipmaps versehen, für weit entfernte Objekte auf 128×128 oder 64×64 verkleinert. Das spart ca. 75 bis 90 % Speicher.
- **Geometrie anpassen**, so wie es der Nutzer vom UG2-Port kennt:
  - **Near-Plane-Clipping:** Die GE verwirft Dreiecke, die die Nahebene schneiden, statt sie sauber zu clippen. Bei Rennspielen mit großen Straßen- und Mauerpolygonen führt das zu **Löchern direkt vor dem Auto**. Abhilfe: Im Konverter große Polygone **unterteilen** (Tessellierung) oder zur Laufzeit in Software gegen die Nahebene clippen. Offizielle PSP-Rennspiele haben dieses Problem genauso gelöst. **Update nach der Asset-Analyse:** Pauschales Unterteilen würde die Strecken um das 2,5- bis 29-Fache aufblähen, weil die Kulissendreiecke riesig sind. Gewählt wird deshalb Software-Clipping für die ca. 50–300 Dreiecke im Nahbereich pro Bild (siehe `analysis/Asset-Analyse.md`).
  - **Nur 16-Bit-Z-Puffer:** Straßenmarkierungen und Decals flackern (Z-Fighting). Abhilfe: Near/Far-Ebenen eng setzen, Decals per Depth-Offset oder in fester Zeichenreihenfolge zeichnen.
  - **LOD:** Für Autos zwei bis drei Detailstufen erzeugen. Bei Strecken die Sichtweite segmentweise begrenzen, mit Nebel als Kaschierung.
- **Hardware-T&L nutzen.** THRASH (DX7) transformiert wahrscheinlich teilweise selbst auf der CPU, was auf DX7-Hardware ohne T&L üblich war. Auf der PSP sollte die **GE die Transformation übernehmen**. Das entlastet die CPU massiv und ist die wichtigste einzelne Optimierung.
- **Auflösung und HUD.** 640×480 (4:3) muss auf 480×272 (16:9) umgesetzt werden. Die 3D-Szene lässt sich einfach in 16:9 rendern, die nfspu-recomp-Fassung unterstützt Widescreen bereits. **Menüs und HUD** müssen neu skaliert oder neu angeordnet werden, sonst wird die Schrift unlesbar klein.
- **Effekte.** Multitexturing (Umgebungsreflexionen auf Lack, Lichtkegel) gibt es auf der GE nur als zweiten Durchgang. Das kostet Leistung und ist ein Kandidat für einen Schalter wie „PSP-Qualität“.

### 6.2 CPU / Physik
- 64-Hz-Physik mit 8 Autos plus KI ist für den Allegrex machbar, wenn Vektor- und Matrix-Mathe über die **VFPU** läuft.
- Die Umstellung von `double` auf `float` muss mit **Differentialtests** abgesichert werden: gleiche Eingabe, Vergleich der Fahrzeugpositionen über eine Runde. prsche-disasm hat dafür bereits ein Testsystem.
- Die CPU kann auf 333 MHz getaktet werden (`scePowerSetClockFrequency(333,333,166)`). Das ist Pflicht.

### 6.3 Speicher
- PSP-2000/3000/Go: ca. 52 MB nutzbar. Das Budget wäre etwa: Code 10 bis 15 MB, Spielpool 24 MB, Texturen und Audio-Puffer der Rest. **Das passt, ist aber knapp.**
- PSP-1000: ca. 24 MB. Das geht nur mit einem stark verkleinerten Pool, weniger Gegnern und kleineren Texturen. Realistischerweise würde man den Port als **„PSP-2000 oder neuer“** ausweisen.

### 6.4 Audio
- DirectSound (mehrere Kanäle mit 3D-Panning und Doppler für die Motoren) wird zu einem eigenen Software-Mixer auf sceAudio umgebaut. Der Mixer kann über eine Bibliothek wie `me-lib` auf die **Media Engine** ausgelagert werden, damit die Haupt-CPU frei bleibt.
- Die Musik (EA-ADPCM-Streams) vom Memory Stick zu streamen ist unkritisch.

### 6.5 Laden und Dateisystem
- Die Spieldaten passen auf einen Memory Stick (PSP Go: 16 GB intern). Weil die Strecken in sich geschlossen sind, ist **kein Streaming nötig**. Ein Ladebildschirm pro Rennen reicht, anders als bei UG2.

### 6.6 Recht und Verteilung
- Weder EA-Code noch EA-Daten werden verteilt. Wie bei OpenUG2-PSP und nfs5-web erzeugt der Nutzer **das EBOOT bzw. die Daten aus seiner eigenen `Porsche.exe` v3.5** und seinen Spieldateien. Der generierte C-Code ist von EA-Code abgeleitet und darf nicht weitergegeben werden. nfspu-recomp weist ausdrücklich darauf hin.

---

## 7. Zielplattform

Das Projekt zielt **ausschließlich auf die PSP**. Eine Vita-Fassung ist nicht geplant.

**Referenzgerät: PSP-3000 mit Custom Firmware ARK-5.**
- **CPU:** 333 MHz (Bus 166 MHz) ist das feste Ziel. Das Spiel setzt den Takt beim Start selbst über `scePowerSetClockFrequency(333, 333, 166)`. Experimentelles Übertakten über 333 MHz wird nicht eingeplant, weil es nicht auf jeder Konsole stabil läuft.
- **RAM:** Ca. 52 MB für das Spiel über den erweiterten Speicher (`MEMSIZE = 1` in `PARAM.SFO` bzw. Large-Memory-Modus). Das Budget aus 6.3 (Code 10 bis 15 MB, Spielpool 24 MB, Rest für Texturen und Audio) wird darauf ausgelegt.
- **PSP-1000:** wird nicht als Ziel unterstützt. Ein Kompaktprofil wäre höchstens eine spätere Option. Getestet wird auf echter PSP-Hardware und zusätzlich in PPSSPP, das als schneller Entwicklungs-Zwischenschritt dient. PPSSPP ist aber kein Ersatz für Leistungsmessungen auf dem Gerät.

---

## 8. Grober Fahrplan für einen PSP-Port

1. **Analyse:** Den nfs5-web-Lifter mit der eigenen `Porsche.exe` v3.5 laufen lassen und den nativen 32-Bit-Build unter Windows als Referenz bauen. Dieser Build dient später als Vergleich für die Differentialtests.
2. **PSP-Runtime-Skelett:** Ein EBOOT, das den Recomp-Code startet, mit THRASH zunächst als Stub und Ausgabe nur ins Log. Ziel: Das Hauptmenü läuft „blind“ durch.
3. **sceGu-Renderer** für THRASH: zuerst Menüs, dann ein Rennen mit Platzhalter-Texturen.
4. **Asset-Konverter:** FSH zu CLUT/DXT, CRP-Strecken tessellieren, LOD für Autos erzeugen.
5. **Profiling auf echter Hardware**, Hotspots nativ ersetzen (VFPU, GE-T&L), `double` → `float` mit Differentialtests.
6. **Audio-Mixer** (Media Engine), Eingabe, Speicherstände, HUD/Menüs in 16:9.
7. Speicherprofile, PSP-1000-Versuch, Beta.

---

## 9. Bewertung

| Kriterium | Bewertung |
|---|---|
| Grundsätzlich machbar? | **Ja** (PSP-2000+) |
| CPU-Leistung | Knapp. Mit Hotspot-Optimierung wahrscheinlich 25 bis 30 fps, rein rekompiliert eher 10 bis 20 fps (Schätzung) |
| Speicher | Passt auf PSP-2000+, auf der PSP-1000 kritisch |
| Grafik | Machbar mit Texturreduktion, Tessellierung und Hardware-T&L. Abstriche bei Reflexionen und Sichtweite |
| Vorarbeit der Community | Sehr gut (nfs5-web, prsche-disasm, Open-Unleashed) |
| Aufwand | Hoch: ein erfahrener Entwickler braucht 6 bis 18 Monate (Schätzung) |

**Unsicherheiten:** Die Leistungs- und Aufwandszahlen sind Schätzungen, keine Messungen. Polygonzahlen und Texturgrößen des Originals habe ich nicht belegt gefunden. Den ersten konkreten Schritt würde ich deshalb so wählen: die eigenen Spieldateien mit einem Skript auswerten (Polygone pro Auto und Strecke, Texturgrößen gesamt). Das liefert harte Zahlen für das Speicherbudget.

---

## Quellen
- [OpenUG2-PSP (GitHub)](https://github.com/jussimir-labs/OpenUG2-PSP)
- [Generation Amiga: NFSU2 native PSP conversion (05.10.2026)](https://www.generationamiga.com/2026/10/05/need-for-speed-underground-2-gets-an-ambitious-native-psp-conversion/)
- [12dm1/nfs5-web](https://github.com/12dm1/nfs5-web)
- [paintenzero/nfspu-recomp](https://github.com/paintenzero/nfspu-recomp)
- [xfynx/prsche-disasm](https://github.com/xfynx/prsche-disasm)
- [GermanAizek/nfs5-decomp](https://github.com/GermanAizek/nfs5-decomp)
- [Second-Boot/Open-Unleashed](https://github.com/Second-Boot/Open-Unleashed)
- [ESPN: Systemanforderungen PC](https://m.espn.com/vgr/pc_porsche.html)
- [NZ Herald Review](https://nzherald.co.nz/lifestyle/need-for-speed-porsche-2000/FGAVJNUFL4YUOIO7UR5FRY2DFY)
- [Wikipedia: NFS Porsche Unleashed](https://en.wikipedia.org/wiki/Need_for_Speed:_Porsche_Unleashed)
