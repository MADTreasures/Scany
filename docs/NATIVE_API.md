# Schnittstelle App ↔ nativer Kern

Kotlin-Seite: `app/src/main/java/ch/scany/core/Native.kt` (`Doc`, `ViewerController`, `Viewer3D`). C++-Seite: `core/jni`.
Argumente und Ergebnisse sind JSON-Objekte. Längen in mm, Winkel in Grad, Koordinaten `[x,y,z]`, Matrizen zeilenweise (16 Zahlen).
Alle `Doc.run`-Aufrufe blockieren und werden pro Dokument serialisiert; die 3D-Ansicht zeigt das Ergebnis sofort.
Fehler: `NativeException` (deutsche Meldung), Abbruch: `CancelledException`.

## Dokument (`Doc`)
Ein Dokument hält Punktwolke und/oder Netz, das gemerkte Original (für den Vergleich), CAD-Merkmale, Auswahl und Undo-Verlauf.
Jede ändernde Operation legt automatisch einen Undo-Schritt an und liefert **Info** zurück:

`Info = {hasCloud,hasMesh,points,vertices,faces,closed,holes,components,area,volume,size:[x,y,z],center:[x,y,z],hasColor,hasTexture,hasOriginal,selected,features,canUndo,canRedo,undoName}`

| op | Argumente | Ergebnis |
|---|---|---|
| `info` | – | Info |
| `undo` / `redo` | – | Info |
| `open` / `save` | `path` (eigenes Format `.scany`, verlustfrei: Wolke, Netz, Textur, CAD-Merkmale, Original) | Info |
| `import` | `path` (.stl .obj .ply .3mf .xyz) | Info |
| `export` | `path` (Endung bestimmt Format: .stl .obj .ply .3mf .xyz .step), `what`: "mesh"\|"cloud", `scale`, `zUp`, `ascii`, `colors`, `name`, `maxFacets` (nur STEP) | `{bytes, files:[Pfade], note?, planes?, cylinders?, cones?, spheres?, facets?, solid?}` |
| `duplicate` | – | – (siehe `docMerge` mit einem Dokument) |
| **Fusion** `fuse` | `dir` (Scan-Ordner), `voxel` (mm, 0 = automatisch), `optimize` (bool, Posen global optimieren), `removeBase` (bool), `color` (bool), `minWeight` | Info + `voxel`, `frames`, `loops` ; erzeugt Punktwolke + TSDF-Zwischenstand |
| **Punktwolke** `cloud.outliers` | `k` (16), `std` (1.5) | Info + `removed` |
| `cloud.clusters` | `dist` (mm), `minFraction` (0.02) | Info + `removed` |
| `cloud.simplify` | `voxel` (mm) | Info |
| `cloud.smooth` | `radius` (mm) | Info |
| `cloud.normals` | – | Info |
| **Netz** `mesh.create` | `method`: "tsdf" (detailgetreu, Löcher bleiben) \| "poisson" (geschlossen/glatt), `depth` (8–11), `trim` (0 = wasserdicht, sonst 5–8), `faces` (Zielzahl, 0 = alle) | Info |
| `mesh.fromCloudOneTap` | `quality`: 0 schnell, 1 normal, 2 fein; `dir` optional (Textur) | Info; komplette Ein-Klick-Verarbeitung: Ausreißer, Netz, Inseln, Löcher, Glätten, Vereinfachen, Textur |
| `mesh.repair` | – | Info |
| `mesh.islands` | `minFraction`, `largestOnly` | Info + `removed` |
| `mesh.smooth` | `type`: "taubin"\|"feature" (kantenerhaltend), `iterations`, `strength` 0..1, `selection` (bool) | Info |
| `mesh.sharpen` | `amount` 0..1 | Info |
| `mesh.spikes` | `sensitivity` 0..1 | Info + `changed` |
| `mesh.simplify` | `faces` oder `percent` (1..99) oder `maxError` (mm) | Info |
| `mesh.subdivide` | – | Info |
| `mesh.remesh` | `edge` (mm) | Info |
| `mesh.holes` | – | `{holes:[{index,perimeter,diameter,center,normal}]}` |
| `mesh.fillHoles` | `maxPerimeter` (mm, 0 = alle), `mode`: "smooth"\|"flat" | Info + `filled` |
| `mesh.fillHole` | `index` (aus `mesh.holes`), `mode` | Info |
| `mesh.cut` | `n:[x,y,z]`, `d` (behalten wird n·x+d ≥ 0), `cap` (bool) | Info |
| `mesh.removeBase` | – (Grundfläche/Tisch automatisch erkennen und entfernen; auch Punktwolke) | Info + `removed` |
| `mesh.setOriginal` | – (aktuellen Stand als „Originalscan“ für Vergleiche merken) | Info |
| **Auswahl** `select.clear` / `select.all` / `select.invert` / `select.grow` / `select.shrink` / `select.connected` | – | Info |
| `select.delete` / `select.keep` | – | Info |
| **Farbe** `texture.build` | `dir`, `size` (2048/4096/8192), `correction` (bool) | Info |
| `color.adjust` | `brightness`, `contrast`, `saturation`, `temperature`, `gamma` | Info |
| `color.fromTexture` / `color.clear` | – | Info |
| **Lage** `transform` | `matrix:[16]` | Info |
| **CAD** `cad.analyze` | `tolerance` (0 = automatisch), `sensitivity` 0..1, `minArea` (0 = automatisch) | `{noise,tolerance,features:[Feature]}` |
| `cad.features` | – | `{noise,tolerance,features:[Feature]}` (leer, wenn nicht analysiert) |
| `cad.relations` | `angleTol`, `distTol` | `{relations:[{type:"parallel"\|"perpendicular"\|"coaxial"\|"equalRadius"\|"coplanar"\|"angle",a,b,value,target}]}` |
| `cad.correct` | `parallelPerpendicular`, `coaxial`, `roundDimensions`, `angleTol`, `only:[ids]` | wie `cad.features` + Info unter `info` |
| `cad.edit` | `id`, optional `diameter`,`radius`,`length`,`width`,`angle`,`offset`,`move:[x,y,z]`,`alignTo`,`alignMode`(0 parallel,1 rechtwinklig,2 koaxial) | wie oben |
| `cad.distance` | `a`,`b`,`distance` | wie oben |
| `cad.remove` | `id` | wie oben |
| `cad.addBore` / `cad.addShaft` | `point`,`axis`,`diameter`,`depth` (0 = durchgehend) bzw. `height` | wie oben |
| `cad.addBox` | `point`,`axis`,`u`,`length`,`width`,`height` (negativ = Tasche) | wie oben |
| `cad.fitSelection` | `type` (Name wie unten oder "auto") | wie oben + `id` |
| `cad.suggest` | `value`, `uncertainty` | `{value}` rundes Wunschmaß |
| **Messen** `measure.round` | `face`,`p` | `{kind:"none"\|"cylinder"\|"sphere",center,axis,diameter,rms,concave}` |
| `measure.circle` | `points:[[x,y,z]…]` (≥3) | `{ok,center,normal,diameter,rms}` |
| `measure.thickness` | `face`,`p` | `{thickness}` (−1 = keine) |
| `measure.angle` | `f1`,`f2` | `{angle}` |
| `measure.geodesic` | `a`,`fa`,`b`,`fb` | `{length,path:[[x,y,z]…]}` |
| `measure.section` | `n`,`d` | `{loops:[{length,width,height,points:[…]}]}` |
| **Vergleich** `compare.run` | `maxDist` (mm) – aktuelles Netz gegen Original | `{mean,meanAbs,rms,maxPos,maxNeg,p95,count,histogram:[…],histLo,histHi}`; Ansicht: Modus "heatmap" |
| `compare.clear` | – | Info |
| **Druck** `print.check` | `overhang` (45), `minWall` (0.8), `density` (1.24) | `{closed,holes,nonManifold,components,volume,area,size,overhangArea,contactArea,minThickness,thinFraction,weightGrams,hints:[…]}` |
| `print.prepare` | `repair`,`closeHoles`,`autoOrient`,`flatBase`,`flatBaseCut`,`overhang`,`dropToBed` | Info |
| `print.orientations` | `overhang` | `{orientations:[{index,overhangArea,contactArea,height,score}]}` |
| `print.orient` | `index` | Info |
| `print.placeOnFace` | `face` (Fläche nach unten) | Info |
| `print.hollow` | `wall`,`drain` | Info |
| `print.scale` | `factor` oder `x`,`y`,`z` | Info |

`Feature = {id,type,p,axis,u,radius,diameter,length,width,angle,concave,through,a,b,rms,maxDev,coverage,area,confidence,exact,neighbors,suggested}`
mit `type` ∈ "freeform","plane","bore","shaft","sphere","cone","fillet","circle","rectangle","edge","slot"; `suggested` = rundes Wunschmaß für den Durchmesser.

`Native.docAlign(src, dst, args)`: `mode` "auto" \| "icp" \| "points" (`src:[[..]]`, `dst:[[..]]`) \| "markers", `init:[16]`, `maxDist` → `{ok,matrix:[16],fitness,rmse}` (bewegt nichts; Lage setzt die App).
`Native.docMerge(docs, args)`: `poses:[16*n]`, `voxel` (0 = automatisch), `mesh` (bool: sofort vernetzen) → neues Dokument.

## Ansicht (`ViewerController.command`)
| cmd | Argumente | Ergebnis |
|---|---|---|
| `style` | beliebige Teilmenge: `mode`: "shaded"\|"color"\|"features"\|"heatmap"\|"xray"; `wire` (bool), `points` (bool: Punktwolke statt Netz zeigen), `pointSize`, `grid` (bool), `axes` (bool), `heatRange` (mm), `ortho` (bool), `original` (0 aus,1 überlagert,2 Teilung), `split` (0..1), `background`: [r,g,b] 0..1 | – |
| `view` | `dir`: "fit"\|"front"\|"back"\|"left"\|"right"\|"top"\|"bottom"\|"iso" | – |
| `pick` | `x`,`y` (Pixel) | `{hit, doc (Index), face, p:[…], n:[…], feature (id oder -1), snap:[…] (nächste Ecke/Kante)}` |
| `pickOriginal` | wie `pick`, trifft das Original | |
| `select` | `kind`: "lasso"\|"rect"\|"brush", `points:[x0,y0,x1,y1,…]` (Pixel), `radius` (Pixel, Pinsel), `op`: "add"\|"sub"\|"set", `through` (bool: auch verdeckte) | `{selected}` |
| `highlight` | `ids:[…]` (CAD-Merkmale) | – |
| `overlay` | `items:[…]` ersetzt alle Hilfsgeometrien: `{t:"line",a,b,color}`, `{t:"point",p,color}`, `{t:"polyline",points,color,closed}`, `{t:"circle",c,n,r,color}`, `{t:"plane",p,n,size,color}`, `{t:"axis",p,d,len,color}`; `color` "#RRGGBB" oder "#AARRGGBB" | – |
| `project` | `points:[[x,y,z]…]` | `{points:[[px,py,sichtbar 0/1]…]}` für Compose-Beschriftungen |
| `clip` | `enabled`,`n`,`d` (nur Anzeige: Schnittebene) | – |
| `screenshot` | `path` (PNG), `w`,`h` | `{ok}` (wird beim nächsten Zeichnen erzeugt) |
| `inset` | `top`,`bottom` (Pixel, von Leisten verdeckt) – Modell wird im freien Bereich zentriert | – |
| `follow` | `mode`: "free"\|"scanner" (beim Scannen der Scannerlage folgen) | – |

## Scanner (`Native.scanner*`)
`scannerOpen(fd, rawDescriptors, {"dir":…,"speed":"super|high|…","api":…})` – die App öffnet das Gerät über `UsbManager`, beansprucht alle Schnittstellen (`claimInterface(force=true)`) und übergibt Dateideskriptor und Rohdeskriptoren. Fehler → `NativeException`.
Mit `"reset": true` setzt der Kern den Anschluss vorher zurück (`USBDEVFS_RESET`); die App nutzt das beim letzten selbsttätigen Versuch. `logDrain(nr)` liefert die Protokollzeilen des Kerns ab Zeile `nr` (erstes Element: nächste Nummer); die App schreibt sie in ihr dauerhaftes Protokoll.

Erneute Verbindung nach Trennung: altes Handle mit `{"cmd":"handover"}` siehe unten, dann `scannerOpen` mit `"resume": altesHandle` – ein laufender Scan geht damit weiter.

`scannerCommand(h, cmd, args)`:
| cmd | Argumente |
|---|---|
| `info` | → `{model,serial,firmware,pid,usb,modes:[…],streams:[…],controls:[{key,label,value,min,max,step,def}],calibration:{baseline,…},imu:bool,colorOk,ledOk}` |
| `configure` | `mode`: "object"\|"face"\|"body", `size`: "small"\|"medium"\|"large", `track`: "geometry"\|"texture"\|"marker"\|"hybrid", `accuracy`: "fast"\|"high", `voxel` (mm, 0 = automatisch), `depthSource`: "auto"\|"chip"\|"stereo", `fps`: 15\|30 , `color` (bool), `turntable` (bool), `removeBase` (bool) |
| `preview.start` / `preview.stop` | Kameras an/aus (ohne Aufzeichnung) |
| `thermal` `{level}` | Wärmestufe des Handys (Android `PowerManager.getCurrentThermalStatus`, 0–6). Ab 2 verarbeitet der Kern höchstens 15, ab 3 höchstens 10 Bilder/s |
| `scan.start` | `dir` (leerer Ordner für diesen Scan) |
| `scan.pause` / `scan.resume` / `scan.stop` (schließt Aufzeichnung ab) / `scan.cancel` (verwirft) | |
| `scan.rewind` | `frames` – letzte Schlüsselbilder zurücknehmen |
| `set` | `key`,`value` – Regler aus `info.controls` ("irExposure","irGain","irAuto","colorExposure","colorAuto","colorGain","wbAuto","wb","fillLight","led") |
| `calibrate.plane` | – misst eine Ebene (Wand/Platte vor dem Scanner) → `{rms, distance, scaleHint}` Genauigkeitsprüfung |
| `board.start` | Kalibrierung mit der Punkteplatte beginnen (schaltet Kameras und Werkswerte ein); Aufnahmen entstehen von selbst |
| `board.status` | → `{active,done,step,steps,have,need,text,direction,target,hint,good,distance,tilt,dots,seen:[x0,y0,…] (0..1 im Farbbild)}` |
| `board.solve` | `pitch` (mm, 0 = unbekannt) → `{ok,message,absolute,pitchMeasured,pitch,scaleBefore,scaleAfter (%),flatBefore,flatAfter (mm)}` |
| `board.apply` / `board.cancel` / `board.reset` | speichern (`calibration.json`, je Seriennummer und Tiefenquelle) / verwerfen / Werkswerte. Gespeichertes steht in `info.board` |
| `mirror` | `value`: "auto"\|"on"\|"off". "auto"/"off": gerechnet wird im System des Farbbildes (seitenrichtig). "on": im Werkssystem der Infrarotkameras, das Ergebnis ist dazu seitenverkehrt. Startet die Vorschau neu; während eines Scans wirkungslos |
| `diag.dump` | `dir` – Deskriptoren, Kalibrierdaten, Protokoll und Rohbilder für die Fehlersuche → `{files:[…]}`. Ohne laufenden Scan schaltet der Kern dabei jede Betriebsart einmal ein (nah/fern × Stereo/Chip), liest ihre Werksdaten und sichert ein gleichzeitig aufgenommenes Rohbild je Kamera (`nah_stereo_…`, `fern_chip_…`); danach läuft die Vorschau wie zuvor. Dauert bis etwa 30 s |

`scannerStatus(h)` (10 Hz abfragen) →
`{state:"connecting"|"ready"|"starting"|"preview"|"scanning"|"paused"|"error"|"lost", error, model, fpsDepth, fpsColor, fpsIr, fpsTrack, fpsCap (Obergrenze der verarbeiteten Bilder/s: gewählte Rate, in der Vorschau höchstens 15, bei Wärme weniger), thermal, procMs, procStages (mittlere ms je Bild: Stereo, Tiefe, Farbe, Verfolgung gesamt, Schlüsselbild, Anzeige, dann Lage bestimmen, ins Modell übernehmen, Live-Netz – jeweils aus der letzten Aufnahme), fpsScan, procMsScan (Bildrate und ms je Bild während der letzten Aufnahme), dropped, mbps, distance (mm, Mitte), distanceState:-2..2 (−2 viel zu nah, 0 optimal, 2 viel zu weit), rangeMin, rangeMax, tracking:"none"|"good"|"weak"|"lost", trackHint, fitness, keyframes, frames, points, triangles, size:[x,y,z], voxel, markers, irExposure, irGain, imu, coverage (0..1 gültige Tiefenpixel), depthSource ("stereo"\|"chip"), depthHint (Klartext, warum gerade keine Tiefe entsteht, z. B. „Zu nah …“; fehlt, wenn nichts Besonderes vorliegt), stereoLayout (0..3: Lage des zweiten Infrarotbildes), stereoConfirmed, stereoRows (ausgeglichener Zeilenversatz), mode, buttons:[{code,seq}], memoryMb, usbErrors, warnings:[…]}`

`scannerPreview(h, kind, bitmap)`: kind 0 Farbe, 1 Infrarot, 2 Tiefe (Falschfarben) in eine ARGB_8888-Bitmap (beliebige Größe, 16:10) → laufende Bildnummer, −1 = kein Bild.

## Scan-Ordner
`scan.json` (Einstellungen, Kalibrierung, Posen), `frames.bin` (Schlüsselbilder: Tiefe verlustfrei gepackt, Farbe als JPEG, Marker), `preview.ply`.
