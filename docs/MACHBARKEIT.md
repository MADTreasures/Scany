# Machbarkeit: CR-Scan Otter direkt am Smartphone

**Ergebnis: machbar auf Android, nicht auf dem iPhone.** iOS gibt Apps keinen Zugriff auf USB-Geräte dieser Art; Android schon (USB-Host-API, ohne Root).

Stand: 24. Dezember 2026. „Belegt“ heisst: aus Herstellerangaben, USB-Deskriptoren oder quelloffenen Projekten nachvollzogen. Ein erster Versuch mit einem echten Otter (Firmware 1.1.6, Samsung-Handy mit Android 17) liegt vor; was er gezeigt hat, steht im Abschnitt [Erster Versuch am echten Gerät](#erster-versuch-am-echten-gerät). **Die Tiefenberechnung der Version 1.0.1 ist noch nicht am echten Gerät bestätigt.**

## Wie der Scanner angesprochen wird
| Punkt | Befund |
|---|---|
| USB-Kennung | Hersteller `2BC5` (Orbbec), Otter `06DA`, Otter Lite `0C04`/`0C09`, Ferret `069C`, Ferret Pro `06A1`, Raptor `06A8` |
| Aufbau | Drei Kameras als USB-Video (UVC): Tiefe/rechtes Infrarot, linkes Infrarot, Farbe; dazu ein HID-Kanal mit Bewegungssensor und Tasten |
| Steuerung | Herstellerbefehle über eine UVC-Erweiterung: Arbeitsmodus (nah/fern), Tiefe vom Chip oder Infrarot-Stereopaar, Kalibrierdaten, Projektor, LED-Ring |
| Bildrate | Höchstens 30 Bilder/s. Das ist die Grenze der Kameras, nicht des Handys |
| Warum kein fertiger Android-Treiber? | Androids Kamera-API kennt weder die Tiefenformate noch die Herstellerbefehle. Scany bringt deshalb einen eigenen Treiber mit (`core/src/usb`), der direkt über `usbfs` arbeitet |

Creality selbst erklärt, dass die Otter-Reihe nicht direkt mit Android verbunden werden kann ([Creality-Wiki](https://wiki.creality.com/en/3d-scanner/otter-series/unsupport-android-connect)). Das betrifft die Creality-App; die Schnittstelle selbst ist Standard-USB.

[CR-BYOB](https://github.com/NickLD/CR-BYOB) ersetzt die Wireless Bridge durch einen Kleinrechner, der USB über das Netzwerk weiterreicht; gescannt wird dort weiterhin mit der Creality-Software. Scany braucht diesen Umweg nicht, das Projekt lieferte aber Hinweise zu Strom und USB. Für das Protokoll waren [tribuutscan](https://github.com/barnard704344/tribuutscan), [Open3DScan](https://github.com/DerScherenmann/Open3DScan) und das [OrbbecSDK v2](https://github.com/orbbec/OrbbecSDK_v2) hilfreich.

## Strom: der kritische Punkt
Der Otter braucht im Mittel rund **1 A bei 5 V, mit Spitzen bis etwa 2,7 A**. Ein Handy liefert am USB-C-Anschluss meist 0,5 bis 0,9 A. Direkt angesteckt startet der Scanner deshalb oft gar nicht oder fällt beim Einschalten des Projektors aus.

**Zusätzlich nötig:**
1. **USB-C-Hub mit USB 3 (5 Gbit/s) und Stromeingang (Power Delivery, „PD“)**, zum Beispiel ein 6-in-1-Hub mit PD-Eingang. Der Hub muss den Strom vom Netzteil an seine USB-Anschlüsse weitergeben.
2. **USB-C-Netzteil oder Powerbank mit PD, mindestens 30 W.** Mit Powerbank bleibt alles tragbar.
3. **USB-3-Datenkabel** vom Hub zum Scanner. Ein reines Ladekabel oder USB 2 reicht nicht für alle Kameras in voller Auflösung.

```
Netzteil/Powerbank (≥ 30 W, PD) ──► PD-Eingang ┐
                                               ├─ USB-3-Hub ──► CR-Scan Otter
Handy (USB-C) ◄── Daten + Laden ───────────────┘
```

Reihenfolge: erst Strom an den Hub, dann den Scanner, zuletzt das Handy. Das Handy wird dabei gleichzeitig geladen.

Bei zu wenig Strom bricht die Verbindung ab. Die App erkennt das, nimmt die Verbindung selbst wieder auf und führt den Scan weiter.

## Erster Versuch am echten Gerät
Mit Version 1.0.0 und dem Diagnosepaket daraus:

| Punkt | Befund |
|---|---|
| Bestätigt | Erkennung, Herstellerbefehle, Betriebsartwechsel ohne Neustart, Regler, Tasten, Bewegungssensor, Farbbild, Infrarotbild; USB 3 direkt am Handy ohne Hub (896 mA angemeldet) |
| Fehler in 1.0.0 | Die App wählte die Betriebsart „Default“ (Tiefe vom Chip). Der Otter lieferte dort nur leere Tiefenbilder. Vorgesehen sind beim Otter die Betriebsarten „Binocular“: Der Rechner (hier das Handy) bestimmt die Tiefe selbst aus den beiden Infrarotkameras. So arbeitet auch VoxelForge; der Scanner meldet sich schon in dieser Betriebsart an |
| Zwei Kamerapaare | Innen ein Paar mit langer Brennweite für nah (Basis rund 50 mm), aussen eines mit kurzer Brennweite für fern (Basis 120 mm). Jedes hat eigene Kalibrierdaten; 1.0.0 nahm den falschen Satz |
| Bildlage | Die Infrarotbilder kommen seitenverkehrt, das Farbbild seitenrichtig. Die Werksdaten gelten für die seitenverkehrte Lage |
| Kalibrierplatte | 7 × 6 kleine Punkte in weitem Raster, dazu vier grössere Orientierungspunkte. 1.0.0 verwarf die Punkte, weil sie im Verhältnis zu ihrem Abstand kleiner sind als angenommen |

Version 1.0.1 rechnet deshalb beim Otter die Tiefe aus den beiden Infrarotbildern (Schnittstelle 3 ist die Bezugskamera, Schnittstelle 1 die zweite). Das Rechenmodell stützt sich auf die Kalibrierdaten des Geräts, die Anordnung der Linsen laut Handbuch und das quelloffene Projekt [VoxelForge](https://github.com/HT686/VoxelForge), das denselben Weg am echten Otter geht. Die App prüft beim Start mit einer Schnellprobe, ob die beiden Bilder so zusammenpassen wie angenommen, misst einen Zeilenversatz aus und sagt im Klartext, wenn ein Objekt zu nah oder zu weit weg ist.

## Zweiter Versuch am echten Gerät
Mit Version 1.0.1 und dem Diagnosepaket daraus (Samsung, Android 17, Otter mit Firmware 1.1.6, USB 3 direkt am Handy):

| Punkt | Befund |
|---|---|
| Bestätigt | Tiefe aus den beiden Infrarotbildern: Bildlage wie angenommen, beide Kameras belichten gleichzeitig, Zeilenversatz im Nahbereich rund 0,7 Zeilen. Kalibrierung mit der Punkteplatte: Punktabstand mit Werksdaten 29,97 mm gemessen (Soll vermutlich 30 mm), Massfehler nach der Kalibrierung 0,04 % statt 0,18 %, Ebenheit 0,15 mm |
| Rechenlast | 1.0.1 rechnete für jedes Bildpaar die volle Tiefe auf allen Prozessorkernen (40 ms je Bild schon in der Vorschau) und zeichnete die 3D-Ansicht mit der vollen Bildwiederholrate des Displays. Der Akku wurde mit rund 6 A entladen, das Handy wurde heiss und drosselte auf 5 bis 10 Bilder/s |
| Abstand | Der Suchbereich je Bild folgte dem vorigen Bild mit nur ±4 mm Spielraum. Wer den Abstand schneller änderte, verlor die Tiefe und damit die Position |
| Strom | Das Y-Kabel des Scanners versorgt nur den Scanner. Das Handy meldete „Akku, kein Ladestrom“ und speist ausserdem die USB-Seite |
| Anmeldung | Im Protokoll stand nur der letzte, erfolgreiche Versuch: Android meldete den Scanner, 0,1 s später war er verbunden. Die Fehlversuche davor (mehrfach einstecken, Stecker drehen, Neustart) waren nicht aufgezeichnet, weil das Protokoll mit der App endete |
| Tiefe vom Chip | Der Otter packt die 14-Bit-Werte mit dem höchstwertigen Bit zuerst; es sind Verschiebungen in 1/64 Pixel. 1.0.0/1.0.1 lasen sie in der falschen Bitfolge. Der Chip deckt im Nahbereich aber nur rund 14 bis 27 cm ab und bleibt deshalb eine Ausweichlösung (die Bitfolge ist in 1.0.2 noch nicht umgestellt) |

Version 1.0.2 zieht daraus diese Schlüsse:
- **Tiefe in zwei Stufen:** Eine grobe Suche auf einem Viertel der Auflösung legt je Bildkachel fest, wo fein gesucht wird; das hängt nicht mehr vom vorigen Bild ab. Für jedes Bild entsteht die Tiefe nur auf dem Raster der Anzeige und Verfolgung (320 × 200, Fenster 7 × 7), dicht (640 × 400, Fenster 9 × 9) erst für die Schlüsselbilder, aus denen das Modell entsteht. An den Rohbildern des echten Geräts gemessen (Rechner mit vier Kernen, Platte bildfüllend): 28 ms statt 106 ms je Bild bei gleicher Abdeckung (76 %); das Rauschen je Punkt beträgt dabei 0,13 mm, in den Schlüsselbildern wie bisher 0,10 bis 0,11 mm.
- **Modell:** Ins Live-Modell kommt ein Bild nur noch, wenn sich die Lage merklich geändert hat oder 80 ms vergangen sind. Das Eintragen war nach der Tiefe der grösste Einzelposten.
- **Bildrate:** Verarbeitet wird mit der gewählten Rate, vor dem Start mit höchstens 15 Bildern/s. Meldet Android eine erhöhte Gerätetemperatur, senkt Scany die Rate auf 15 und dann 10 Bilder/s und sagt das an. Die 3D-Ansicht zeichnet 30-mal je Sekunde statt bis zu 120-mal.
- **Position verloren** heisst es erst nach einer halben Sekunde ohne brauchbares Bild, nicht schon nach fünf Bildern.
- Grafikprozessor oder KI-Beschleuniger nutzt Scany für die Tiefe nicht; gerechnet wird auf den Prozessorkernen.
- Der Status nennt die mittlere Rechenzeit je Arbeitsschritt (`procStages`); sie steht damit auch im Diagnosepaket. Wie schnell und wie warm das Handy mit 1.0.2 tatsächlich wird, lässt sich nur dort ablesen.

## Anmeldung am Handy
Scany kann den Scanner erst ansprechen, wenn Android ihn als USB-Gerät meldet. Dafür muss das Handy am Anschluss die Rolle des Gastgebers übernehmen und den Scanner speisen. Liefert ein Netzteil über ein Y-Kabel schon Strom, bevor das Handy diese Rolle hat, kann das Handy sich stattdessen als Verbraucher sehen: Es lädt oder zeigt gar nichts, und kein Programm sieht den Scanner. Das ist eine Erklärung, die zu den Beobachtungen passt, **gemessen ist sie nicht**.

Darum seit 1.0.2:
- Die Startseite zeigt, was Android am Anschluss sieht: kein Gerät, ein fremdes Gerät, „Handy lädt, aber kein Gerät“ oder den Scanner – jeweils mit dem nächsten Schritt.
- Schlägt das Öffnen fehl, versucht es Scany selbst bis zu viermal neu, zuletzt mit einem Zurücksetzen des Anschlusses. Hängt ein Schritt länger als zwölf Sekunden, bietet die App einen Neustart an.
- Das Protokoll bleibt über Neustarts erhalten und steht als `verlauf.txt` im Diagnosepaket, samt allem, was Android am Anschluss gemeldet hat, und dem Zustand des USB-C-Anschlusses, soweit er lesbar ist.

Empfohlen bleibt ein Hub mit Stromeingang (siehe oben). Mit dem Y-Kabel: erst Scanner und Handy verbinden, dann das Netzteil.

## Rückfallebenen
- **USB 2:** Tiefe und Farbe laufen mit 640 × 400 Punkten; Stereo ist dann nicht möglich.
- **Tiefenquelle:** Beim Otter rechnet das Handy die Tiefe aus dem Infrarotpaar. Passen die beiden Bilder trotz sichtbarem Punktmuster in keiner Lage zusammen, wechselt die App auf die Tiefe vom Chip; bei anderen Modellen ist es umgekehrt.
- **Spiegelung:** Gerechnet wird im System des Farbbildes (seitenrichtig). Erscheint ein Scan dennoch seitenverkehrt, hilft **Neuer Scan → Erweitert → Spiegelung: Ein**.

## Was nur am echten Gerät geklärt werden kann
- ob der Scanner am Handy jetzt bei jedem Einstecken angemeldet wird und, falls nicht, was das Protokoll dazu zeigt,
- Rechenzeit, Erwärmung und Bildrate von Version 1.0.2 auf dem Handy,
- die Tiefe im Fernbereich (bestätigt ist bisher der Nahbereich),
- die erreichte Genauigkeit in der Praxis. Die 0,02 mm aus Crealitys Datenblatt sind nicht zugesagt.

Für den Fall, dass etwas davon abweicht: **Einstellungen → Diagnose → Diagnosepaket** schaltet alle Betriebsarten einmal durch und speichert je Betriebsart die Kalibrierdaten und ein gleichzeitig aufgenommenes Rohbild jeder Kamera, dazu Deskriptoren und Protokoll. Damit lässt sich der Treiber ohne das Gerät nachrechnen und gezielt anpassen.

## Kalibrierung
Bei jedem Start liest Scany die Werkskalibrierung aus dem Scanner. Unter **Einstellungen → Kalibrierung** lässt sie sich mit der mitgelieferten Punkteplatte verfeinern: acht Positionen (20 bis 39 cm, dazu vier Neigungen), Auslösung von selbst. Bestimmt werden Abstandsfehler, Wölbung und – wenn der Punktabstand der Platte eingegeben wird – der Gesamtmassstab. Scany erkennt jedes regelmässige Raster; das Muster der Otter-Platte (7 × 6 kleine Punkte, vier grössere Orientierungspunkte) ist seit 1.0.1 eigens getestet, nachgebildet nach einer Aufnahme der echten Platte. Nötig sind mindestens 9 Rasterpunkte, hell auf dunkel oder umgekehrt. Ein vollständiger Kalibrierdurchlauf am echten Gerät steht noch aus. Der QR-Code der Platte wird nicht benutzt.

Im Test mit einem absichtlich verstellten, nachgebildeten Scanner sank der Massfehler von 1,5 % auf unter 0,01 %. In Wirklichkeit begrenzen Rauschen und Haltung das Ergebnis.

Die Korrektur liegt nur auf dem Handy: Scany schreibt nie Firmware oder Kalibrierdaten in den Scanner.
