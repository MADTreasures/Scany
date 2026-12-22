# Machbarkeit: CR-Scan Otter direkt am Smartphone

**Ergebnis: machbar auf Android, nicht auf dem iPhone.** iOS gibt Apps keinen Zugriff auf USB-Geräte dieser Art; Android schon (USB-Host-API, ohne Root).

Stand: 22. Dezember 2026. „Belegt“ heisst: aus Herstellerangaben, USB-Deskriptoren oder quelloffenen Projekten nachvollzogen. **Getestet wurde mit einem Emulator auf USB-Paketebene, nicht mit einem echten Otter.** Was deshalb offen ist, steht unten.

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

## Rückfallebenen
- **USB 2:** Tiefe und Farbe laufen mit 640 × 400 Punkten; Stereo ist dann nicht möglich.
- **Tiefenquelle:** Liefert der Chip keine Tiefe, wechselt die App auf Stereo aus dem Infrarotpaar und umgekehrt.
- **Spiegelung und Ausrichtung** des Tiefenbilds werden aus den Kalibrierdaten bestimmt, mit dem Bewegungssensor geprüft und lassen sich in der Diagnose umschalten.

## Was nur am echten Gerät geklärt werden kann
- ob die Tiefenberechnung im Chip beim Otter im Nahmodus freigeschaltet ist (sonst greift Stereo),
- ob alle Regler (Belichtung, Projektor, LED-Ring) die erwarteten Nummern haben,
- ob die Firmware beim Moduswechsel neu startet und wie lange das dauert,
- die erreichte Genauigkeit in der Praxis. Die 0,02 mm aus Crealitys Datenblatt sind nicht zugesagt.

Für den Fall, dass etwas davon abweicht: **Einstellungen → Diagnose → Diagnosepaket** speichert Deskriptoren, Kalibrierdaten, Rohbilder und Protokoll. Damit lässt sich der Treiber gezielt anpassen.

## Kalibrierung
Bei jedem Start liest Scany die Werkskalibrierung aus dem Scanner. Unter **Einstellungen → Kalibrierung** lässt sie sich mit der mitgelieferten Punkteplatte verfeinern: acht Positionen (20 bis 39 cm, dazu vier Neigungen), Auslösung von selbst. Bestimmt werden Abstandsfehler, Wölbung und – wenn der Punktabstand der Platte eingegeben wird – der Gesamtmassstab. Das genaue Punktmuster der Platte war beim Entwickeln nicht nachprüfbar; Scany erkennt deshalb jedes regelmässige Raster mit mindestens 9 Punkten, hell auf dunkel oder umgekehrt. Mit der echten Otter-Platte ist das noch nicht geprüft. Der QR-Code der Platte wird nicht benutzt.

Im Test mit einem absichtlich verstellten, nachgebildeten Scanner sank der Massfehler von 1,5 % auf unter 0,01 %. In Wirklichkeit begrenzen Rauschen und Haltung das Ergebnis.

Die Korrektur liegt nur auf dem Handy: Scany schreibt nie Firmware oder Kalibrierdaten in den Scanner.
