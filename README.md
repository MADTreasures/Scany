# Scany

Android-App für den 3D-Scanner **Creality CR-Scan Otter**: direkt am Smartphone scannen, nachbearbeiten, vermassen und exportieren, ohne PC und ohne Wireless Scan Bridge.

- **Verbinden:** eigener USB-Treiber, automatische Erkennung, Live-Vorschau, Fortsetzen nach Verbindungsabbruch
- **Scannen:** Live-3D-Modell, Abstandsanzeige, Verfolgung über Form, Textur oder Marker, Pause, Zurückspulen, Drehteller
- **Bearbeiten:** Punktwolke und Netz, Glätten, Störungen entfernen, Löcher schliessen, Farbe und Textur, mehrere Scans ausrichten und zusammenführen
- **Kalibrieren:** geführt mit der mitgelieferten Punkteplatte; Ergebnis mit Vorher/Nachher, jederzeit zurück auf Werkskalibrierung
- **CAD:** Ebenen, Bohrungen, Zapfen, Kugeln, Kegel, Radien, Kreise und Kanten erkennen, geometrisch exakt machen und Masse direkt eingeben
- **Prüfen und drucken:** Messwerkzeuge, Vergleich mit dem Originalscan als Farbkarte, Druckvorbereitung
- **Export:** STL, OBJ, PLY, 3MF, STEP, XYZ

> **Stand der Prüfung:** Rechenkern und Treiber sind automatisch getestet, der Treiber gegen einen nachgebildeten Scanner auf USB-Paketebene. Ein Test mit einem echten Otter steht noch aus. Einzelheiten: [docs/MACHBARKEIT.md](docs/MACHBARKEIT.md).

## Loslegen
1. `dist/Scany-1.0.0.apk` auf dem Handy öffnen und installieren. Bei Samsung vorher **Einstellungen → Sicherheit und Datenschutz → Automatische Sperre** ausschalten; sie blockiert Apps ausserhalb des Play Store.
2. Netzteil oder Powerbank (≥ 30 W, PD) an einen **USB-3-Hub mit PD-Eingang**, den Scanner an den Hub, den Hub ans Handy.
3. USB-Zugriff erlauben und „Neuer Scan“ wählen.

Ohne Hub mit eigener Stromversorgung reicht der Strom des Handys meist nicht: [warum](docs/MACHBARKEIT.md#strom-der-kritische-punkt).

## Mehr
[Machbarkeit und Hardware](docs/MACHBARKEIT.md) · [Selbst bauen](docs/BUILD.md) · [Schnittstelle App ↔ Kern](docs/NATIVE_API.md) · [Fremdbestandteile](docs/LIZENZEN.md)

Scany ist ein unabhängiges Projekt und steht in keiner Verbindung zu Creality oder Orbbec.
