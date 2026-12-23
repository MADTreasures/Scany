# Scany

Android-App für den 3D-Scanner **Creality CR-Scan Otter**: direkt am Smartphone scannen, nachbearbeiten, vermassen und exportieren, ohne PC und ohne Wireless Scan Bridge.

- **Verbinden:** eigener USB-Treiber, automatische Erkennung, Live-Vorschau, Fortsetzen nach Verbindungsabbruch
- **Scannen:** Live-3D-Modell, Abstandsanzeige, Verfolgung über Form, Textur oder Marker, Pause, Zurückspulen, Drehteller
- **Bearbeiten:** Punktwolke und Netz, Glätten, Störungen entfernen, Löcher schliessen, Farbe und Textur, mehrere Scans ausrichten und zusammenführen
- **Kalibrieren:** geführt mit der mitgelieferten Punkteplatte; Ergebnis mit Vorher/Nachher, jederzeit zurück auf Werkskalibrierung
- **CAD:** Ebenen, Bohrungen, Zapfen, Kugeln, Kegel, Radien, Kreise und Kanten erkennen, geometrisch exakt machen und Masse direkt eingeben
- **Prüfen und drucken:** Messwerkzeuge, Vergleich mit dem Originalscan als Farbkarte, Druckvorbereitung
- **Export:** STL, OBJ, PLY, 3MF, STEP, XYZ

> **Stand der Prüfung (Version 1.0.1):** Am echten Otter bestätigt sind Verbindung, Erkennung, Steuerung, Tasten, Bewegungssensor sowie Farb- und Infrarotbilder (Samsung, Android 17, ohne Hub). Die Tiefe rechnet Scany seit 1.0.1 selbst aus den beiden Infrarotkameras, wie es der Scanner vorsieht; dieser Teil ist mit den Kalibrierdaten des echten Geräts gegen einen nachgebildeten Scanner getestet, **am echten Gerät aber noch nicht bestätigt**. Einzelheiten: [docs/MACHBARKEIT.md](docs/MACHBARKEIT.md).

## Loslegen
1. `dist/Scany-1.0.1.apk` auf dem Handy öffnen und installieren (ersetzt eine vorhandene Version 1.0.0, Projekte bleiben erhalten). Bei Samsung vorher **Einstellungen → Sicherheit und Datenschutz → Automatische Sperre** ausschalten; sie blockiert Apps ausserhalb des Play Store.
2. Netzteil oder Powerbank (≥ 30 W, PD) an einen **USB-3-Hub mit PD-Eingang**, den Scanner an den Hub, den Hub ans Handy.
3. USB-Zugriff erlauben und „Neuer Scan“ wählen. Für kleine Objekte (bis etwa 30 cm Abstand) die Grösse **Klein** wählen, sonst **Mittel** oder **Gross**: Der Otter hat für nah und fern je ein eigenes Kamerapaar.

Ohne Hub mit eigener Stromversorgung reicht der Strom des Handys meist nicht: [warum](docs/MACHBARKEIT.md#strom-der-kritische-punkt).

## Mehr
[Machbarkeit und Hardware](docs/MACHBARKEIT.md) · [Selbst bauen](docs/BUILD.md) · [Schnittstelle App ↔ Kern](docs/NATIVE_API.md) · [Fremdbestandteile](docs/LIZENZEN.md)

Scany ist ein unabhängiges Projekt und steht in keiner Verbindung zu Creality oder Orbbec.
