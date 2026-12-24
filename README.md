# Scany

Android-App für den 3D-Scanner **Creality CR-Scan Otter**: direkt am Smartphone scannen, nachbearbeiten, vermassen und exportieren, ohne PC und ohne Wireless Scan Bridge.

- **Verbinden:** eigener USB-Treiber, automatische Erkennung, Live-Vorschau, Fortsetzen nach Verbindungsabbruch
- **Scannen:** Live-3D-Modell, Abstandsanzeige, Verfolgung über Form, Textur oder Marker, Pause, Zurückspulen, Drehteller
- **Bearbeiten:** Punktwolke und Netz, Glätten, Störungen entfernen, Löcher schliessen, Farbe und Textur, mehrere Scans ausrichten und zusammenführen
- **Kalibrieren:** geführt mit der mitgelieferten Punkteplatte; Ergebnis mit Vorher/Nachher, jederzeit zurück auf Werkskalibrierung
- **CAD:** Ebenen, Bohrungen, Zapfen, Kugeln, Kegel, Radien, Kreise und Kanten erkennen, geometrisch exakt machen und Masse direkt eingeben
- **Prüfen und drucken:** Messwerkzeuge, Vergleich mit dem Originalscan als Farbkarte, Druckvorbereitung
- **Export:** STL, OBJ, PLY, 3MF, STEP, XYZ

> **Stand der Prüfung (Version 1.0.2):** Am echten Otter bestätigt (Samsung, Android 17, Firmware 1.1.6, ohne Hub) sind Verbindung, Steuerung, Tasten, Bewegungssensor, Farb- und Infrarotbilder, **die Tiefe aus den beiden Infrarotkameras und die Kalibrierung mit der Punkteplatte** (Version 1.0.1). Version 1.0.2 senkt die Rechenlast, macht die Anmeldung des Scanners nachvollziehbar und die Verfolgung unempfindlicher gegen Abstandsänderungen. Diese Änderungen sind an den Rohbildern des echten Geräts und gegen einen nachgebildeten Scanner getestet, **am echten Gerät aber noch nicht bestätigt**. Einzelheiten: [docs/MACHBARKEIT.md](docs/MACHBARKEIT.md).

## Loslegen
1. `dist/Scany-1.0.2.apk` auf dem Handy öffnen und installieren (ersetzt eine vorhandene ältere Version, Projekte bleiben erhalten). Bei Samsung vorher **Einstellungen → Sicherheit und Datenschutz → Automatische Sperre** ausschalten; sie blockiert Apps ausserhalb des Play Store.
2. Am besten: Netzteil oder Powerbank (≥ 30 W, PD) an einen **USB-3-Hub mit PD-Eingang**, den Scanner an den Hub, den Hub ans Handy. So wird der Scanner versorgt *und* das Handy geladen.
3. Mit dem Y-Kabel des Scanners (Stromeingang am Kabel): **zuerst Scanner und Handy verbinden, das Netzteil erst danach** anstecken. Das Handy wird dabei nicht geladen.
4. „Neuer Scan“ wählen. Für kleine Objekte (bis etwa 30 cm Abstand) die Grösse **Klein** wählen, sonst **Mittel** oder **Gross**: Der Otter hat für nah und fern je ein eigenes Kamerapaar.

Erkennt das Handy den Scanner nicht, zeigt die Startseite, was Android am Anschluss sieht und was zu tun ist: [Hintergrund](docs/MACHBARKEIT.md#anmeldung-am-handy).

## Mehr
[Machbarkeit und Hardware](docs/MACHBARKEIT.md) · [Selbst bauen](docs/BUILD.md) · [Schnittstelle App ↔ Kern](docs/NATIVE_API.md) · [Fremdbestandteile](docs/LIZENZEN.md)

Scany ist ein unabhängiges Projekt und steht in keiner Verbindung zu Creality oder Orbbec.
