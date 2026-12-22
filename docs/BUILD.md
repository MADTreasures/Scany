# Scany bauen

Voraussetzungen: JDK 17 oder neuer, Android SDK 36, NDK 28.2.13676358, CMake 3.31.6 (alles über den SDK-Manager).

```sh
echo "sdk.dir=/pfad/zum/android-sdk" > local.properties
./gradlew :app:assembleRelease          # app/build/outputs/apk/release/app-release.apk
```

## Signatur
Android installiert Updates nur über eine App mit derselben Signatur. Der Schlüssel liegt nicht im Repository:

```sh
export SCANY_KEYSTORE=/pfad/scany.jks SCANY_KEYSTORE_PASSWORD=… SCANY_KEY_ALIAS=scany
./gradlew :app:assembleRelease
```
Ohne diese Variablen wird mit dem Debug-Schlüssel signiert.

## Tests
```sh
cmake -S core -B build-host -G Ninja -DSCANY_TESTS=ON && ninja -C build-host    # nativer Kern auf dem PC
ctest --test-dir build-host --output-on-failure
./gradlew :app:testDebugUnitTest -PskipNative                                   # Oberfläche
```
`test_usb` und `test_recon` verwenden einen emulierten Scanner (`core/tests/mock_otter.h`), der echte Deskriptoren, das Herstellerprotokoll und UVC-Pakete nachbildet. Er existiert nur in den Tests, nicht in der App.

## Aufbau
| Ordner | Inhalt |
|---|---|
| `core/src/usb` | Treiber: usbfs, UVC, Herstellerprotokoll, HID |
| `core/src/sensor` | Tiefe, Stereo, Kalibrierung, Marker |
| `core/src/recon` | Kameraverfolgung, Live-Modell (TSDF), Ablage, Fusion |
| `core/src/geom`, `reg`, `io` | Netz- und Punktwolkenwerkzeuge, Ausrichten, Dateiformate |
| `core/src/cad` | Formerkennung, Bemassung, STEP, Messen, Druckvorbereitung |
| `core/src/doc`, `gl`, `core/jni` | Dokument mit Undo, 3D-Ansicht, Brücke zu Kotlin |
| `app` | Oberfläche (Kotlin, Jetpack Compose) |

Der Vertrag zwischen App und Kern steht in [NATIVE_API.md](NATIVE_API.md). Zielgeräte: Android 9 oder neuer, 64 Bit, ARMv8.2 (Snapdragon 845 oder neuer; ältere Prozessoren starten die App nicht).
