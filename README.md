# Tinkerglass PPM-MOD

ESP32-Firmware: Headtracking der DJI Goggles 3 (tinkerglass, Mod „ELRS Backpack“ ab 0.2.0) → **SBUS** am AUX-Port einer EdgeTX-Funke. Funktioniert unabhängig vom Funksystem (Crossfire, ELRS, …), weil das Signal als Trainer-Eingang ankommt.

Der Sketch liegt im Ordner `GogglesHT_SBUS/`. Arduino verlangt, dass Ordner und `.ino`-Datei gleich heißen.

> Der Name des Repos stammt noch aus der ersten Version mit PPM-Ausgang. Diese Version gibt SBUS aus.

## Was du brauchst

- Ein ESP32-Board (klassischer ESP32; S3/C3 sollten auch gehen, nur andere Pin-Nummern)
- Arduino IDE mit **ESP32-Core 3.x** (Boardverwalter: „esp32 by Espressif“, Version 3.0 oder neuer)
- Ein Kabel mit dem passenden Stecker für den AUX-Port der TX16S

## Verkabelung (TX16S, AUX1 oder AUX2)

| ESP32 | AUX-Port TX16S |
|---|---|
| GPIO 17 (SBUS-TX) | RX |
| GND | GND |
| 5V / VIN | 5V (nur mit *Port Power* an, siehe unten) |

TX vom AUX-Port bleibt frei. Die Pinbelegung des Steckers prüfst du am besten im Handbuch der TX16S oder mit dem Multimeter. Der AUX-Port arbeitet mit 3,3 V und passt damit direkt zum ESP32.

**Wichtig:** Auf der TX16S erwartet der AUX-Port normale UART-Pegel (Ruhe HIGH), also „inverted SBUS“. Das ist die Standardeinstellung im Sketch (`SBUS_INVERT = false`). Echtes SBUS (Ruhe LOW) funktioniert dort nicht. Der Modulschacht kommt nicht in Frage, weil dort das Crossfire-Modul steckt.

Optional: Taster zwischen dem Pin für Zentrieren (Standard GPIO 0 = BOOT-Taste) und GND.

## Einrichten

1. Im Sketch `BIND_PHRASE` auf eine eigene Phrase setzen und hochladen.
2. Auf der Brille: tinkerglass mit dem Mod **ELRS Backpack ≥ 0.2.0**, dieselbe Bind-Phrase in den Einstellungen des Mods, **Head tracking** an, das DJI-WLAN der Brille aus.
3. Seriellen Monitor (115200 Baud) öffnen: Es sollten etwa **50 Pakete/s** ankommen.
4. TX16S:
   - *System → Hardware → Serial port*: AUX1 (oder AUX2) auf **SBUS Trainer**. Für Strom aus der Funke zusätzlich **Port Power** an.
   - *Model → Model Setup → Trainer → Mode*: **Master/Serial**.
   - Im Trainer-Menü bzw. in den Mischern TR1 (Pan), TR2 (Tilt), TR3 (Roll) auf die Gimbal-Kanäle legen. Über einen Schalter (Special Function *Trainer*) kannst du das Headtracking ein- und ausschalten.

Hat deine Firmware Bluetooth, ist AUX2 belegt und nur AUX1 frei.

## Bedienung

- **Zentrieren:** Taster drücken. Der ESP32 schaltet das HT in der Brille kurz aus und wieder an, und die Brille nimmt die aktuelle Blickrichtung als Mitte.
- **Failsafe:** Kommt 1 s lang kein Paket, gehen alle Kanäle auf Mitte und der SBUS-Rahmen meldet Failsafe.
- **Ausschlag:** Standard ist ±180° = voller Ausschlag. Für mehr Ausschlag bei kleinen Kopfbewegungen `GAIN` erhöhen, zum Beispiel 2.0 für ±90°.
- **Richtung falsch?** Mit `INVERT_PAN/TILT/ROLL` umdrehen, mit `CH_*` die Reihenfolge ändern.

## Fehlersuche

- **0 Pakete/s:** Bind-Phrase vergleichen. Die im Monitor angezeigte MAC muss auf beiden Seiten gleich sein. Ist das WLAN der Brille aus? Zeigt der Mod auf der Brille „Sending“?
- **Pakete kommen an, aber die TR-Werte bewegen sich nicht:** RX/TX vertauscht? Serial Port wirklich auf *SBUS Trainer*? Notfalls `SBUS_INVERT` umstellen.

## Hinweise

- Das Protokoll stammt aus dem Quellcode des Mods (`src/espnow.c`, `msg.c`, `ptr.c`, `main.c`). MSP-Pakete und Bind-UID sind gegen den Code des Mods geprüft, der SBUS-Rahmen gegen einen Referenz-Decoder. Der Sketch selbst ist **noch nicht auf Hardware getestet**.
- Hast du parallel einen echten ELRS-TX-Backpack mit derselben Bind-Phrase in Betrieb, stören sich die beiden. Nimm dann eine eigene Phrase.

## Lizenz

AGPL-3.0-or-later. Das Protokoll folgt dem tinkerglass-Mod [ELRS Backpack](https://github.com/FLORIANSV35/tinkerglass-mod-backpack) (AGPL-3.0-or-later).
