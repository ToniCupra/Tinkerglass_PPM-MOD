# Tinkerglass PPM-MOD

Der Sketch liegt im Ordner `GogglesHT_PPM/` (Arduino verlangt, dass Ordner und `.ino` gleich heißen).

ESP32-Firmware: Headtracking der DJI Goggles 3 (tinkerglass, Mod „ELRS Backpack“ ab 0.2.0) → PPM an der Trainerbuchse einer EdgeTX-Funke. Funktioniert unabhängig vom Funksystem (Crossfire, ELRS, …).

## Was du brauchst

- Ein ESP32-Board (klassischer ESP32; S3/C3 sollten auch gehen, nur andere Pin-Nummern)
- Arduino IDE mit **ESP32-Core 3.x** (Boardverwalter: „esp32 by Espressif“, Version 3.0 oder neuer)
- 3,5-mm-**Mono**-Klinkenstecker und ein Stück Kabel
- Stromversorgung für den ESP32 (USB-Powerbank)

## Verkabelung

| ESP32 | Klinke | TX16S |
|---|---|---|
| GPIO 25 | Spitze (Tip) | PPM-Eingang |
| GND | Hülse (Sleeve) | Masse |

Optional: Taster zwischen dem Pin für Zentrieren (Standard GPIO 0 = BOOT-Taste) und GND.

## Einrichten

1. Im Sketch `BIND_PHRASE` auf eine eigene Phrase setzen und hochladen.
2. Auf der Brille: tinkerglass mit dem Mod **ELRS Backpack ≥ 0.2.0**, dieselbe Bind-Phrase in den Einstellungen des Mods, **Head tracking** an, das DJI-WLAN der Brille aus.
3. Seriellen Monitor (115200 Baud) öffnen: Es sollten etwa **50 Pakete/s** ankommen.
4. TX16S, im Modell: *Model Setup → Trainer → Mode: Master/Jack*. Unter *System → Trainer* bzw. in den Mischern TR1 (Pan), TR2 (Tilt), TR3 (Roll) auf die Gimbal-Kanäle legen. Über einen Schalter im Mischer kannst du das Headtracking ein- und ausschalten.

## Bedienung

- **Zentrieren:** Taster drücken. Der ESP32 schaltet das HT in der Brille kurz aus und wieder an, und die Brille nimmt die aktuelle Blickrichtung als Mitte.
- **Failsafe:** Kommt 1 s lang kein Paket, gehen alle Kanäle auf 1500 µs.
- **Ausschlag:** Standard ist ±180° = ±500 µs. Für mehr Ausschlag bei kleinen Kopfbewegungen `GAIN` erhöhen, zum Beispiel 2.0 für ±90°.
- **Richtung falsch?** Mit `INVERT_PAN/TILT/ROLL` umdrehen, mit `CH_*` die Reihenfolge ändern.

## Fehlersuche

- **0 Pakete/s:** Bind-Phrase vergleichen. Die im Monitor angezeigte MAC muss auf beiden Seiten gleich sein. Ist das WLAN der Brille aus? Zeigt der Mod auf der Brille „Sending“?
- **Pakete kommen an, aber die Funke reagiert nicht:** `PPM_INVERT = true` probieren und im Trainer-Menü von EdgeTX die Werte von TR1–TR3 ansehen.

## Hinweise

- Das Protokoll stammt aus dem Quellcode des Mods (`src/espnow.c`, `msg.c`, `ptr.c`, `main.c`). MSP-Pakete und Bind-UID sind gegen den Code des Mods geprüft. Der Sketch selbst ist **noch nicht auf Hardware getestet**.
- Hast du parallel einen echten ELRS-TX-Backpack mit derselben Bind-Phrase in Betrieb, stören sich die beiden. Nimm dann eine eigene Phrase.

## Lizenz

AGPL-3.0-or-later. Das Protokoll folgt dem tinkerglass-Mod [ELRS Backpack](https://github.com/FLORIANSV35/tinkerglass-mod-backpack) (AGPL-3.0-or-later).
