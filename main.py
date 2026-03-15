# ============================================================
#  Z-Offset Auto-Kalibrierer v1.0
#  Pi Pico + WS2812 LED + Taster + Kupferpad
#  Kommunikation mit SKR 1.4 Turbo über UART
# ============================================================
#
#  PINBELEGUNG:
#  ┌──────────────────────────────────────────┐
#  │  GP0  (TX) ── SKR TFT RXD               │
#  │  GP1  (RX) ── SKR TFT TXD               │
#  │  GP14      ── Taster (gegen GND)         │
#  │  GP15      ── Kupferpad (Nozzle-Kontakt) │
#  │  GP16      ── WS2812 LED                 │
#  │  GND       ── Hotend-GND + Taster + LED  │
#  │  VBUS      ── WS2812 5V                  │
#  └──────────────────────────────────────────┘
#
#  LED STATUS:
#  🔵 Blau          = Bereit
#  🟡 Gelb langsam  = Homing
#  🟡 Gelb schnell  = Heizen
#  🟠 Orange        = Messung läuft
#  🟢 Grün          = Fertig, Wert gespeichert
#  🔴 Rot           = Fehler
#
#  LIBRARIES: uasyncio, neopixel (beide eingebaut)
# ============================================================

import machine
import neopixel
import uasyncio as asyncio
import utime
import re

# ── Konfiguration ────────────────────────────────────────────

NOZZLE_TEMP       = 200     # °C Messtemperatur
PROBE_X           = 100     # X-Position Messposition (Nozzle)
PROBE_Y           = 100     # Y-Position Messposition (Nozzle)
PROBE_FEEDRATE    = 30      # mm/min – Nozzle-Annäherung ans Pad
NUM_MEASURES      = 3       # Anzahl Messungen pro Kalibrierung
OUTLIER_THRESHOLD = 0.05    # mm – max. Abweichung vom Mittel
OFFSET_MIN        = -5.0    # mm – Plausibilitätsgrenze unten
OFFSET_MAX        =  0.0    # mm – Plausibilitätsgrenze oben
SERIAL_TIMEOUT    = 30000   # ms – Standard Serial-Timeout
DEBUG_SKR         = False   # True = alle SKR-Antworten ausgeben

# ── Pins ─────────────────────────────────────────────────────

PIN_BUTTON = 14
PIN_PAD    = 15
PIN_LED    = 16

# ── LED Farben ───────────────────────────────────────────────

LED_OFF    = (  0,   0,   0)
LED_BLUE   = (  0,   0,  30)
LED_YELLOW = ( 30,  20,   0)
LED_ORANGE = ( 40,  10,   0)
LED_GREEN  = (  0,  30,   0)
LED_RED    = ( 30,   0,   0)

# ── Hardware Init ─────────────────────────────────────────────

button = machine.Pin(PIN_BUTTON, machine.Pin.IN, machine.Pin.PULL_UP)
pad    = machine.Pin(PIN_PAD,    machine.Pin.IN, machine.Pin.PULL_UP)
led    = neopixel.NeoPixel(machine.Pin(PIN_LED), 1)

skr = machine.UART(0, baudrate=115200,
                   tx=machine.Pin(0),
                   rx=machine.Pin(1))

# ── LED ──────────────────────────────────────────────────────

def set_led(color):
    led[0] = color
    led.write()

async def blink_led(color, interval_ms=400):
    while True:
        set_led(color)
        await asyncio.sleep_ms(interval_ms)
        set_led(LED_OFF)
        await asyncio.sleep_ms(interval_ms)

# ── Logging ──────────────────────────────────────────────────

def log(msg):
    print(msg)

def log_skr(line):
    if DEBUG_SKR:
        print("  [SKR] " + line)

# ── Serial ───────────────────────────────────────────────────

def send(cmd):
    skr.write((cmd.strip() + '\n').encode())
    utime.sleep_ms(50)

def flush():
    utime.sleep_ms(200)
    while skr.any():
        skr.read(skr.any())

async def wait_for(keyword, timeout_ms=SERIAL_TIMEOUT):
    buf = b""
    start = utime.ticks_ms()
    while utime.ticks_diff(utime.ticks_ms(), start) < timeout_ms:
        if skr.any():
            await asyncio.sleep_ms(20)
            buf += skr.read(skr.any())
            lines = buf.split(b'\n')
            buf = lines[-1]
            for line in lines[:-1]:
                decoded = line.decode('utf-8', 'ignore').strip()
                if decoded:
                    log_skr(decoded)
                if keyword.lower() in decoded.lower():
                    return decoded
        await asyncio.sleep_ms(10)
    return None

async def wait_for_either(keywords, timeout_ms=SERIAL_TIMEOUT):
    buf = b""
    start = utime.ticks_ms()
    while utime.ticks_diff(utime.ticks_ms(), start) < timeout_ms:
        if skr.any():
            await asyncio.sleep_ms(20)
            buf += skr.read(skr.any())
            lines = buf.split(b'\n')
            buf = lines[-1]
            for line in lines[:-1]:
                decoded = line.decode('utf-8', 'ignore').strip()
                if decoded:
                    log_skr(decoded)
                for kw in keywords:
                    if kw.lower() in decoded.lower():
                        return decoded
        await asyncio.sleep_ms(10)
    return None

# ── Parser ───────────────────────────────────────────────────

def parse_z_bed(response):
    """Z aus G30: 'Bed X: 100.00 Y: 100.00 Z: 2.347'"""
    match = re.search(r'Z:\s*([-\d.]+)', response)
    return float(match.group(1)) if match else None

def parse_z_m114(response):
    """Z aus M114: 'X:100.00 Y:100.00 Z:1.823 E:0.00'"""
    match = re.search(r'Z:([-\d.]+)', response)
    return float(match.group(1)) if match else None

# ── Einzelmessung ────────────────────────────────────────────

async def single_measure(n):
    log(f";  [{n}/{NUM_MEASURES}] Fahre zu Messposition...")
    send("G1 Z10 F1000")
    await wait_for("ok")
    send(f"G1 X{PROBE_X} Y{PROBE_Y} F3000")
    await wait_for("ok")

    log(f";  [{n}/{NUM_MEASURES}] BLTouch messen...")
    send("G1 Z4 F1000")
    await wait_for("ok")
    send("G30")
    result = await wait_for_either(["Bed X:", "Probe Past"], timeout_ms=30000)

    if result is None:
        log(f";  [{n}/{NUM_MEASURES}] FEHLER: BLTouch Timeout")
        send("G1 Z10 F1000")
        return None
    if "Past" in result:
        log(f";  [{n}/{NUM_MEASURES}] FEHLER: Z Probe Past Bed")
        send("G1 Z10 F1000")
        return None

    z_bltouch = parse_z_bed(result)
    if z_bltouch is None:
        log(f";  [{n}/{NUM_MEASURES}] FEHLER: BLTouch Z-Parse fehlgeschlagen")
        send("G1 Z10 F1000")
        return None

    log(f";  [{n}/{NUM_MEASURES}] BLTouch Z = {z_bltouch:.3f}mm")

    log(f";  [{n}/{NUM_MEASURES}] Nozzle zu Pad...")
    send("G1 Z10 F1000")
    await wait_for("ok")
    send(f"G1 X{PROBE_X} Y{PROBE_Y} F3000")
    await wait_for("ok")

    log(f";  [{n}/{NUM_MEASURES}] Nozzle-Kontakt...")
    send("G1 Z4 F500")
    await wait_for("ok")
    send(f"G1 Z-2 F{PROBE_FEEDRATE}")

    timeout_start = utime.ticks_ms()
    while pad.value() == 1:
        if utime.ticks_diff(utime.ticks_ms(), timeout_start) > 15000:
            send("M410")
            send("G1 Z10 F1000")
            log(f";  [{n}/{NUM_MEASURES}] FEHLER: Kein Pad-Kontakt (Timeout)")
            return None
        await asyncio.sleep_ms(2)

    send("M410")
    await asyncio.sleep_ms(150)

    send("M114")
    result = await wait_for("X:", timeout_ms=3000)
    if result is None:
        log(f";  [{n}/{NUM_MEASURES}] FEHLER: M114 Timeout")
        send("G1 Z10 F1000")
        return None

    z_nozzle = parse_z_m114(result)
    if z_nozzle is None:
        log(f";  [{n}/{NUM_MEASURES}] FEHLER: Nozzle Z-Parse fehlgeschlagen")
        send("G1 Z10 F1000")
        return None

    offset = z_nozzle - z_bltouch
    log(f";  [{n}/{NUM_MEASURES}] Nozzle Z = {z_nozzle:.3f}mm  →  Offset = {offset:.3f}mm")

    send("G1 Z10 F1000")
    await wait_for("ok")

    return (z_bltouch, z_nozzle)

# ── Kalibrierung ─────────────────────────────────────────────

async def calibrate():

    # 1. Homing
    log("; [1/4] Homing...")
    blink_task = asyncio.create_task(blink_led(LED_YELLOW, 600))
    send("G28")
    result = await wait_for("ok", timeout_ms=60000)
    blink_task.cancel()
    set_led(LED_YELLOW)

    if result is None:
        return "FEHLER: Homing Timeout"
    flush()
    log("; [1/4] Homing OK")

    # 2. Heizen
    log(f"; [2/4] Heizen auf {NOZZLE_TEMP}°C...")
    send(f"M109 S{NOZZLE_TEMP}")   # M109 heizt und wartet bis Temp erreicht

    blink_task = asyncio.create_task(blink_led(LED_YELLOW, 200))
    # W:0 im Temperatur-Report = Wartezeit abgelaufen, Temp stabil
    result = await wait_for("W:0", timeout_ms=120000)
    if result is None:
        result = await wait_for("ok", timeout_ms=30000)
    blink_task.cancel()
    set_led(LED_ORANGE)

    if result is None:
        return "FEHLER: Heizen Timeout"
    flush()
    log(f"; [2/4] Temperatur {NOZZLE_TEMP}°C erreicht")

    # 3. Messen
    log(f"; [3/4] Starte {NUM_MEASURES} Messungen...")
    messungen = []

    for i in range(1, NUM_MEASURES + 1):
        result = await single_measure(i)
        if result is not None:
            messungen.append(result[1] - result[0])
        await asyncio.sleep_ms(200)

    if len(messungen) == 0:
        return "FEHLER: Keine Messung erfolgreich"

    # 4. Auswertung
    log("; [4/4] Auswertung...")
    log(";  Rohmessungen: " + str(["{:.3f}".format(m) for m in messungen]))

    if len(messungen) >= 3:
        avg = sum(messungen) / len(messungen)
        gefiltert  = [m for m in messungen if abs(m - avg) <= OUTLIER_THRESHOLD]
        ausreisser = [m for m in messungen if abs(m - avg) >  OUTLIER_THRESHOLD]
        if ausreisser:
            log(";  Ausreißer entfernt: " + str(["{:.3f}".format(m) for m in ausreisser]))
        else:
            log(";  Keine Ausreißer")
    else:
        gefiltert = messungen

    if len(gefiltert) == 0:
        return "FEHLER: Alle Messungen als Ausreißer gefiltert"

    offset_final = sum(gefiltert) / len(gefiltert)
    streuung     = max(gefiltert) - min(gefiltert)

    log(";  Gültige Werte: " + str(["{:.3f}".format(m) for m in gefiltert]))
    log(f";  Streuung:      {streuung:.3f}mm")
    log(f";  Endwert:       {offset_final:.3f}mm  ({len(gefiltert)}/{len(messungen)} Messungen)")

    if not (OFFSET_MIN <= offset_final <= OFFSET_MAX):
        return f"FEHLER: Offset {offset_final:.3f}mm außerhalb Plausibilitätsbereich [{OFFSET_MIN}, {OFFSET_MAX}]"

    # Aufräumen
    send("M104 S0")
    send("G1 Z20 F1000")
    await wait_for("ok")

    # Speichern
    send(f"M851 Z{offset_final:.3f}")
    await asyncio.sleep_ms(200)
    send("M500")
    await wait_for("ok")
    log(f";  M851 Z{offset_final:.3f} → EEPROM gespeichert")

    return f"OK:{offset_final:.3f}"

# ── Haupt-Loop ───────────────────────────────────────────────

async def main():
    set_led(LED_BLUE)
    log("; ================================")
    log("; Z-Offset Kalibrierer v1.0 bereit")
    log("; Taster drücken zum Starten")
    log("; ================================")

    while True:
        if button.value() == 0:
            await asyncio.sleep_ms(50)
            if button.value() == 0:
                while button.value() == 0:
                    await asyncio.sleep_ms(10)

                log("; ================================")
                log("; Starte Kalibrierung...")
                log("; ================================")
                set_led(LED_YELLOW)

                result = await calibrate()

                log("; ================================")
                if result.startswith("OK:"):
                    offset_val = result.split(":")[1]
                    log(f"; FERTIG  →  M851 Z{offset_val} gespeichert")
                    set_led(LED_GREEN)
                else:
                    log(f"; {result}")
                    set_led(LED_RED)
                log("; ================================")

                await asyncio.sleep_ms(5000)
                set_led(LED_BLUE)
                log("; Bereit – Taster drücken zum Starten")

        await asyncio.sleep_ms(20)

asyncio.run(main())


