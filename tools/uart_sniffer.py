#!/usr/bin/env python3
"""Show what the STM32 sends to the Pi over UART, to find out its message format.

Run on the Pi (stop main.py first, only one program can use the port):

    python3 tools/uart_sniffer.py                 # try common baud rates, 3 s each (8 s with --reset)
    python3 tools/uart_sniffer.py --baud 115200   # listen at one baud rate for 20 s
    python3 tools/uart_sniffer.py --reset         # also reset the STM32 via GPIO18 first,
                                                  # to catch a start-up message

For every baud rate it prints the raw bytes (hex) and the readable text. The right baud
rate is the one that shows clean text or a regular byte pattern. Move your hand in front of
the front sensor while it runs, so the changing value is easy to spot.
If nothing arrives at any baud rate, the firmware probably only answers on request.
"""
import argparse
import time

import serial

COMMON_BAUDS = [9600, 19200, 38400, 57600, 115200, 230400]
RESET_PIN = 18  # Pi GPIO18 -> STM32 NRST


def reset_stm32(pin):
    pin.on()          # pull NRST low
    time.sleep(0.1)
    pin.off()         # NRST high again
    print(f"[reset] STM32 reset via GPIO{RESET_PIN}")


def listen(port, baud, seconds, reset_pin):
    print(f"\n===== {baud} baud, {seconds:.0f} s =====")
    data = bytearray()
    with serial.Serial(port, baud, timeout=0.1) as ser:
        ser.reset_input_buffer()
        if reset_pin:
            reset_stm32(reset_pin)
        end = time.time() + seconds
        while time.time() < end:
            data += ser.read(256)

    if not data:
        print("(nothing received)")
        return
    printable = sum(32 <= b < 127 or b in (9, 10, 13) for b in data) / len(data)
    print(f"{len(data)} bytes, {printable:.0%} readable text")
    print("--- text ---")
    print(data[:600].decode("ascii", errors="replace"))
    print("--- hex (first 128 bytes) ---")
    print(data[:128].hex(" "))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, help="listen only at this baud rate")
    ap.add_argument("--seconds", type=float, help="listening time per baud rate")
    ap.add_argument("--reset", action="store_true", help="reset the STM32 via GPIO18 before listening")
    args = ap.parse_args()

    bauds = [args.baud] if args.baud else COMMON_BAUDS
    seconds = args.seconds or (20.0 if args.baud else 8.0 if args.reset else 3.0)
    reset_pin = None
    if args.reset:
        from gpiozero import DigitalOutputDevice

        # Stays open while listening: NRST must be held high, or the STM32 may not run.
        reset_pin = DigitalOutputDevice(RESET_PIN, active_high=False, initial_value=False)
    for baud in bauds:
        listen(args.port, baud, seconds, reset_pin)


if __name__ == "__main__":
    main()
