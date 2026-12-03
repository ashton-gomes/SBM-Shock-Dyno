#!/usr/bin/env python3
"""Capture original Teensy CSV rows and plot signed axial force vs velocity.

python dynologger.py --port COM5
python dynologger.py --plot data.csv
python dynologger.py --delay-scan slow.csv fast.csv
Dependencies: numpy pandas scipy matplotlib; pyserial for live capture.

Each capture also writes <name>.firmware.json with the firmware's [MODEL],
[VFD], [TEST] and other bracketed status lines, so every CSV records the
geometry it was computed with. dyno_analysis cross-checks it.

During capture a live window shows force, speed and the F-V loop
(--no-live turns it off). Keys go to the Teensy as soon as they are pressed,
from the terminal or from the live window; see KEY_HELP.
"""
import argparse
from collections import deque
import csv
from datetime import datetime
import json
from pathlib import Path
import queue
import sys
import threading
from dyno_analysis import (add_analysis_arguments, delay_scan, parse_firmware_lines, process_file,
                           settings_from_args, sidecar_path)

# Single-key commands handled by ShockDyno.cpp (each matches a Nextion button).
KEY_HELP = [
    ("s", "Start test"),
    ("p", "Start 15 Hz test"),
    ("e/spc", "STOP ALL"),
    ("t", "Tare load cell"),
    ("z", "Zero encoder"),
    ("r", "Zero encoder + tare"),
    ("0-9", "Speed slider 0-90%"),
    ("+/=", "Hz +1"),
    ("-", "Hz -1"),
    ("f", "Jog forward"),
    ("v", "Jog reverse"),
    ("x", "Jog stop"),
    ("l", "Low-speed preset"),
    ("h", "High-speed preset"),
    ("w", "Sweep preset"),
    ("i", "Input diagnostics"),
    ("?", "Print key list"),
]

def print_key_help():
    print("Keys (act immediately, no Enter needed):")
    for key, action in KEY_HELP:
        print(f"  {key:>5}  {action}")
    print("  Jog keeps running until x or e. Ctrl+C quits the logger.")

def read_keys(send, stopped):
    """Forward terminal keys to the Teensy. Windows sends each key at once;
    elsewhere a line is sent on Enter (the firmware ignores newlines)."""
    try:
        import msvcrt
    except ImportError:
        msvcrt = None
    if msvcrt is None:
        while not stopped.is_set():
            line = sys.stdin.readline()
            if not line:
                return
            send(line)
        return
    import _thread
    import time
    while not stopped.is_set():
        if not msvcrt.kbhit():
            time.sleep(.02)
            continue
        key = msvcrt.getwch()
        if key in ("\x00", "\xe0"):      # arrow/function keys: skip the second code
            msvcrt.getwch()
        elif key == "\x03":              # Ctrl+C
            _thread.interrupt_main()
            return
        elif key.isprintable():
            send(key)

def find_teensy_port():
    import serial.tools.list_ports
    matches = [p.device for p in serial.tools.list_ports.comports()
               if "teensy" in (p.description or "").lower()
               or "pjrc" in (p.manufacturer or "").lower() or p.vid == 0x16C0]
    if len(matches) != 1:
        raise ValueError("Specify --port COMx; could not identify exactly one Teensy")
    return matches[0]

def numeric_csv_row(line, columns):
    fields = next(csv.reader([line]))
    if len(fields) != columns:
        return False
    try:
        [float(value) for value in fields]
    except ValueError:
        return False
    return True

def write_sidecar(filename, before, inside):
    lines = list(before) + list(inside)
    data = dict(csv=Path(filename).name, captured_at=datetime.now().isoformat(timespec="seconds"),
                firmware_lines_before_start=list(before), firmware_lines_in_block=list(inside),
                model=parse_firmware_lines(lines))
    sidecar_path(filename).write_text(json.dumps(data, indent=2), encoding="utf-8")

def open_live_plot(send):
    try:
        from live_plot import LivePlot
        return LivePlot(send, KEY_HELP)
    except Exception as exc:   # no display / GUI backend; capture still works
        print(f"Live plot unavailable ({exc}); continuing without it.")
        return None

def capture_test(port, baud=115200, output_dir=None, live=True):
    import serial
    directory = Path(output_dir or ".")
    directory.mkdir(parents=True, exist_ok=True)
    stopped = threading.Event()
    output = filename = header = None
    row_count = 0
    buffer = bytearray()
    recent_status = deque(maxlen=60)   # bracketed lines seen before the test
    block_status = []                  # bracketed lines inside the CSV block
    with serial.Serial(port, baud, timeout=.05) as ser:
        if hasattr(ser, "set_buffer_size"):   # Windows: large driver buffer as a backstop
            try:
                ser.set_buffer_size(rx_size=1 << 20)
            except Exception:
                pass
        write_lock = threading.Lock()

        def send(text):
            try:
                with write_lock:
                    ser.write(text.encode("utf-8"))
            except serial.SerialException:
                pass

        threading.Thread(target=read_keys, args=(send, stopped), daemon=True).start()
        print(f"Connected to {port}.")
        print_key_help()
        # Read the port on its own thread so live-plot redraws never pause it.
        # If reading stalls, the Teensy's USB buffer fills and it drops rows.
        chunks = queue.Queue()

        def pump():
            while not stopped.is_set():
                try:
                    chunk = ser.read(ser.in_waiting or 1)
                except Exception as exc:   # port closed/unplugged, or end of test data
                    chunks.put(exc)
                    return
                if chunk:
                    chunks.put(chunk)

        plot = open_live_plot(send) if live else None   # slow to open; do it before reading
        threading.Thread(target=pump, daemon=True).start()
        try:
            while True:
                if plot:
                    plot.refresh()
                try:
                    chunk = chunks.get(timeout=.05)
                except queue.Empty:
                    continue
                if isinstance(chunk, Exception):
                    raise OSError(f"Serial read failed: {chunk!r}")
                # Chunks can hold partial lines. Accumulate until newline.
                buffer.extend(chunk)
                while b"\n" in buffer:
                    line_bytes, _, remainder = buffer.partition(b"\n")
                    buffer[:] = remainder
                    line = line_bytes.decode("utf-8", errors="strict").rstrip("\r")
                    if "CSV DATA START" in line:
                        if output:
                            raise ValueError("New test started before previous CSV ended; partial capture retained")
                        filename = directory / f"dyno_test_{datetime.now():%Y%m%d_%H%M%S_%f}.csv"
                        output = filename.open("x", encoding="utf-8", newline="")
                        print(f"Capturing {filename}")
                    elif "CSV DATA END" in line:
                        if not output or header is None or not row_count:
                            raise ValueError("Capture ended without header and data")
                        output.close()
                        output = None
                        write_sidecar(filename, recent_status, block_status)
                        print(f"Saved {row_count} original samples to {filename}")
                        if plot:
                            plot.end_test(f"Saved {row_count} samples")
                            plot.refresh(force=True)
                        return str(filename)
                    elif output:
                        if line.startswith("Time_ms,"):
                            if header is not None:
                                raise ValueError("Duplicate CSV header")
                            header = next(csv.reader([line]))
                            output.write(line+"\n")
                            output.flush()
                            if plot:
                                plot.start_test(header)
                        elif line and (line[0].isdigit() or line[0] == "-"):
                            if header is None or not numeric_csv_row(line, len(header)):
                                raise ValueError("Malformed CSV row; partial capture retained")
                            output.write(line+"\n")
                            row_count += 1
                            if row_count % 100 == 0:
                                output.flush()
                            if plot:
                                plot.add_row(next(csv.reader([line])))
                        elif line:
                            if line.startswith("["):
                                block_status.append(line)
                            print(line)
                            if plot:
                                plot.add_message(line)
                    elif line:
                        if line.startswith("["):
                            recent_status.append(line)
                        print(line)
                        if plot:
                            plot.add_message(line)
        finally:
            stopped.set()
            if plot:
                plot.close()
            if output:
                output.close()
                write_sidecar(filename, recent_status, block_status)
                print(f"Incomplete capture retained: {filename}; {row_count} rows. Test not confirmed complete.")

def main():
    parser = argparse.ArgumentParser(description="Shock dyno CSV capture and F-V analysis")
    parser.add_argument("--port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--plot", help="Analyze existing CSV instead of opening hardware")
    parser.add_argument("--no-live", action="store_true", help="Do not open the live plot window during capture")
    parser.add_argument("--delay-scan", nargs="+", metavar="CSV",
                        help="Report low-speed loop width vs ADC delay for captures at different speeds")
    add_analysis_arguments(parser)
    args = parser.parse_args()
    try:
        if args.delay_scan:
            result = delay_scan(args.delay_scan, settings_from_args(args))
            print("delay_ms  " + "  ".join(f"{r['file'][-22:]:>22s}" for r in result["files"]))
            for i, d in enumerate(result["delays_ms"]):
                widths = "  ".join(f"{(r['widths_lbf'][i] if r['widths_lbf'][i] is not None else float('nan')):22.3f}"
                                   for r in result["files"])
                print(f"{d:8.1f}  {widths}")
            print("crank Hz  " + "  ".join(f"{(r['crank_hz'] or 0):22.3f}" for r in result["files"]))
            print("lag deg   " + "  ".join(f"{(r['force_lag_deg'] if r['force_lag_deg'] is not None else float('nan')):22.2f}"
                                           for r in result["files"]))
            print(f"Requirement: {result['requirement']}")
            if "speed_independent_delay_ms" in result:
                print(f"Delay with most speed-independent loop width: {result['speed_independent_delay_ms']:.1f} ms")
            if "note" in result:
                print(result["note"])
            if "lag_fit_delay_ms" in result:
                print(f"Lag-vs-speed fit: delay {result['lag_fit_delay_ms']:.1f} ms, common zero error "
                      f"{result['lag_fit_zero_error_deg']:.1f} deg (valid only if the runs share one zero; "
                      f"ADS1220 expectation ~{4.5} ms)")
            print("Report only; pass --force-delay-ms to apply.")
            return
        filename = args.plot or capture_test(args.port or find_teensy_port(), args.baud, args.output_dir,
                                                live=not args.no_live)
        process_file(filename, args)
    except KeyboardInterrupt:
        print("Capture interrupted.")
    except (ValueError, OSError) as exc:
        parser.exit(2, f"Error: {exc}\n")

if __name__ == "__main__":
    main()
