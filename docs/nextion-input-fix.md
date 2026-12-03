# Nextion dropped-input diagnosis and fix

Several firmware defects can explain intermittent touches being lost or appearing
to do nothing. They were identified by source inspection and host regression
tests; the physical panel and wiring were not available for verification.

## Defects found

1. **Modbus stack overwrite:** `write_coil` allocated a six-byte request but
   `modbus_send` appended its two CRC bytes at indices 6 and 7 and transmitted
   eight bytes. Those writes and reads were outside the array. Coil requests now
   have eight bytes, and the transmitter accepts only an eight-byte array
   reference, so an undersized buffer cannot compile.
2. **Commands overwrote each other:** all touches shared `pendingCmd`. While
   the drive or tare routine was waiting, later touches replaced earlier actions.
   A 32-entry FIFO now preserves ordinary actions in arrival order. Stop cancels
   preceding actions, clears pending frequency/slider changes, and remains
   latched while executing. Actions received during Stop are deliberately
   cancelled, preventing an old Start or jog press from restarting afterward.
3. **Slider handler consumed the next button:** `trigger6` waited for two raw
   slider bytes, then read whatever was next in Serial3. A missing slider value
   followed by `#`,length of another button could swallow that button's header.
   The new incremental parser validates the entire value and can recover the
   next command header, including when only one slider byte arrived.
4. **Receive stalls:** the installed EasyNextion receive function waited up to
   100 ms for partial packets and while searching for a marker. Its receive
   path has been replaced inside this project with a parser that retains partial
   frames and returns immediately. It expires abandoned fragments after 25 ms
   without blocking. UART receive storage is persistent and increased to 1024
   additional bytes.
5. **Unserviced waits and USB logging:** plain drive delays did not service
   input, and per-sample USB printf could block behind a slow reader. Drive
   delays now service Nextion and E-stop input. CSV samples are formatted first
   and written only when USB has sufficient space; skipped rows are counted.
6. **False success on communication failure:** run/stop code ignored Modbus
   return values and did not verify response CRC. Successful starts now require
   a valid acknowledgement. Timeouts or CRC errors show `VFD comm error`; Stop
   reports `VFD stop unconfirmed` if neither attempt is acknowledged.

Callbacks enqueue work; they do not read slider bytes, tare, or zero the encoder
inside the receiver. This also avoids nested actions while a drive transaction
is still executing. Page events invalidate the display cache so screen fields
are redrawn. An already-running test is not reset by a repeated Start touch.
No external library files were changed.

## Screen protocol compatibility

The existing custom trigger IDs 1–14 are preserved. The receiver accepts these
wire formats, without changing the screen's button assignments:

| Event | Example hex bytes |
| --- | --- |
| Start (trigger 1) | `23 02 54 01` |
| Stop (trigger 3) | `23 02 54 03` |
| Legacy slider, value 50 | `23 02 54 06 32 00` |
| Slider with length including its value, value 50 | `23 04 54 06 32 00` |
| Page 0 notification | `23 02 50 00` |

Slider values must be little-endian uint16 integers from 0 to 100. Invalid values
are rejected instead of clamped into an unintended speed. Native Nextion
acknowledgement, touch, coordinate, numeric and string packets are consumed
independently, so embedded marker bytes cannot masquerade as custom commands.
Native `0x65` component events do not have enough mapping information here to
replace the custom triggers. Buttons still need their original custom trigger
events. No `.HMI` or `.tft` project was present to inspect the panel configuration.

## Verification

- `test/test_nextion_input.cpp`: **12,894 checks passed**, including every UART
  split of supported packets, all 101 slider values in both formats, native
  replies containing marker bytes, truncated/malformed packets, missing slider
  data followed by Stop, timeout wrap, queue overflow, Stop priority, rapid jog
  release and 10,000 fragmented button packets.
- `test/verify_nextion_io.py`: **33 integration checks passed** against actual
  `Nextion.cpp`, `State.cpp`, `Vfd.cpp` and `Sensors.cpp`, with mocked hardware.
  Covered bursts during delayed Modbus responses, disconnected drive, bad CRC,
  valid eight-byte register/coil frames, Stop and jog release during startup,
  E-stop during startup, page cache reset, and input/Stop during tare.
- Teensy 4.1 PlatformIO firmware build passed.

To rerun the parser checks with a host C++11 compiler:

```powershell
c++ -std=c++11 -Iinclude test/test_nextion_input.cpp -o test_nextion_input.exe
./test_nextion_input.exe
```

The integration runner uses the portable Zig compiler at
`.pio/native-tools/ziglang/zig.exe`, or a path supplied in `ZIG_EXE`:

```powershell
python test/verify_nextion_io.py
pio run
```

Mocks verify firmware behavior; they do not verify electrical noise, the
panel's physical touch detection, or the real drive's response timing.

## Machine-side diagnostics and final check

The built firmware is `.pio/build/teensy41/firmware.hex`. After uploading it,
open the USB serial monitor and send `i` followed by newline. The diagnostic is:

```text
[INPUT] frames=... malformed=... timeouts=... native=...
        queue_overflow=... cancelled=... csv_skipped=...
```

- `frames` counts valid custom trigger, slider and page events received.
- `malformed` and `timeouts` identify invalid or incomplete UART packets.
- `native` counts native return packets, separate from custom triggers.
- `queue_overflow` counts ordinary actions rejected when the 32-slot queue is
  full; the display also shows `Input queue full`. Stops are accepted even then.
- `cancelled` counts queued actions invalidated or blocked by a Stop.
- `csv_skipped` counts samples not written because USB was disconnected, backed
  up, or a formatted row exceeded its buffer. ADC sequence numbers still expose
  gaps. This prioritizes input responsiveness; logging is not lossless under
  sustained USB backpressure.

Check repeated taps, slider movement followed by Stop, and rapid jog
press/release. If a failed tap does not increase custom `frames`, investigate
the screen event configuration or serial connection; a rising `native` count
alone means native events arrived without the required custom trigger. If the
frame arrives but the drive reports an error, investigate the RS-485/VFD link.

Existing controls that reject an action, such as tare during a running test,
continue to display the reason. The command queue and UART buffers are finite;
they prevent the diagnosed overwrite/framing defects and report overload,
without promising delivery under unlimited input or electrical corruption.
