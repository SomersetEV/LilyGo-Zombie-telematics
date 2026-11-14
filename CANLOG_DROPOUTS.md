# CAN log dropouts: findings and what to fix

For a Claude agent working in this repo. Written 14 Nov 2026 by the agent working in `SomersetEV/leaf-motor-sim`, the bench simulator for tuning the Zombie's RPM governor on Ben's Leyland 255 electric tractor. That project fits a model of the tractor from these raw CAN logs, so **every 10 ms frame matters**. A log that keeps 13 % of frames can't be used for most of the work.

## Summary

In run mode the logger keeps about **13 % of frames**. It writes them as **one 16 KB block of about 300 contiguous frames (about 0.23 s), followed by about 1.6–2 s of nothing**, over and over. Inside each block nothing is lost.

The block size equals `RAW_WRITE_CHUNK` (16 KB) in `main/sd_logger.c`. The evidence points to the SD write path sustaining only about **8 KB/s**, when the bus needs about **65 KB/s** of CSV text. CAN reception, the ISR, the file contents and the phone download all look fine.

## Evidence

The logs are on Ben's PC in `C:\Users\benay\Documents\GitHub\leaf-motor-sim\logs\`:

| File | Date | Run mode | `0x1DA` kept (10 ms message) | Median burst |
| --- | --- | --- | --- | --- |
| `R1R2R4 test.csv` | 13 Nov 2026 | 293 s | 13.1 % | 302 frames, 16,308 bytes |
| `session_0012.csv` | 7 Nov 2026 | 332 s | 14.1 % | 304 frames, 16,416 bytes |
| `session_0011.csv` | 7 Nov 2026 | 863 s, with a 440 s stretch out of run mode | 9.1 % | Not comparable: mostly short bursts outside run mode |

Measured on `R1R2R4 test.csv`:
- **Bus traffic:** about 1235 frames/s inside a burst. Lines average 54 bytes with unix-ms timestamps, so about 65 KB/s of text is needed.
- **What the file kept:** 8.3 KB/s averaged over the run.
- **No cut lines:** every line in the file is complete and well formed. The gaps fall on whole frames, so this is not a lost or corrupted block of the file, and not a transfer problem.
- **No loss inside a burst:** across 2543 consecutive `0x4A1` frames inside bursts, the rolling counter (D8) never skips. All the loss is between bursts.
- **Burst timing:** start-to-start is median 0.7 s, 90th percentile 1.9 s.

Ben fixed the logger on 10 Nov 2026, but the 13 Nov log shows the same pattern as 7 Nov. **Ben is checking which firmware build is actually on the tractor.** This working copy has uncommitted changes dated 8 Nov (`git status`), and `build/tractor_telematics.bin` is from 8 Nov. Both the committed `876e921` and the working copy use a 16 KB chunk and a 2048-frame log queue, so the explanation below fits either build.

## Why this pattern points at write speed

`can_rx_task` (priority 5) and `sd_logger_task` (priority 3) both run on core 1. They share `log_queue`, which holds 2048 frames, about 1.7 s at this bus rate.

If the card can't keep up, the queue sits full and the cycle repeats:
1. The logger takes about 300 frames off the queue quickly and formats them. The ~300 slots it frees are filled by the next ~0.23 s of arriving frames, which are contiguous.
2. At 16 KB it calls `write()` and blocks for about 1–2 s. With the queue full, every frame arriving in that time is dropped (`s_log_drops`).
3. Repeat.

The file therefore holds one contiguous 16 KB block per write, delayed by the queue's length. A deeper queue only adds delay unless average write throughput is above the bus rate.

This is a hypothesis that fits all the numbers. It is not yet confirmed on the device; the first step below confirms or kills it.

## Step 1: confirm on the device

`log_stats()` already prints the numbers that decide it every 10 s. Capture the serial console (115200) with the bus as busy as on the tractor, then compare:

| Field | If the SD path is the cause |
| --- | --- |
| `rx fr/s` | About the bus rate (about 1200) |
| `wrote fr/s` | About 150–200 |
| `max write` | About 1000–2000 ms |
| `queue peak` | 2048/2048 |
| `drops isr=` | 0 or near it |
| `drops log=` | Climbing fast |

Also record the mount line, `SD mounted. Card: <name> <MB> @ <kHz> kHz`.

If `rx fr/s` is itself low, or `drops isr` or `bus_err` are high, the cause is upstream (ISR latency, wiring) and the rest of this section doesn't apply.

**The bus has to be busy.** The leaf-motor-sim bench (simulator plus Zombie) has no BMS, shunt or charger on it, so it may carry far fewer frames than the tractor. Do either of these:
- Replay this log onto a bus with a USB-CAN adapter.
- Add a test build option that pushes synthetic `log_msg_t` frames into `log_queue` at 1500–2000 frames/s with no bus at all. This is the quickest repeatable benchmark of the SD path.

## Step 2: suspects, most likely first

1. **SPI clock or the card.** `SDSPI_HOST_DEFAULT()` asks for 20 MHz, but check `real_freq_khz` in the mount line. A card running near 400 kHz would explain everything. Try a known-good card (SanDisk High Endurance or Industrial), freshly formatted with the SD Association formatter as FAT32 with 32 KB clusters.
2. **`fsync` every second (`SYNC_INTERVAL_MS` 1000).** Each one writes the partial-sector tail (which leaves the file offset misaligned, so the next flush does a small realigning write), plus FAT and directory updates. Measure with 5 s, and with sync off, to see what it costs. Ben chose 1 s so a key-off loses little, so ask him before changing the default.
3. **Cluster allocation as the file grows.** Each new cluster needs FAT reads and writes. Preallocating the file (for example `f_expand`, or seeking ahead and truncating back at close) may help.
4. **The 1 Hz snapshot file.** It is written through stdio and fsynced on the same cadence, so the two files interleave their clusters and add FAT traffic. Disable it as a test.
5. **FATFS and SDSPI settings in `sdkconfig`.** Check the FATFS sector buffering options, and whether the SPI transfer uses DMA as intended.
6. **Core 1 starvation.** This is less likely, since the logger only blocks inside `write()`. `max write` says whether the time is spent there.

## Acceptance

- A test at 1500 frames/s with 54-byte lines (about 80 KB/s) runs for 10 min with `drops log=0` and `drops isr=0`.
- Average write throughput has at least 2× margin, so it rides out card garbage-collection pauses.
- A real run-mode log passes the checker below: `0x1DA` kept close to 100 %, no gaps over 25 ms, and `0x4A1` counter breaks 0 when GovLog is on.

### Checker (no dependencies)

```python
"""Check a session_XXXX.csv for dropped frames.   python check_canlog.py session_0053.csv"""
import sys

path = sys.argv[1]
t_1da, t_1d4, c_4a1, times, sizes = [], [], [], [], []
offset = 0  # unix ms at boot, from the first TIME_SYNC row (which may come late)
with open(path, "rb") as f:
    for line in f:
        if line.startswith(b"TIME_SYNC,"):
            p = line.split(b",")
            offset = int(p[1]) - int(p[2])
            break
with open(path, "rb") as f:
    for line in f:
        p = line.split(b",")
        if len(p) < 13 or not p[0].isdigit() or not p[1].startswith(b"0x"):
            continue
        t, cid = int(p[0]), int(p[1], 16)
        if t < 1_700_000_000_000:  # ms since boot, written before the phone set the clock
            t += offset
        times.append(t)
        sizes.append(len(line))
        if cid == 0x1DA:
            t_1da.append(t)
        elif cid == 0x1D4:
            t_1d4.append(t)
        elif cid == 0x4A1:
            c_4a1.append(int(p[12].strip(), 16))   # D8 = rolling counter
if not t_1d4:
    sys.exit("no 0x1D4 frames: the Zombie never reached run mode in this file")
t0, t1 = t_1d4[0], t_1d4[-1]
run = [t for t in t_1da if t0 <= t <= t1]
span = (t1 - t0) / 1000.0
gaps = [b - a for a, b in zip(run, run[1:])]
print(f"run mode {span:.1f} s: 0x1DA kept {len(run)} of ~{int(span * 100)} "
      f"({100.0 * len(run) / max(1, span * 100):.1f} %), longest gap {max(gaps) if gaps else 0} ms, "
      f"gaps over 25 ms: {sum(g > 25 for g in gaps)}")
breaks = sum(((b - a) % 256) != 1 for a, b in zip(c_4a1, c_4a1[1:]))
print(f"0x4A1 frames {len(c_4a1)}, counter breaks {breaks}" if c_4a1 else "no 0x4A1 (GovLog off)")
bursts, n, b, last = [], 0, 0, None
for t, s in zip(times, sizes):
    if not t0 <= t <= t1:
        continue
    if last is not None and t - last > 50:
        bursts.append((n, b))
        n, b = 0, 0
    n, b, last = n + 1, b + s, t
bursts.append((n, b))
if len(bursts) > 1:
    bursts.sort()
    m = bursts[len(bursts) // 2]
    print(f"{len(bursts)} bursts, median {m[0]} frames / {m[1]} bytes")
else:
    print("no gaps over 50 ms: continuous")
```

On the 13 Nov log it prints:

```text
run mode 293.4 s: 0x1DA kept 3849 of ~29342 (13.1 %), longest gap 4440 ms, gaps over 25 ms: 186
0x4A1 frames 3796, counter breaks 152
266 bursts, median 302 frames / 16308 bytes
```

The leaf-motor-sim repo's `tools/loglib.py <file>` gives the same information per message, if that repo is available.

## Background the fix must keep

- **Log format:** `Time Stamp,ID,Extended,Bus,LEN,D1..D8`. The timestamps are ms since boot until the phone sends `TIME`, then unix ms, with a `TIME_SYNC,<unix_ms>,<boot_ms>` row. leaf-motor-sim's `loglib.py` parses exactly this, including `TIME_SYNC`, so don't change the format without telling Ben.
- **Timestamps:** taken in the ISR (`esp_timer_get_time()`). Keep it that way; the governor analysis relies on 1 ms timing.
- **The logger is listen-only.** Ben's safety note: on this machine, extra CAN traffic has coincided with DC-DC dropouts before, so it must never transmit.
- **Ben's working rules:** commit or push only when Ben asks. Hardware results come from Ben's bench and tractor, so say what can only be checked on the device.
