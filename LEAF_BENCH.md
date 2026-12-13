# Leaf bench tester (2013–2017 AZE0 inverter + PDM)

Firmware mode that turns the LilyGo T-CAN485 into a bench tester for a Nissan
Leaf drive stack out of the car. Only 12 V and EV-CAN are needed. You connect to
the LilyGo over WiFi and watch the inverter and PDM in a browser.

It answers four questions:

1. **Is the CAN bus healthy?** Controller state, error counters, frames/s.
2. **Is the inverter alive and talking?** 0x1DA (status, ~100 Hz) and 0x55A
   (temps, ~10 Hz) arriving, with DC bus voltage, RPM, motor and inverter
   temperatures and the status/error byte decoded.
3. **Is the inverter listening?** Turn on VCM emulation and check that the
   LilyGo's frames are ACKed and the inverter's status byte reacts.
4. **Is the PDM alive, and does it see the charge port?** 0x390/0x393
   arriving, **PP** (plug detected, 16 A or 32 A cable), **CP** (available
   power the PDM derived from the EVSE pilot duty cycle), the 0x679
   plug-in wake frame, and AC input detection.

Every other CAN ID on the bus is listed too, with its raw bytes, rate, and the
bytes that are changing highlighted. A message this firmware doesn't decode
still shows up.

## Build and flash

The mode is a build option, on by default on this branch:
`idf.py menuconfig` → *SomersetEV Telematics* →
*Leaf bench-test firmware*. Turn it off to build the normal telematics
logger again.

```bash
idf.py build flash monitor
```

Flash the SPIFFS image too if you've never flashed this board. The bench page
is built into the app, so it works without SPIFFS.

## Connect

| | |
|---|---|
| WiFi network | `LeafBench` |
| Password | `leafbench` |
| Dashboard | <http://192.168.4.1/> (or <http://leafbench.local/>) |

The page refreshes twice a second.

## Bench wiring

- **12 V permanent and ground** to the inverter, the PDM, and the LilyGo
  (T-CAN485 accepts 5–12 V). Use one common ground.
- **Ignition / wake.** The inverter and PDM won't talk without their
  ignition (IGN) input at 12 V. The PDM also wakes by itself when an EVSE
  plug goes in. Check the connector pinouts for your model year on the
  openinverter wiki before wiring.
- **EV-CAN** CAN-H/CAN-L from the inverter and PDM to the LilyGo's CAN
  terminal.
- **Termination:** with everything powered off, measure about **60 Ω** between
  CAN-H and CAN-L. 120 Ω means only one terminator. Add one at the far end.
  Near 40 Ω means one too many.
- **No HV** is needed. The inverter will report a DC bus voltage near 0 V.
  That is expected.

## Using it

1. Power the stack with IGN on and open the dashboard. With emulation
   **Off** you should see:
   - *CAN bus* ✓, error-active, frames arriving.
   - *Inverter is transmitting* ✓: 0x1DA at ~100 Hz.
   - *Inverter temperature sensors* ✓: both near room temperature.
   - *PDM is transmitting* ✓: 0x390 at ~10 Hz.

   The LilyGo ACKs frames even with emulation Off. So the inverter and PDM
   see a working bus, but nothing is sent to them.

2. **Inverter receiving:** set emulation to **Idle (key on)**. The LilyGo
   sends what a ZombieVerter sends with the key on: 0x11A, 0x1D4, 0x1F2,
   0x1DB, 0x1DC every 10 ms, and 0x50B, 0x55B, 0x59E, 0x5BC every 100 ms.
   That means Park, HV off, **0 Nm**, **0 kW**. Then:
   - *TX acked* in the CAN bus card should climb. If *TX queue full*
     climbs instead, nothing is acknowledging the LilyGo's frames.
   - Watch the inverter **status byte (0x1DA byte 6)**. Toggle emulation
     Off/Idle a few times. A status byte that changes with the VCM frames,
     especially the error bits (mask 0xB0) clearing, shows the inverter is
     reading the bus.

3. **Charge port, PP:** insert the charge connector, or a PP test plug. The
   resistor between PP and PE sets the cable rating. *PP: plug detected* should
   turn ✓ and show 16 A or 32 A.

4. **Charge port, CP:** plug in a live EVSE or a pilot simulator. *CP: EVSE
   pilot* should show the available power the PDM derived from the PWM duty
   cycle (kW, and the approximate amps). Plug detected but 0 kW means the PDM
   isn't seeing a pilot. 0x679 (plug-in wake) should also have been seen.

5. **Optional, AC input:** **Charge handshake** sends the charge-mode VCM
   frames at 0 kW. The PDM may then close S2, and the EVSE may close its
   contactor and put mains on the PDM's AC input. *AC input* then shows ~230 V
   (or ~110 V). Only do this with the AC side wired safely.

6. **Capture:** *Download capture* saves the last few thousand frames, RX and
   the LilyGo's own TX, as a SavvyCAN CSV (GVRET format).

## Safety notes

- Emulation is **Off at every boot** and never saved.
- The emulation never requests torque (0x1D4 torque field is always 0) or
  charge power (0x1F2 power byte is always 0x64 = 0 kW).
- Don't turn emulation on while another VCU, such as a ZombieVerter, is on
  the same bus. The dashboard warns you if it sees VCM/LBC IDs coming from
  another node.

## Where the decoding comes from

The message layouts and the emulated VCM/LBC frames are taken from the
ZombieVerter VCU firmware (`leafinv.cpp`, `NissanPDM.cpp`,
`NissLeafMng.cpp` in damienmaguire/Stm32-vcu):

| ID | From | Decoded |
|---|---|---|
| 0x1DA | Inverter | DC volts = 10-bit (byte 0, byte 1 bits 7-6) × 0.5 V; RPM = 15-bit signed (byte 4, byte 5 bits 7-1); status = byte 6, error if `& 0xB0` |
| 0x55A | Inverter | motor temp = byte 1 °F, inverter temp = byte 2 °F |
| 0x390 | PDM | AC present = byte 3 bits 4-3 (1 ≈ 110 V, 2 ≈ 230 V); plug (PP) = byte 5 low nibble (0x4 16 A, 0x8 32 A); available power (CP) = byte 6 × 0.1 kW; actual power = byte 1 × 0.1 kW |
| 0x393 | PDM | presence only (raw bytes in the table) |
| 0x679 | PDM | sent on EVSE plug-in (wake) |

The "≈ A" next to the CP power uses ZombieVerter's own conversion
(`byte 6 / 2.25`).
