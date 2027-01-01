# j2m-mice: the robot side of j2-mouse

Runs on the robot: a **Pi Zero 2** hosts a web page, a **Pico 2** (over its micro-USB cable)
reads 6 VL53L5CX ToF sensors, two wheel encoders, the IMU and the ADC, and drives the TB6612FNG.
The page shows every sensor, drives the mouse by hand, and runs the trained policy
(**Autopilot**, off until you press Start). See "Running the policy" below.

## Setup (on the Pi Zero 2)

```bash
git clone https://github.com/mxl983/j2m-mice.git
cd j2m-mice
./setup.sh
```

That one command installs `python3-serial` and `python3-numpy` (the only packages needed), flashes the prebuilt
firmware (`firmware/prebuilt/j2m_fw.uf2`) by copying it onto the Pico's boot drive, and starts the
web page as a service (it also starts on every boot). Nothing is compiled on the Pi, so it takes
under a minute and fits in the Zero 2's memory. At the end it prints the address, e.g.
`http://<hostname>.local:8080`. Open it from a phone or laptop on the same network.

The Pico must be in the Zero's **inner micro-USB port (labelled USB)**, with a data cable. The
outer port (PWR IN) is power only. A brand-new Pico 2 is flashed directly; one running this
firmware is switched into its bootloader over USB. Otherwise the script asks you to **hold BOOTSEL
and replug the Pico**, then carries on. It only ever talks to this firmware's USB device
(`j2m-mouse`), never to another Pico on the same Pi.

Later:

```bash
git pull && ./setup.sh flash    # reflash after the prebuilt firmware changes
./setup.sh web                  # restart the web page after host changes
./setup.sh build                # compile the firmware on the Pi instead (slow; needs RAM + swap)
journalctl -u j2m-web -f        # web server log
```

Rebuilding the prebuilt firmware (on a PC with the Arm GNU toolchain + Pico SDK 2.3.1):
`cmake -S firmware -B build -DPICO_SDK_PATH=... && make -C build && cp build/j2m_fw.uf2 firmware/prebuilt/`.

On a laptop without hardware: `python3 host/server.py --fake` and open http://localhost:8080.

## Bring-up checklist (what the page shows)

1. **Header**: `Pico on /dev/ttyACM0`, `S 50 Hz`, `I2C 1000 kHz` (400 kHz means the 1 MHz init
   failed and it fell back), IMU name.
2. **ToF S1-S6**: each card should show ~30 Hz and its address 0x30-0x35. Put a hand in front of one
   sensor at a time and check the right card changes. An `absent` card means that sensor didn't
   answer: press **Diagnose ToF wiring** (bus & log panel). It tests each sensor alone and senses
   each LPN wire, then prints a verdict per sensor (e.g. "check its SDA, SCL and GND").
   LPN pins: S1 GP12, S2 GP11, S3 GP10, S4 GP13, S5 GP14, S6 GP15.
   Zones are shown in the sensor's raw order. Use the flip toggles while moving a box to the left
   edge of one sensor's view to find the flip `j2mouse/brain.py zone_flip` will need.
3. **Encoders**: spin each wheel by hand. Count changes, and the A and B edge counters both climb.
   A counter stuck at 0 = that encoder wire. Lots of "bad transitions" = noise or a loose wire.
4. **Motors**: lift the wheels. Hold *A fwd*, *A rev*, *B fwd*, *B rev* (raw TB6612 channels) and
   note which wheel turns, which way, and which encoder counts. Then create
   `host/config.local.json` with whatever differs from `host/config.json`, e.g.

   ```json
   {"left_motor": "B", "invert_motor_a": true, "invert_encoder_2": true}
   ```

   and run `./setup.sh web`. Done when ▲ turns both wheels forward and both encoder speeds read
   positive.
5. **IMU** (SPI0): the header shows the chip and `@spi0`. Gyro z should read ~0 at rest and change
   sign when you turn the robot left vs right; accel should show ~9.8 on the vertical axis.
   "INT1 data-ready pulses" should run at ~100/s: 0 means the INT1 wire (GP2). Supported (auto-
   detected, SPI first, then I2C0): LSM6DSV16X (the one on this robot), MPU-6500/9250 family,
   ICM-20948, ICM-42688-P, BMI160, LSM6DS3/DSL/DSO.
6. **ADC (GP28)**: raw counts and pin voltage. If it's a battery divider, set `adc_divider` (for
   example 3.0 for a 20k/10k divider) to read the battery voltage.

If the Pico ever stalls, its watchdog resets it within 2 s; the header shows the last reset
reason ("brownout" = the supply dipped). A pin firing an impossible number of edges (floating or
noisy wire) is muted for a second and flagged "NOISY" instead of swamping the Pico.

Safety (manual driving): drive commands only last while a button or key is held. The Pi stops sending after
0.3 s without input, and the Pico stops the motors on its own if no command arrives for 0.4 s
(page closed, Wi-Fi drop, crash).

## Running the policy (Autopilot panel)

The policy is `policy/policy_best.npz` (exported from j2-mouse `out/policy_best.npz`, round 17) and
runs through the same code as the simulator: `host/j2mouse/` is a verbatim copy of j2-mouse's
numpy runtime (`brain.py`, `motion.py`, `controller.py`, `config.py`, `robot.py`). Every Pico
status packet (50 Hz) becomes one policy step: ToF frames + encoder speeds + gyro ->
`Brain.step` -> (v, ω) -> the simulator's `LowLevelController` (slew limits, wheel PI, ToF
speed limiter) on the Pi -> motor duty.

**Before the first run** (wheels lifted, use the Motors and Encoders panels):

1. Motor / encoder mapping done (checklist step 4): ▲ turns both wheels forward and both encoder
   speeds read positive. This matters: with a wheel or encoder backwards the speed loop pushes
   the wrong way. The autopilot stops if a wheel doesn't follow its command, but fix it first.
2. Sensor positions: `policy.sensor_map` in `host/config.json` says which S-number sits where.
   Default: S1 front, S2 front-left, S3 front-right, S4 left side, S5 right side, S6 rear. Put a
   hand in front of each and check.
3. Zone order: `policy.zone_flip` (`[flip rows, flip cols]`, default `[false, true]`, per sensor
   as `"S4": [true, false]`). With the page's flip toggles set that way, a box at the LEFT edge of
   a sensor's view (seen from behind the sensor) must change the LEFT column, and the top row
   must be the highest part of the view.

**Run**: robot on the floor with space around it, open the page, set max speed (start at
0.3 m/s), press **Start policy**. It stands still 1 s (gyro bias; it also works out which way up the
IMU is), then drives. It stops on **STOP**, Space, any drive button, leaving the tab, the time
limit, the page not polling for 1.5 s, late telemetry, a quiet ToF sensor, IMU or encoder faults,
or a wheel not following its command. The reason is shown in the panel and the log.

**Disabled sensors**: `tof_enabled` in `host/config.json` (`[S1..S6]`, 1 = on). Currently
`[1, 0, 0, 1, 1, 1]`: S2 and S3 (front-left / front-right) are off. The Pi tells the Pico
(`E <mask>`), which then never powers them onto the I2C bus. The policy still expects six sensors:
with `policy.disabled_fill` = `"side"` (default) each missing front-diagonal sensor is stood in by
the side sensor on the same side (78° vs 90°: nearly the same view, 3.5 cm higher); `"none"`
reports them as "no target". Front, rear and both side sensors must stay on (speed limiter and
stand-ins). Re-enable: set them back to 1 in `host/config.local.json` and run `./setup.sh web`.

Override anything in `host/config.local.json`; `"policy": {...}` merges key by key, e.g.
`{"policy": {"zone_flip": {"default": [false, true], "S6": [true, true]}}}`.

## Wiring (Pico 2)

| What | Pins |
|---|---|
| 6× VL53L5CX | 3V3, GND, SCL GP9, SDA GP8 (I2C0); INT not connected; LPN S1 GP12, S2 GP11, S3 GP10, S4 GP13, S5 GP14, S6 GP15 |
| TB6612FNG | STBY 3V3; PWMA GP16, AIN1 GP17, AIN2 GP18, BIN1 GP19, BIN2 GP20, PWMB GP21 |
| Encoders | E1A GP26, E1B GP27, E2A GP3, E2B GP22 (internal pull-ups on) |
| ADC | GP28 (ADC2) |
| IMU (SPI0) | SCL GP6 (SCK), SDA GP7 (MOSI), SDO/SA0 GP4 (MISO), CS GP5, INT1 GP2; INT2 not connected; VCC 3V3, GND |
| Pi Zero 2 ↔ Pico 2 | micro-USB (power + serial) |

Boot: all LPN low, then each sensor is brought up alone and moved from 0x29 to 0x30+n, then
gets its firmware (~1 s each) and starts ranging 4×4 @ 30 Hz (what the policy was trained on).
Sensors that kept their address from an earlier boot (Pico reset without a power cycle) are found
at their new address.

Power note: six VL53L5CX ranging continuously can draw more than the ~300 mA recommended from the
Pico's 3V3 pin. If sensors drop out or reset when all six run, power them from a separate 3.3 V
regulator (shared GND).

## Layout

```
setup.sh                 one-command setup / reflash / restart
firmware/                Pico 2 firmware (C, Pico SDK 2.3.1)
  prebuilt/j2m_fw.uf2    the built firmware that setup.sh flashes
  src/config.h           pin map, I2C speed, ToF resolution / rate, motor timeout
  src/main.c             motors, encoders, ADC, USB serial protocol (documented at the top)
  src/tof.c              VL53L5CX address assignment, init, polling
  src/imu.c              IMU auto-detect + read
  src/platform.c         I2C layer for ST's driver
  vl53l5cx/              ST VL53L5CX Ultra Lite Driver 1.3.0 (BSD-3-Clause option, unmodified)
policy/policy_best.npz   the trained policy (from j2-mouse)
host/                    Pi Zero 2 side (Python 3, pyserial, numpy)
  server.py              web server + JSON API
  autopilot.py           runs the policy on live Pico data, with the safety stops
  j2mouse/               j2-mouse's numpy runtime (copied unmodified)
  pico_link.py           serial link, protocol parser, fake Pico
  static/index.html      the page
  config.json            motor / encoder mapping, wheel size, ADC divider (override in config.local.json)
```

## Serial protocol (USB CDC, text lines)

Pico → Pi: `S` 50 Hz status (time, encoder counts and edges, ADC, gyro rad/s, accel m/s², applied
duty, INT1 pulse count), `F <sensor> <t_us> <16 distances mm> <16 statuses>` for each ToF frame (status 255 = no
target), `I ...` info and boot log. Pi → Pico: `M <dutyA> <dutyB>` (−1000..1000), `Z` zero
encoders, `I` info, `T` re-init ToF, `E <mask>` choose ToF sensors (bit 0 = S1), `D` ToF wiring
diagnostic, `B` reboot into the USB bootloader. Details at the top of `firmware/src/main.c`.
Timestamps come from the Pico's clock, as `j2mouse/brain.py` expects.
