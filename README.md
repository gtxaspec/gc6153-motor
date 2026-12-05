# gc6153-motor

Linux kernel driver for the **GC6153**, an I2C dual stepper and IR-cut driver
found on pan/tilt cameras built around the Ingenic T23N (for example the okam
QC5). One chip drives both the pan and tilt steppers, with a 5-point
acceleration and deceleration table, plus one IR-cut filter.

The driver exposes the `/dev/motor` ioctl ABI of the Ingenic SDK motor modules,
so existing userspace (thingino-motors) works unchanged, and a
`/dev/gc6153_ir_cut` node for the IR-cut. The module is named `motor.ko` for the
same reason.

![GC6153 on an okam QC5 board, next to the IR-cut connector](docs/gc6153.jpg)

It talks to the I2C adapter directly rather than binding as an I2C client, so
the same source builds on the vendor 3.10 kernel and on 7.x.

There is no public datasheet. The register map below was recovered from the
vendor `motor_iic.ko` (some vendor code calls the chip TMI8150B; the part on
the board is marked GC6153).

## Build

```sh
make KDIR=/path/to/kernel ARCH=mips CROSS_COMPILE=mipsel-linux- modules
```

## Module parameters

| Parameter | Default | Meaning |
|---|---|---|
| `i2c_bus` | 2 | SoC I2C adapter (I2C2, PB20/PB21 on T23 boards) |
| `i2c_addr` | 0x10 | 7-bit chip address |
| `hmaxstep`, `vmaxstep` | 7700, 1200 | pan and tilt travel in steps |
| `invert_x`, `invert_y` | 0 | invert an axis |
| `torque` | 0 | drive current: 0 high (0x7f), 1 medium (0x60), 2 low (0x40) |
| `poll_ms` | 100 | position poll period used to detect the end of a move |
| `ircut_day`, `ircut_night` | 2, 1 | value written to 0x16 to put the filter in (day) or take it out (night) |
| `ircut_pulse_ms` | 200 | IR-cut drive pulse length |
| `ircut_release` | 0 | send the vendor's trailing 0x16=3 pulse after the main pulse |

`modinfo motor.ko` lists every parameter.

## Register map

Write is a single `[reg][val]` transfer. Read is `[reg]`, repeated start, one
byte. The register space is 5 bits (0x00 to 0x1b used). There is no ID
register.

Two identical axis banks: tilt (Y) at 0x00, pan (X) at 0x09.

| Reg (Y / X) | Meaning |
|---|---|
| base+0 (0x00 / 0x09) | 0x10 at init |
| base+1 (0x01 / 0x0a) | drive current: 0x7f, 0x60 or 0x40 while running, 0 when stopped |
| base+2, +3, +5 | 0x04, 0x00, 0x11 at init |
| base+6 (0x06 / 0x0f) | mode: 0x22 at init, 2 run, 7 stop |
| base+7 (0x07 / 0x10) | table port, high part |
| base+8 (0x08 / 0x11) | table port, low byte; writing it pushes the word |
| 0x12, 0x13, 0x14 | 0xc0, 0x03, 0x08 at init |
| 0x17 | 0x00 then 0x13 at init (reset and enable) |
| 0x15 | IR-cut drive current, 0x7f |
| 0x16 | IR-cut state 0 to 3 |
| 0x18, 0x19 | tilt position counter, high then low |
| 0x1a, 0x1b | pan position counter, high then low |

### Init

`17=00 17=13 12=c0 13=03 14=08 00=10 01=7f 09=10 0a=3f 03=00 0c=00 02=04
0b=04 05=11 0e=11 06=22 0f=22`, 50 us after each write.

### Move

1. bank+6 = 2 (run), bank+1 = drive current.
2. Push 8 words through the table port, 10 us apart. High byte =
   `(ccw ? 0x04 : 0) | bits 9:8`, plus 0x08 on the first word; low byte = bits
   7:0 (the first word's low byte masked with 0xfe).
   - w0..w4: ramp periods. With speed multiplier m (1 fastest, 10 slowest),
     s1 = 30*m + 220 and the words are s1, 0.9 s1, 0.8 s1, 0.6 s1, 0.5 s1.
   - w5: s4 = n/8 for n <= 256 steps, else 32.
   - w6: s2 = n - 256 for n > 256, else 0 (bits 9:0).
   - w7: high byte = direction bit only, low byte = s2 >> 10.

   The chip runs 8*s4 + s2 steps. Runs shorter than 10 steps are rejected.

### Stop

bank+6 = 7, bank+1 = 0, then the 8 words 0x144, 0x0d8, 0x090, 0x060, 0x040, 0,
0, 0 with the last direction bit (0x08 on the first word).

### Position and completion

The position is `((hi << 8) | lo) << 1`, high byte read first. There is no
completion interrupt: a move is done when two consecutive polls read the same
position. There are no limit switches; homing drives each axis into its end
stop and declares that position zero.

### IR-cut

Write 0x15 = 0x7f, then pulse 0x16 as an H-bridge for 200 ms and return it to 0.
On the okam QC5, 2 puts the filter in (day) and 1 takes it out (night); one
output drives the filters of both lenses. The vendor follows the main pulse with
0x16 = 3 for 200 ms; the driver skips it unless `ircut_release=1`.

## License

GPL-2.0. See `LICENSE`.
