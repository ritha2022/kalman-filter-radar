# Answers (try first!)

## Drill 1: missing `volatile`

- **What:** the compiler sees no write to `rx_ready` inside the loop, so at `-O2` it may load it once and spin forever.
- **When:** only with optimisation on, so it works in your debug build and hangs in the release build.
- **Fix:** `volatile uint8_t rx_ready;`. For one byte on a single-core MCU this is enough. If the ISR also fills a buffer that `process_frame()` reads, you must ensure the buffer is written before the flag (a compiler barrier or the ISR-safe queue). `volatile` does not make multi-byte data atomic.

## Drill 2: torn 64-bit read

- **What:** a 32-bit MCU reads a 64-bit value in two loads. If the ISR fires between them, the two halves come from different moments.
- **When:** rarely, at the exact moment the low word wraps from 0xFFFFFFFF to 0 and the high word is not yet incremented (or the reverse). The result is off by 2^32 ms, about 49.7 days, but the bug shows up as a one-in-billions glitch.
- **Fix:** read inside a short critical section (disable interrupts, copy, enable), or read high-low-high and retry if the high words differ. Better: keep a 32-bit tick and compare with wrap-safe subtraction `(uint32_t)(now - start) > timeout`.

## Drill 3: unsigned loop counter

- **What:** `i` is unsigned, so `i >= 0` is always true. When `i` is 0 and `i--` runs it wraps to 255, and `src[255]` reads out of bounds. If `len == 0`, `len - 1` converts to 255 immediately.
- **When:** every call: the loop never ends by its own condition.
- **Fix:** `for (uint8_t i = len; i-- > 0; )` and index with `i`, or use a signed `int`. Guard `len == 0`.

## Drill 4: DLC is not a length

- **What:** `dlc` is a 4-bit code. On classic CAN, values 9 to 15 are legal and still mean 8 bytes, so `memcpy` copies up to 15 bytes into an 8-byte array. On CAN FD, codes 9 to 15 mean 12, 16, 20, 24, 32, 48 and 64 bytes.
- **When:** whenever any node on the bus sends such a frame. The field is attacker-controlled, so this is a remote stack overflow, and it is exactly the kind of bug security reviews look for.
- **Fix:** convert the code to a length with a lookup table, then `if (len > sizeof data) { reject or truncate; }` before copying.

## Drill 5: the signal spans three bytes

- **What:** start bit 12 with length 12 occupies bits 12 to 23, which is the upper nibble of byte 1 plus all of byte 2. The code builds a 16-bit value from bytes 0 and 1 only, so after `>> 12` just 4 bits remain, and the upper 8 bits of the signal are lost. The reading is wrong by a large amount whenever byte 2 is non-zero.
- **When:** only when the signal's high bits are non-zero, so it looks fine on a bench at room temperature and fails at high temperature.
- **Fix:** assemble at least 24 bits little-endian, then shift and mask:
  `uint32_t v = frame[0] | (frame[1] << 8) | ((uint32_t)frame[2] << 16); uint16_t raw = (v >> 12) & 0x0FFF;`
  Always write a test that decodes known frames from your DBC, including the extreme values.
