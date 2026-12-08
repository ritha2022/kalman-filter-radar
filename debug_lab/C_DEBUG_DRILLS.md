# C debugging drills (embedded automotive)

Read each snippet. Write down (1) what goes wrong, (2) when it goes wrong, (3) the fix. Then check `C_DEBUG_ANSWERS.md`.
These are reasoning drills. Compile and test your fix on your own machine.

## Drill 1: the flag that never comes

```c
uint8_t rx_ready = 0;

void CAN_RX_IRQHandler(void) { rx_ready = 1; }

int main(void) {
    while (!rx_ready) { /* wait */ }
    process_frame();
}
```

## Drill 2: the timestamp that jumps

```c
uint64_t ms_ticks;                          /* incremented in SysTick ISR */
void SysTick_Handler(void) { ms_ticks++; }

uint64_t now = ms_ticks;                    /* read in main, on a 32-bit MCU */
```

## Drill 3: the loop that never ends

```c
void reverse_copy(uint8_t *dst, const uint8_t *src, uint8_t len) {
    for (uint8_t i = len - 1; i >= 0; i--) {
        dst[len - 1 - i] = src[i];
    }
}
```

## Drill 4: the DLC that overflows the stack

```c
void on_can_rx(const can_frame_t *f) {
    uint8_t data[8];
    memcpy(data, f->data, f->dlc);          /* dlc is the 4-bit DLC field from the frame */
    handle(data);
}
```

## Drill 5: the signal that reads wrong

```c
/* DBC: Intel byte order, start bit 12, length 12, factor 0.1 (e.g. temperature) */
uint16_t raw  = (uint16_t)(((frame[1] << 8) | frame[0]) >> 12) & 0x0FFF;
float    temp = raw * 0.1f;
```
