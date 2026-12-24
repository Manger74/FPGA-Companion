# Pico-PIO-USB for the RP2350 builds

Copy of [adafruit/Pico-PIO-USB](https://github.com/adafruit/Pico-PIO-USB) at
commit 3994798 (MIT license), reduced to the files needed here. It is used
instead of the one in the TinyUSB tree for RP2350 boards only.

Local changes, all in `src/pio_usb_host.c`, `src/pio_usb_ll.h`,
`src/pio_usb.h`, `src/pio_usb.c` and `src/pio_usb_configuration.h`:

- `PIO_USB_HOST_BULK_BURST`: use the idle rest of each 1 ms frame for further
  packets of all bulk endpoints, IN and OUT. The original moves one packet per
  endpoint and frame, which limits a bulk endpoint to 64 kB/s.
- `pio_usb_host_frame()` may run on another core than the USB stack
  (`pio_usb_host_set_frame_core()`). The functions which change endpoints or
  touch the bus wait for the end of a running frame then.

See `../usb_core1.c` for how the Companion uses this.
