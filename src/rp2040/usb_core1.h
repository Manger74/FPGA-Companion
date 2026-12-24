#ifndef USB_CORE1_H
#define USB_CORE1_H

#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

// tells PIO-USB that its frames run on core 1, call before tusb_init()
void usb_core1_configure(void);

// starts the frames, call after tusb_init(). The task is notified
// whenever core 1 has queued an event for tuh_task()
void usb_core1_start(TaskHandle_t *task);

// [usb] burst=0 in config.ini: only one packet per endpoint and frame
void usb_core1_set_burst(bool enable);

// counters for the esp_wifi diagnostics
void usb_core1_print_stats(void);

#endif // USB_CORE1_H
