/*
  usb_core1.c - runs the frames of the PIO-USB host on the second core

  FreeRTOS and with it all of the Companion only use core 0 of the RP2350.
  PIO-USB is a software USB host: the CPU is busy for the whole duration of
  every transaction. With one packet per endpoint in every 1 ms frame that's
  a short interrupt, but it limits a bulk endpoint to 64 kB/s. Moving as many
  packets as fit into a frame takes most of the CPU time of a core, so the
  frames run on core 1 which has nothing else to do.

  Core 1 only runs pio_usb_host_frame(). TinyUSB itself, all its callbacks
  and everything else stay in the USB task on core 0. Both sides meet in
  - the endpoint pool of PIO-USB, see pico_pio_usb/README.md
  - the event queue of TinyUSB, which is safe to be used from both cores
  - an otherwise unused timer interrupt, which wakes up the USB task
*/

#include "tusb.h"
#include "pio_usb.h"

#include "hardware/irq.h"
#include "hardware/timer.h"
#include "hardware/sync.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/time.h"

#include "usb_core1.h"
#include "../debug.h"

#define FRAME_US       1000
#define WAKE_ALARM     3       // of TIMER1, which nothing else uses
#define CORE1_STACK    1024    // words

static TaskHandle_t *usb_task;
static uint32_t core1_stack[CORE1_STACK];

/* --------------------------------- core 1 -------------------------------- */

static volatile bool park_request, parked;

// Most of the code outside of the USB transactions is executed from flash.
// Wait here in ram with nothing else going on while core 0 writes to it.
static void __no_inline_not_in_flash_func(core1_park)(void) {
  parked = true;
  __dmb();
  while(park_request) tight_loop_contents();
  parked = false;
  __dmb();
}

static void __no_inline_not_in_flash_func(core1_main)(void) {
  save_and_disable_interrupts();   // nothing may delay a transaction

  uint32_t next = timer_hw->timerawl + FRAME_US;
  while(1) {
    int32_t left;
    while((left = (int32_t)(next - timer_hw->timerawl)) > 0)
      if(park_request) core1_park();

    // don't catch up on missed frames, e.g. after a flash write
    if(left < -FRAME_US/2) next = timer_hw->timerawl;
    next += FRAME_US;

    pio_usb_host_frame();
  }
}

// called by TinyUSB for every event queued by either core
void tuh_event_hook_cb(__attribute__((unused)) uint8_t rhport,
		       __attribute__((unused)) uint32_t eventid,
		       __attribute__((unused)) bool in_isr) {
  // core 1 can't call FreeRTOS, but it can raise an interrupt on core 0
  if(get_core_num() == 1)
    hw_set_bits(&timer1_hw->intf, 1u << WAKE_ALARM);
}

/* --------------------------------- core 0 -------------------------------- */

static void wake_irq(void) {
  hw_clear_bits(&timer1_hw->intf, 1u << WAKE_ALARM);

  BaseType_t woken = pdFALSE;
  if(*usb_task) vTaskNotifyGiveFromISR(*usb_task, &woken);
  portYIELD_FROM_ISR(woken);
}

// flash_safe_execute() (used to store the bluetooth keys) has no method of its
// own to stop the other core in this setup
static uint32_t flash_irq_state;
static bool core1_running = false;

static bool flash_core_init(__attribute__((unused)) bool init) {
  return true;
}

static int flash_enter(uint32_t timeout_ms) {
  if(core1_running) {
    absolute_time_t until = make_timeout_time_ms(timeout_ms);
    park_request = true;
    __dmb();
    while(!parked) {
      if(time_reached(until)) {
	park_request = false;
	return PICO_ERROR_TIMEOUT;
      }
    }
  }
  flash_irq_state = save_and_disable_interrupts();
  return PICO_OK;
}

static int flash_exit(__attribute__((unused)) uint32_t timeout_ms) {
  __dmb();
  park_request = false;
  while(core1_running && parked) tight_loop_contents();
  restore_interrupts(flash_irq_state);
  return PICO_OK;
}

flash_safety_helper_t *get_flash_safety_helper(void) {
  static flash_safety_helper_t helper = {
    .core_init_deinit = flash_core_init,
    .enter_safe_zone_timeout_ms = flash_enter,
    .exit_safe_zone_timeout_ms = flash_exit
  };
  return &helper;
}

void usb_core1_configure(void) {
  pio_usb_configuration_t config = PIO_USB_DEFAULT_CONFIG;
  config.skip_alarm_pool = true;
  tuh_configure(BOARD_TUH_RHPORT, TUH_CFGID_RPI_PIO_USB_CONFIGURATION, &config);
  pio_usb_host_set_frame_core(1);
}

void usb_core1_start(TaskHandle_t *task) {
  usb_task = task;

  timer_hardware_alarm_claim(timer1_hw, WAKE_ALARM);
  uint irq = timer_hardware_alarm_get_irq_num(timer1_hw, WAKE_ALARM);
  irq_set_exclusive_handler(irq, wake_irq);
  irq_set_enabled(irq, true);

  multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof(core1_stack));
  core1_running = true;
  debugf("USB host frames run on core 1");
}

void usb_core1_set_burst(bool enable) {
  pio_usb_host_set_bulk_burst(enable);
}

void usb_core1_print_stats(void) {
  debugf("USBSTAT burst in %lu (nak %lu) out %lu (nak %lu) errors %lu, longest frame %luus",
	 (unsigned long)pio_usb_bulk_burst_stats.in_packets,
	 (unsigned long)pio_usb_bulk_burst_stats.in_naks,
	 (unsigned long)pio_usb_bulk_burst_stats.out_packets,
	 (unsigned long)pio_usb_bulk_burst_stats.out_naks,
	 (unsigned long)pio_usb_bulk_burst_stats.errors,
	 (unsigned long)pio_usb_bulk_burst_stats.max_frame_us);
}
