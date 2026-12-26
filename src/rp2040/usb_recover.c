/*
  usb_recover.c - give USB devices another chance that failed to enumerate

  TinyUSB tries to enumerate a device once. If that fails, e.g. since a device
  is still booting or resets while everything is powered up at the same time,
  the device is ignored until it's unplugged and plugged in again. This
  regularly asks the hubs for ports with a device that isn't in use and cycles
  the power of such a port. The hub then reports the device as new.

  A device may also stop working after it has been recognized. usb_recover_device()
  does the same for it. If the hub ignores that, the hub itself is enumerated
  again with everything connected to it.

  Everything runs in the USB task.
*/

#include "tusb.h"
#include "host/hub.h"
#include "host/hcd.h"

#include "FreeRTOS.h"
#include "task.h"

#include "../debug.h"
#include "../mcu_hw.h"
#include "usb_recover.h"

#define CHECK_MS         2000   // between two checks of all ports
#define FAILED_CHECKS    3      // so often in a row without a usable device
#define POWER_OFF_MS     500
#define MAX_POWER_CYCLES 3      // per port, until a device works there

#define UMOUNT_MS        3000   // to report the device as new after that
#define MAX_PORTS        7
#define FIRST_HUB        (CFG_TUH_DEVICE_MAX + 1)

typedef struct {
  uint8_t seen;      // checks in a row with a connected but unusable device
  uint8_t cycles;    // power cycles so far
} port_state_t;

static port_state_t ports[CFG_TUH_HUB][MAX_PORTS];

static enum { ST_IDLE, ST_STATUS, ST_BUSY, ST_OFF, ST_VERIFY } state = ST_IDLE;
static uint8_t cur_hub, cur_port;      // cur_hub counts from 0
static TickType_t since;
static uint32_t status;                // reply of the hub
static volatile uint8_t requested;     // device to be enumerated again
static uint8_t expected;               // device that has to disappear

void usb_recover_device(uint8_t daddr) {
  requested = daddr;
}

// called by TinyUSB
void tuh_umount_cb(uint8_t daddr) {
  if(daddr == expected) expected = 0;
}

static bool port_in_use(uint8_t hub_addr, uint8_t port) {
  for(uint8_t a=1;a<=CFG_TUH_DEVICE_MAX+CFG_TUH_HUB;a++) {
    tuh_bus_info_t info;
    if(tuh_mounted(a) && tuh_bus_info_get(a, &info) &&
       info.hub_addr == hub_addr && info.hub_port == port)
      return true;
  }
  return false;
}

static void next_port(void) {
  state = ST_IDLE;
  since = xTaskGetTickCount();
  if(++cur_port >= MAX_PORTS) {
    cur_port = 0;
    if(++cur_hub >= CFG_TUH_HUB) cur_hub = 0;
  }
}

static void power_on_done(__attribute__((unused)) tuh_xfer_t *xfer) {
  if(expected) {
    since = xTaskGetTickCount();
    state = ST_VERIFY;
  } else
    next_port();
}

static void power_off_done(tuh_xfer_t *xfer) {
  // switch it on again in any case
  if(xfer->result != XFER_RESULT_SUCCESS)
    usb_debugf("USB: hub refused to switch port %d off", cur_port + 1);
  since = xTaskGetTickCount();
  state = ST_OFF;
}

static void status_done(tuh_xfer_t *xfer) {
  port_state_t *p = &ports[cur_hub][cur_port];
  uint8_t hub_addr = FIRST_HUB + cur_hub;

  // fails for ports the hub doesn't have. Bit 0: a device is connected
  if(xfer->result != XFER_RESULT_SUCCESS || !(status & 1)) {
    p->seen = p->cycles = 0;
    next_port();
    return;
  }

  if(port_in_use(hub_addr, cur_port + 1)) {
    if(p->cycles) usb_debugf("USB: device on port %d works now", cur_port + 1);
    p->seen = p->cycles = 0;
    next_port();
    return;
  }

  if(p->cycles >= MAX_POWER_CYCLES || ++p->seen < FAILED_CHECKS) {
    next_port();
    return;
  }

  p->seen = 0;
  p->cycles++;
  usb_debugf("USB: device on port %d of hub %d was not recognized, trying again (%d)",
	     cur_port + 1, hub_addr, p->cycles);
  state = ST_BUSY;
  if(!hub_port_clear_feature(hub_addr, cur_port + 1, HUB_FEATURE_PORT_POWER, power_off_done, 0))
    next_port();
}

void usb_recover_poll(void) {
  if(state == ST_IDLE && requested) {
    uint8_t daddr = requested;
    tuh_bus_info_t info;
    requested = 0;
    if(tuh_mounted(daddr) && tuh_bus_info_get(daddr, &info) &&
       info.hub_addr >= FIRST_HUB && info.hub_addr < FIRST_HUB + CFG_TUH_HUB &&
       info.hub_port >= 1 && info.hub_port <= MAX_PORTS) {
      cur_hub = info.hub_addr - FIRST_HUB;
      cur_port = info.hub_port - 1;
      expected = daddr;
      state = ST_BUSY;
      usb_debugf("USB: restarting device on port %d of hub %d", info.hub_port, info.hub_addr);
      if(!hub_port_clear_feature(info.hub_addr, info.hub_port, HUB_FEATURE_PORT_POWER, power_off_done, 0)) {
	expected = 0;
	next_port();
      }
      return;
    }
  }

  uint8_t hub_addr = FIRST_HUB + cur_hub;
  TickType_t age = xTaskGetTickCount() - since;

  // the hub is gone, its answer may never come
  if(!tuh_mounted(hub_addr)) {
    for(int i=0;i<MAX_PORTS;i++) ports[cur_hub][i].seen = ports[cur_hub][i].cycles = 0;
    cur_port = MAX_PORTS;
    expected = 0;
    next_port();
    return;
  }

  switch(state) {
  case ST_IDLE:
    if(age >= pdMS_TO_TICKS(CHECK_MS / MAX_PORTS)) {
      static const tusb_control_request_t base = {
	.bmRequestType_bit = { .recipient = TUSB_REQ_RCPT_OTHER, .type = TUSB_REQ_TYPE_CLASS,
			       .direction = TUSB_DIR_IN },
	.bRequest = HUB_REQUEST_GET_STATUS, .wLength = 4 };
      static tusb_control_request_t req;
      req = base;
      req.wIndex = cur_port + 1;
      status = 0;
      tuh_xfer_t xfer = { .daddr = hub_addr, .ep_addr = 0, .setup = &req,
			  .buffer = (uint8_t*)&status, .complete_cb = status_done };
      state = ST_STATUS;
      if(!tuh_control_xfer(&xfer)) next_port();
    }
    break;

  case ST_OFF:
    if(age >= pdMS_TO_TICKS(POWER_OFF_MS)) {
      state = ST_BUSY;
      if(!hub_port_set_feature(hub_addr, cur_port + 1, HUB_FEATURE_PORT_POWER, power_on_done, 0)) {
	since = xTaskGetTickCount();
	state = ST_OFF;        // must not stay off
      }
    }
    break;

  case ST_VERIFY:
    if(!expected)
      next_port();
    else if(age >= pdMS_TO_TICKS(UMOUNT_MS)) {
      expected = 0;
      if(mcu_hw_usb_msc_present())
	// a file may just be written to the drive
	usb_debugf("USB: no effect, not restarting all devices because of the USB drive");
      else {
	// as if the hub has been unplugged and plugged in again
	usb_debugf("USB: no effect, restarting all devices");
	hcd_event_device_remove(BOARD_TUH_RHPORT, false);
	hcd_event_device_attach(BOARD_TUH_RHPORT, false);
      }
      next_port();
    }
    break;

  default:
    break;
  }
}
