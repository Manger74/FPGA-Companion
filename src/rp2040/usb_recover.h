#ifndef USB_RECOVER_H
#define USB_RECOVER_H

void usb_recover_poll(void);    // call regularly from the USB task


// Enumerate a device again that doesn't work anymore. May be called from any task
void usb_recover_device(uint8_t daddr);

#endif
