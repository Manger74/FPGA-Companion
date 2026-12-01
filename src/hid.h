/* hid.h */

#ifndef _HID_H
#define _HID_H

#include <stdbool.h>
#include "hidparser.h"

struct hid_kbd_state_S {
  unsigned char last_report[8];	
};

struct hid_mouse_state_S {
};

#define NO_JOYSTICK     255

struct hid_joystick_state_S {
  unsigned char last_state;
  unsigned char js_index;
  int last_state_x;
  int last_state_y;
  unsigned char last_state_btn_extra;
};

struct hid_consumer_state_S {
  uint32_t last_state;
};

typedef union {
  struct hid_kbd_state_S kbd;
  struct hid_mouse_state_S mouse;
  struct hid_joystick_state_S joystick;  
  struct hid_consumer_state_S consumer;  
} hid_state_t;

void hid_parse(const hid_report_t *report, hid_state_t *state, uint8_t const* data, uint16_t len);

void kbd_parse(const hid_report_t *report, struct hid_kbd_state_S *state, const unsigned char *buffer, int nbytes);
void kbd_release_all(struct hid_kbd_state_S *state);
void hid_set_key_mapping(uint8_t key_from, uint8_t mod_from, uint8_t key_to, uint8_t mod_to);
bool hid_get_key_mapping_index(int index, uint8_t *from, uint8_t *from_mod, uint8_t *to, uint8_t *to_mod);

void mouse_parse(const hid_report_t *report, struct hid_mouse_state_S *state, const unsigned char *buffer, int nbytes);

void joystick_parse(const hid_report_t *report, struct hid_joystick_state_S *state, const unsigned char *buffer, int nbytes);
void hid_joystick_push(uint8_t index, uint8_t joy, uint8_t ax, uint8_t ay, uint8_t btn_extra);
void hid_set_button_mapping(uint16_t btns, uint8_t key, uint8_t mod);
bool hid_get_button_mapping_index(int index, uint16_t *btns, uint8_t *key, uint8_t *mod);

// Direction and button mapping learned in the OSD for a gamepad (VID:PID).
// Each of the functions Up, Down, Left, Right, Button 1 and Button 2 takes
// its state from one raw input of the HID report: a button, an axis
// direction or a hat direction.
#define HID_JOYMAP_PORTS  2   // ports that can be learned
#define HID_JOYMAP_FUNCS  6
#define HID_JOYMAP_MAX    8   // gamepads with a mapping
bool hid_set_joymap(uint16_t vid, uint16_t pid, const uint8_t *src);  // src NULL removes it
bool hid_get_joymap_index(int index, uint16_t *vid, uint16_t *pid, uint8_t *src);
int hid_joymap_src_str(char *str, uint8_t src);   // input name, e.g. "b3", "a1-", "hu"
int hid_joymap_src_parse(const char *str);        // the input, -1 if invalid
void hid_joymap_learn(int port);                  // start learning a port, -1 stops
int hid_joymap_learn_step(void);                  // functions learned, HID_JOYMAP_FUNCS = done
bool hid_joymap_learn_device(uint16_t *vid, uint16_t *pid);  // the gamepad being learned

void hid_handle_event(void);

uint8_t hid_allocate_joystick(void);
void hid_release_joystick(uint8_t idx);

#endif // _HID_H
