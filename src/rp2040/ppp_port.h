/*
  ppp_port.h

  PPP server on port 0 of the core (e.g. the Amiga serial port). The byte
  stream of the port is fed into lwIP's PPPoS, so a classic PPP client
  (Roadshow + ppp-serial.device) can reach the network through the Companion.
*/

#ifndef PPP_PORT_H
#define PPP_PORT_H

#include <stdbool.h>

// true if a PPP session may be started (implemented in mcu_hw_network.c)
bool mcu_hw_ppp_ready(void);

// start a PPP session. False if that's not possible (yet). Silent: wait for the peer as long as
// it takes and send nothing before. Otherwise the session ends if no peer answers within 30 s
bool ppp_port_listen(bool silent);

// the following may only be used after ppp_port_listen() has succeeded

// ask the session to terminate (returns immediately, see ppp_port_ended)
void ppp_port_close(void);

// true once the session has ended since the last successful ppp_port_listen()
bool ppp_port_ended(void);

// bytes received from the port. May be called from any task
void ppp_port_input(const unsigned char *data, int len);

#endif // PPP_PORT_H
