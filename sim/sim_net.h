#ifndef SIM_NET_H
#define SIM_NET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool sim_net_open(uint16_t port);
void sim_net_poll(size_t (*execute)(const char *, char *, size_t));
void sim_net_close(void);

#endif
