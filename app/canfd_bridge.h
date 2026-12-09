#ifndef CANFD_BRIDGE_H
#define CANFD_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

void canfd_bridge_filter_init(void);
void canfd_bridge_service(uint32_t now_ms, bool motor_ready, bool host_ready);

#endif
