#pragma once

#include <stdbool.h>

#include "gb_cart.h"

/* Core 0. Core 1, PIO0 and its four state machines must be free. */
void gs_bus_start(void);
void gs_bus_stop(void);

/* Core 0: hands the cartridge to Core 1, or takes it back with NULL. A block
 * transfer ends there. False if Core 1 did not let go of the previous one. */
bool gs_bus_set_cart(gb_cart_t *cart);
