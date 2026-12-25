#pragma once
#include <stdbool.h>
enum { USB_MODE_UART = 0 };
bool settings_get_gamestudio(void);
void settings_set_gamestudio(bool enabled);
void settings_save_gamestudio(void);
int settings_get_usb_mode(bool current);
