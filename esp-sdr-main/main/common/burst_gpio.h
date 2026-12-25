#pragma once
#include <stdbool.h>

/* Initialize once after the radio and transports have claimed their pins. */
void burst_gpio_init(void);
/* Dispatch after the receiver's serial ownership check, between captures. */
bool burst_gpio_command(const char *line);
/* True for a spare pin that no GPIO command is driving. */
bool burst_gpio_unused(unsigned pin);
/* Take an unused pin away from the GPIO commands until reset. False if it is not unused. */
bool burst_gpio_claim(unsigned pin);
