/*
 * Copyright (c) 2012-2014 Wind River Systems, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <stdio.h>

void start_app(uint32_t pc, uint32_t sp)  {
    __asm("           \n\
          msr msp, r1 /* load r1 into MSP */\n\
          bx r0       /* branch to the address at r0 */\n\
    ");
}

int branch_to_zigbee(void) {
  uint32_t *app_code = (uint32_t *)0xc000; // Address where the Zigbee application is located
  uint32_t app_sp = app_code[0];
  uint32_t app_start = app_code[1];
  start_app(app_start, app_sp);
  while (1) {}
}

int main(void)
{
	printf("Hello World! %s\n", CONFIG_BOARD_TARGET);
	branch_to_zigbee();
	return 0;
}
