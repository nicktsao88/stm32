#ifndef PRINT_FNC_H
#define PRINT_FNC_H

#ifndef PRINT_UART
#define PRINT_UART huart2
#endif

#ifdef __cplusplus
extern "C" {
#endif

#include <stdio.h>
#include "stm32l4xx_hal.h"   // 





int fputc(int ch, FILE *f);
void print_init_block(const char text[100]);
void print_divider(void);

	
#ifdef __cplusplus
}
#endif

#endif /* PRINT_FNC_H */
