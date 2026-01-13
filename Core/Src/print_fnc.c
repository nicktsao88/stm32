#include "print_fnc.h"
#include <string.h>

extern UART_HandleTypeDef PRINT_UART;

int fputc(int ch, FILE *f)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&PRINT_UART, &c, 1, HAL_MAX_DELAY);
    return ch;
}

void print_init_block(const char text[100]){
	
	int len = 0;
	len = strlen(text);

	printf("========");
	for(int i = 0; i < len; i++){
		printf("=");
	}
	printf("========\r\n");
	
	printf("\t%s\r\n",text);
	
	printf("========");
	for(int i = 0; i < len; i++){
		printf("=");
	}
	printf("========\r\n");
	

}

void print_divider(void){
	
	printf("======================\r\n");
	
}