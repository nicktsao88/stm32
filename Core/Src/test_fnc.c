#include "test_fnc.h"
#include <stdio.h>
#include <string.h>

static BYTE work[512];     // ??? work ?????

void test_sd_internal(int write_mode, int count)
{
    FRESULT fr;
    UINT bw, br;
    char buf[32] = {0};

		int len = 0;
		fr = f_mount(&USERFatFS, NULL, 1);
		
    fr = f_mount(&USERFatFS, (TCHAR const*)USERPath, 1);

		printf("fr = %d\r\n",fr);
		if (fr == 0){
			printf("sd_card init succes\r\n");
		}else{
			switch (fr){
				case 1:
					printf("check code if you already use f_mount before init\r\n");
					fr = f_mount(&USERFatFS, NULL, 1);
					count ++;
					printf("count:%d",count);
					if(count == 3){
						printf("init error\r\n");
						return;
					}
					test_sd_internal(1,count);
					break;
				case 3:
					printf("Check your GPIO\r\n");
					
					break;
				case 13:
					printf("No filesystem, try f_mkfs...\r\n");
					fr = f_mount(&USERFatFS, NULL, 1);
					fr = f_mkfs((TCHAR const*)USERPath, FM_FAT32, 0, work, sizeof(work));
				
					printf("f_mkfs fr=%d\r\n", fr);
					if (fr != FR_OK) return;
					
					fr = f_mount(&USERFatFS, (TCHAR const*)USERPath, 1);
					printf("f_mount after mkfs fr=%d\r\n", fr);
					
					count ++;
					
					if(count >= 3){
						printf("sd_card init error\r\n");
						return;
					}
					test_sd_internal(1,count);					
					break;
				default:
					printf("None Mode\r\n");
					return;		
			}
			return;
		} 
		

    
		if(write_mode == WRITE_MODE_ON){
			printf("Write Mode\r\n");
			fr = f_mount(&USERFatFS, (TCHAR const*)USERPath, 1);
			fr = f_open(&USERFile, "test.txt", FA_CREATE_ALWAYS | FA_WRITE);
			if (fr != FR_OK) return;
			printf("f_open FR:%d\r\n", fr);

			const char *msg = "Hello SD\r\n";
			fr = f_write(&USERFile, msg, strlen(msg), &bw);
			printf("f_write FR:%d\r\n", fr);

			f_close(&USERFile);
			f_sync(&USERFile);
			f_close(&USERFile);
		}else if(write_mode == WRITE_MODE_OFF){
			return;
		}
    
}

void test_tick(void)
{
    uint32_t t1 = HAL_GetTick();
    HAL_Delay(1000);
    uint32_t t2 = HAL_GetTick();
    printf("tick_test: t1=%lu, t2=%lu, diff=%lu\r\n",
           (unsigned long)t1,
           (unsigned long)t2,
           (unsigned long)(t2 - t1));
}

