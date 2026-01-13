/* test_fnc.h */
#ifndef TEST_FNC_H
#define TEST_FNC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "fatfs.h"

#define WRITE_MODE_OFF  0
#define WRITE_MODE_ON   1


void test_sd_internal(int write_mode, int count);

#ifndef USE_WRITE_MODE
	#define USE_WRITE_MODE WRITE_MODE_ON
#endif

static inline void test_sd(void){
	test_sd_internal(USE_WRITE_MODE, 0);
}

void tick_test(void);

#ifdef __cplusplus
}
#endif

#endif
