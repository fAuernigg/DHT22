/* 

	DHT22 temperature sensor driver

*/

#ifndef DHT22_H_  
#define DHT22_H_

#define DHT_OK 0
#define DHT_CHECKSUM_ERROR -1
#define DHT_TIMEOUT_ERROR -2

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	uint32_t ok, fail;
	const char *lastErr;	// last failure reason, NULL if none yet
	char detail[96];	// details of the last failure
	int idleLevel;		// pin level before start pulse (0 = stuck low)
	uint32_t lastOkTick;	// xTaskGetTickCount() of last good read
	bool okSeen;
} dht_diag_t;

const dht_diag_t *getDHTDiag();

// == function prototypes =======================================

void 	setDHTgpio(int gpio);
void 	errorHandler(int response);
int 	readDHT();
float 	getHumidity();
float 	getTemperature();

#endif
