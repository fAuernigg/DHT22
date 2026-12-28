/*------------------------------------------------------------------------------

	DHT22 temperature & humidity sensor AM2302 (DHT22) driver for ESP32

	Jun 2017:	Ricardo Timmermann, new for DHT22  	

	Code Based on Adafruit Industries and Sam Johnston and Coffe & Beer. Please help
	to improve this code. 
	
	This example code is in the Public Domain (or CC0 licensed, at your option.)

	Unless required by applicable law or agreed to in writing, this
	software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
	CONDITIONS OF ANY KIND, either express or implied.

	PLEASE KEEP THIS CODE IN LESS THAN 0XFF LINES. EACH LINE MAY CONTAIN ONE BUG !!!

---------------------------------------------------------------------------------*/

#define LOG_LOCAL_LEVEL ESP_LOG_VERBOSE
#define ets_delay_us esp_rom_delay_us

#include <stdio.h>
#include <stdarg.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "freertos/queue.h"

#include "DHT22.h"

// == global defines =============================================

static const char* TAG = "DHT";

int DHTgpio = 4;				// my default DHT pin = 4
float humidity = 0.;
float temperature = 0.;

// == set the DHT used pin=========================================

void setDHTgpio( int gpio )
{
	DHTgpio = gpio;
}

// == get temp & hum =============================================

static dht_diag_t diag;
static void diagFail(const char *err, const char *fmt, ...)
{
	diag.fail++;
	diag.lastErr = err;
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(diag.detail, sizeof(diag.detail), fmt, ap);
	va_end(ap);
}
const dht_diag_t *getDHTDiag() { return &diag; }

float getHumidity() { return humidity; }
float getTemperature() { return temperature; }

// == error handler ===============================================

void errorHandler(int response)
{
	switch(response) {
	
		case DHT_TIMEOUT_ERROR :
			ESP_LOGE( TAG, "Sensor Timeout\n" );
			break;

		case DHT_CHECKSUM_ERROR:
			ESP_LOGE( TAG, "CheckSum error\n" );
			break;

		case DHT_OK:
			break;

		default :
			ESP_LOGE( TAG, "Unknown error\n" );
	}
}


/*----------------------------------------------------------------------------
;
;	read DHT22 sensor

copy/paste from AM2302/DHT22 Docu:

DATA: Hum = 16 bits, Temp = 16 Bits, check-sum = 8 Bits

Example: MCU has received 40 bits data from AM2302 as
0000 0010 1000 1100 0000 0001 0101 1111 1110 1110
16 bits RH data + 16 bits T data + check sum

1) we convert 16 bits RH data from binary system to decimal system, 0000 0010 1000 1100 → 652
Binary system Decimal system: RH=652/10=65.2%RH

2) we convert 16 bits T data from binary system to decimal system, 0000 0001 0101 1111 → 351
Binary system Decimal system: T=351/10=35.1°C

When highest bit of temperature is 1, it means the temperature is below 0 degree Celsius. 
Example: 1000 0000 0110 0101, T= minus 10.1°C: 16 bits T data

3) Check Sum=0000 0010+1000 1100+0000 0001+0101 1111=1110 1110 Check-sum=the last 8 bits of Sum=11101110

Signal & Timings:

The interval of whole process must be beyond 2 seconds.

To request data from DHT:

1) Sent low pulse for > 1~10 ms (MILI SEC)
2) Sent high pulse for > 20~40 us (Micros).
3) When DHT detects the start signal, it will pull low the bus 80us as response signal, 
   then the DHT pulls up 80us for preparation to send data.
4) When DHT is sending data to MCU, every bit's transmission begin with low-voltage-level that last 50us, 
   the following high-voltage-level signal's length decide the bit is "1" or "0".
	0: 26~28 us
	1: 70 us

;----------------------------------------------------------------------------*/

#define MAXdhtData 5	// to complete 40 = 5*8 Bits

#define DHT_RMT_RES_HZ   1000000	// 1 tick = 1 us
#define DHT_RX_TIMEOUT   pdMS_TO_TICKS(20)
#define DHT_NUM_BITS     40

static rmt_channel_handle_t rxChan = NULL;
static QueueHandle_t rxQueue = NULL;
static int rxGpio = -1;
static rmt_symbol_word_t rxSymbols[64];	// 1 ack + 40 bits + end marker

static bool IRAM_ATTR onRxDone(rmt_channel_handle_t ch,
	const rmt_rx_done_event_data_t *edata, void *ctx)
{
	BaseType_t woken = pdFALSE;
	xQueueSendFromISR((QueueHandle_t)ctx, edata, &woken);
	return woken == pdTRUE;
}

static esp_err_t dhtRxInit(void)
{
	if (rxChan && rxGpio == DHTgpio)
		return ESP_OK;

	if (rxChan) {
		rmt_disable(rxChan);
		rmt_del_channel(rxChan);
		rxChan = NULL;
	}
	if (!rxQueue)
		rxQueue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
	if (!rxQueue)
		return ESP_ERR_NO_MEM;

	rmt_rx_channel_config_t cfg = {
		.gpio_num = DHTgpio,
		.clk_src = RMT_CLK_SRC_DEFAULT,
		.resolution_hz = DHT_RMT_RES_HZ,
		.mem_block_symbols = 64,
	};
	esp_err_t err = rmt_new_rx_channel(&cfg, &rxChan);
	if (err != ESP_OK) goto fail;

	rmt_rx_event_callbacks_t cbs = { .on_recv_done = onRxDone };
	err = rmt_rx_register_event_callbacks(rxChan, &cbs, rxQueue);
	if (err != ESP_OK) goto fail;
	err = rmt_enable(rxChan);
	if (err != ESP_OK) goto fail;

	// open-drain keeps the input buffer enabled so RMT can sample the pin
	// while we drive the start pulse; internal pull-up as a backup for the
	// external one
	gpio_set_direction(DHTgpio, GPIO_MODE_INPUT_OUTPUT_OD);
	gpio_set_pull_mode(DHTgpio, GPIO_PULLUP_ONLY);
	gpio_set_level(DHTgpio, 1);
	rxGpio = DHTgpio;
	return ESP_OK;

fail:
	ESP_LOGE(TAG, "rmt rx init failed: %s", esp_err_to_name(err));
	if (rxChan) {
		rmt_del_channel(rxChan);
		rxChan = NULL;
	}
	return err;
}

int readDHT()
{
	if (dhtRxInit() != ESP_OK) {
		diagFail("rmt_init", "");
		return DHT_TIMEOUT_ERROR;
	}

	xQueueReset(rxQueue);

	// == start signal: >= 1 ms low, scheduler friendly ==========

	// line level before the start pulse: 0 = stuck low (short / other driver)
	diag.idleLevel = gpio_get_level( DHTgpio );
	gpio_set_level( DHTgpio, 0 );
	vTaskDelay( pdMS_TO_TICKS(3) );
	gpio_set_level( DHTgpio, 1 );		// release, sensor answers after 20-200 us

	rmt_receive_config_t rc = {
		.signal_range_min_ns = 1000,	// glitch filter: ignore < 1 us
		.signal_range_max_ns = 200000,	// > 200 us idle ends the frame
	};
	if (rmt_receive(rxChan, rxSymbols, sizeof(rxSymbols), &rc) != ESP_OK) {
		ESP_LOGW(TAG, "rmt_receive failed");
		diagFail("rmt_receive", "");
		return DHT_TIMEOUT_ERROR;
	}

	rmt_rx_done_event_data_t ev;
	if (xQueueReceive(rxQueue, &ev, DHT_RX_TIMEOUT) != pdTRUE) {
		// no sensor / no edges: abort the pending receive
		rmt_disable(rxChan);
		rmt_enable(rxChan);
		ESP_LOGW(TAG, "no response from sensor");
		diagFail("no_response", "idle=%d", diag.idleLevel);
		return DHT_TIMEOUT_ERROR;
	}

	// Flatten the symbols into single (level, duration) pulses. rmt_receive()
	// is armed only after the start pulse was released, so the capture may
	// begin in the middle of the sensor's ack (or with a short leading high
	// period) - the symbol boundaries can't be trusted to line up with the
	// protocol. Locate the ack (~80us low + ~80us high) by level/duration.
	uint8_t pLevel[2 * 64];
	uint16_t pDur[2 * 64];
	int np = 0;
	for (size_t i = 0; i < ev.num_symbols && np < 2 * 64 - 1; i++) {
		const rmt_symbol_word_t *s = &ev.received_symbols[i];
		if (!s->duration0) break;
		pLevel[np] = s->level0; pDur[np++] = s->duration0;
		if (!s->duration1) break;
		pLevel[np] = s->level1; pDur[np++] = s->duration1;
	}

	// The capture often misses the ack entirely and starts right at the
	// first data bit (low ~54us / high 26|70us). Data lows never exceed
	// ~60us, so an ack is a low AND high phase both >= 68us; if none is
	// found, assume the data starts with the first pulse.
	// The capture may also begin with the HIGH phase of data bit 0 (its low
	// phase was missed): 79-80 pulses starting with level 1, 26|70 us. Prepend
	// a nominal low phase so the frame decodes like a regular one.
	if (np >= 2 * DHT_NUM_BITS - 1 && np < 2 * 64 - 1 && pLevel[0]
		&& pDur[0] <= 80) {
		memmove(pLevel + 1, pLevel, np);
		memmove(pDur + 1, pDur, np * sizeof(pDur[0]));
		pLevel[0] = 0;
		pDur[0] = 54;
		np++;
	}

	int start = -1;
	for (int i = 0; i + 1 < np && i < 4; i++) {
		if (!pLevel[i] && pDur[i] >= 68 && pDur[i] <= 110
			&& pLevel[i + 1] && pDur[i + 1] >= 68 && pDur[i + 1] <= 110) {
			start = i + 2;
			break;
		}
	}
	if (start < 0 && np > 0 && !pLevel[0])
		start = 0;
	if (start < 0 || np - start < 2 * DHT_NUM_BITS) {
		ESP_LOGW(TAG, "bad frame: %d symbols, %d pulses, ack at %d",
			(int)ev.num_symbols, np, start);
		for (int i = 0; i < np && i < 8; i++)
			ESP_LOGW(TAG, "  pulse %d: level %d, %d us", i, pLevel[i], pDur[i]);
		{
			int n = snprintf(diag.detail, sizeof(diag.detail), "sym=%d np=%d ack=%d:",
				(int)ev.num_symbols, np, start);
			for (int i = 0; i < np && i < 6 && n < (int)sizeof(diag.detail); i++)
				n += snprintf(diag.detail + n, sizeof(diag.detail) - n, " %d/%d",
					pLevel[i], pDur[i]);
			diag.fail++;
			diag.lastErr = "bad_frame";
		}
		return DHT_TIMEOUT_ERROR;
	}

	uint8_t dhtData[MAXdhtData] = {0};
	for (int i = 0; i < DHT_NUM_BITS; i++) {
		int lo = start + 2 * i;			// ~50us low
		int hi = lo + 1;			// 26-28 us => 0, 70 us => 1
		// the last high phase may be cut short by the idle timeout
		uint16_t hiDur = hi < np ? pDur[hi] : 0;
		if (pLevel[lo] || pDur[lo] < 30 || pDur[lo] > 75) {
			ESP_LOGW(TAG, "bit %d bad low phase: %d us (high %d us)",
				i, pDur[lo], hiDur);
			diagFail("bad_low", "bit=%d low=%d/%d high=%d ack=%d np=%d",
				i, pLevel[lo], pDur[lo], hiDur, start, np);
			return DHT_TIMEOUT_ERROR;
		}
		if (hiDur > 48)
			dhtData[i / 8] |= 1 << (7 - (i % 8));
	}

	// == reject an all-zero transaction (checksum 0+0+0+0 would pass) ==

	if (!(dhtData[0] | dhtData[1] | dhtData[2] | dhtData[3] | dhtData[4])) {
		ESP_LOGW(TAG, "all-zero frame");
		diagFail("all_zero", "np=%d", np);
		return DHT_CHECKSUM_ERROR;
	}

	// == checksum is the sum of Data 8 bits masked out 0xFF ==============

	if (dhtData[4] != ((dhtData[0] + dhtData[1] + dhtData[2] + dhtData[3]) & 0xFF)) {
		diagFail("checksum", "%02x %02x %02x %02x sum %02x ack=%d np=%d",
			dhtData[0], dhtData[1], dhtData[2], dhtData[3], dhtData[4], start, np);
		ESP_LOGW(TAG, "checksum: %02x %02x %02x %02x sum %02x, ack at %d, %d pulses",
			dhtData[0], dhtData[1], dhtData[2], dhtData[3], dhtData[4], start, np);
		char buf[12 * DHT_NUM_BITS + 1];
		int n = 0;
		for (int i = 0; i < DHT_NUM_BITS; i++)
			n += snprintf(buf + n, sizeof(buf) - n, "%d/%d ",
				pDur[start + 2 * i], pDur[start + 2 * i + 1]);
		ESP_LOGW(TAG, "  low/high us: %s", buf);
		return DHT_CHECKSUM_ERROR;
	}

	diag.ok++;
	diag.lastOkTick = xTaskGetTickCount();
	diag.okSeen = true;

	// only publish values of a valid frame
	humidity = ((dhtData[0] << 8) | dhtData[1]) / 10.0f;
	temperature = (((dhtData[2] & 0x7F) << 8) | dhtData[3]) / 10.0f;
	if (dhtData[2] & 0x80)			// negative temp, brrr it's freezing
		temperature = -temperature;

	return DHT_OK;
}
