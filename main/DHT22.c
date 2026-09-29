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
	if (dhtRxInit() != ESP_OK)
		return DHT_TIMEOUT_ERROR;

	xQueueReset(rxQueue);

	// == start signal: >= 1 ms low, scheduler friendly ==========

	gpio_set_level( DHTgpio, 0 );
	vTaskDelay( pdMS_TO_TICKS(3) );
	gpio_set_level( DHTgpio, 1 );		// release, sensor answers after 20-200 us

	rmt_receive_config_t rc = {
		.signal_range_min_ns = 1000,	// glitch filter: ignore < 1 us
		.signal_range_max_ns = 200000,	// > 200 us idle ends the frame
	};
	if (rmt_receive(rxChan, rxSymbols, sizeof(rxSymbols), &rc) != ESP_OK) {
		ESP_LOGW(TAG, "rmt_receive failed");
		return DHT_TIMEOUT_ERROR;
	}

	rmt_rx_done_event_data_t ev;
	if (xQueueReceive(rxQueue, &ev, DHT_RX_TIMEOUT) != pdTRUE) {
		// no sensor / no edges: abort the pending receive
		rmt_disable(rxChan);
		rmt_enable(rxChan);
		ESP_LOGW(TAG, "no response from sensor");
		return DHT_TIMEOUT_ERROR;
	}

	// symbol 0 = 80us low / 80us high ack, symbols 1..40 = data bits
	// (~50us low, then ~27us high = 0 / ~70us high = 1)
	if (ev.num_symbols < DHT_NUM_BITS + 1) {
		ESP_LOGW(TAG, "short frame: %d symbols", (int)ev.num_symbols);
		return DHT_TIMEOUT_ERROR;
	}

	uint8_t dhtData[MAXdhtData] = {0};
	for (int i = 0; i < DHT_NUM_BITS; i++) {
		const rmt_symbol_word_t *s = &ev.received_symbols[i + 1];
		if (s->duration0 < 30 || s->duration0 > 75) {
			ESP_LOGW(TAG, "bit %d bad low phase: %d us (high %d us)",
				i, s->duration0, s->duration1);
			return DHT_TIMEOUT_ERROR;
		}
		if (s->duration1 > 48)			// 26-28 us => 0, 70 us => 1
			dhtData[i / 8] |= 1 << (7 - (i % 8));
	}

	// == reject an all-zero transaction (checksum 0+0+0+0 would pass) ==

	if (!(dhtData[0] | dhtData[1] | dhtData[2] | dhtData[3] | dhtData[4])) {
		ESP_LOGW(TAG, "all-zero frame");
		return DHT_CHECKSUM_ERROR;
	}

	// == checksum is the sum of Data 8 bits masked out 0xFF ==============

	if (dhtData[4] != ((dhtData[0] + dhtData[1] + dhtData[2] + dhtData[3]) & 0xFF))
		return DHT_CHECKSUM_ERROR;

	// only publish values of a valid frame
	humidity = ((dhtData[0] << 8) | dhtData[1]) / 10.0f;
	temperature = (((dhtData[2] & 0x7F) << 8) | dhtData[3]) / 10.0f;
	if (dhtData[2] & 0x80)			// negative temp, brrr it's freezing
		temperature = -temperature;

	return DHT_OK;
}
