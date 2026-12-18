/*
 * Copyright (c) 2016 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>

// Register for logging
LOG_MODULE_REGISTER(fundamentals_practice, LOG_LEVEL_INF);

// // Set to enable some debug. Just to silence some prints that aren't necessary
// #define UART_CONSOLE_DEBUG_EN 1

// Borrowed from previous lessons 
// BME280 I2C device addresses and register offsets
#define CTRLMEAS_REG 	0xF4
#define CALIB00_REG  	0x88
#define ID_REG			0xD0
#define TEMPMSB_REG		0xFA

// BME280 constants
#define CHIP_ID  0x60
//#define SENSOR_CONFIG_VALUE 0x93
#define SENSOR_CONFIG_TEMP_OVERSAMP_8 0b10000000
#define SENSOR_CONFIG_PRESS_OVERSAMP_8 0b00010000
#define SENSOR_CONFIG_NORMAL_MODE 0b00000011

// Compensation values for obtaining true values
// These are fixed in NVM at production time
// Unsigned, signed, signed
struct bme280_compensation_data 
{
	uint16_t dig_t1;
	int16_t dig_t2;
	int16_t dig_t3;
} bme_comp_data;

// Threads for handling reading the temp, averaging, setting led, and writing to console
#define STACK_SIZE 1024

// Thread priorities
#define TEMP_READ_THREAD_PRI 1
#define TEMP_AVG_THREAD_PRI 2
#define TEMP_AVG_LED_THREAD_PRI 3
#define TEMP_AVG_CONSOLE_THREAD_PRI 4

// Thread sleep times
#define SLEEP_TIME_MS 100
#define TWO_SECONDS_IN_MS 2000
#define TEMP_LED_NOTIFICATION_TIME (TWO_SECONDS_IN_MS/SLEEP_TIME_MS)

// LED node identifier
#define TEMP_NOTIF_LED DT_ALIAS(temp_notif_led)
static const struct gpio_dt_spec temp_change_led = GPIO_DT_SPEC_GET(TEMP_NOTIF_LED, gpios);

// Button node identifier
#define TEMP_PAUSE_BUTTON DT_ALIAS(temp_pause_button)
static const struct gpio_dt_spec pause_read_button = GPIO_DT_SPEC_GET(TEMP_PAUSE_BUTTON, gpios);

// Communication interfaces
// Interface for communicating over I2C
#define TEMP_SENSOR DT_ALIAS(temp_sensor)
static const struct i2c_dt_spec temperature_sensor_interface = I2C_DT_SPEC_GET(TEMP_SENSOR);

// Interface for communicating over UART
#define CONSOLE_UART DT_ALIAS(console_uart)
static const struct device* temperature_console_interface = DEVICE_DT_GET(CONSOLE_UART);

// Interrupt for pausing temp sensor reading
static struct gpio_callback temperature_pause_cb_data;

// UART event handler for writing to the console
static void temperature_uart_console_cb(const struct device* dev, struct uart_event *evt, void *user_data)
{
	switch(evt->type)
	{
		case UART_TX_DONE:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_INF("Transmission complete!\n");
#endif
			break;
		}
		case UART_TX_ABORTED:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_ERR("Transmission aborted\n");
#endif
			break;
		}
		case UART_RX_RDY:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_INF("Not expecting data in for this application\n");
#endif
			break;
		}
		case UART_RX_BUF_REQUEST:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_INF("Not expecting data in for this application\n");
#endif
			break;
		}
		case UART_RX_BUF_RELEASED:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_ERR("Buffer released\n");
#endif
			break;
		}
		case UART_RX_DISABLED:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_INF("Not expecting data in for this application\n");
#endif
			break;
		}
		case UART_RX_STOPPED:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_INF("Not expecting data in for this application\n");
#endif
			break;
		}
		default:
		{
#ifdef UART_CONSOLE_DEBUG_EN
			LOG_WRN("How did we end up here?\n");
#endif
			break;
		}
	}
}

// Calibration data - use to calibrate raw readings from sensor
// Use BEFORE bme280_fixup_raw_temp()
void bme280_get_compensation_data(const struct i2c_dt_spec *spec, struct bme280_compensation_data *comp_data)
{
	uint8_t temperature_compensation_values[6];

	// Read in compensation values and store them for later use
	int ret = i2c_burst_read_dt(spec, CALIB00_REG, temperature_compensation_values, sizeof(temperature_compensation_values));
	if(ret != 0)
	{
		LOG_ERR("Failed to read register %x \n", CALIB00_REG);
		return;
	}

	comp_data->dig_t1 = ((uint16_t)temperature_compensation_values[1]) << 8 | temperature_compensation_values[0];
	comp_data->dig_t2 = ((uint16_t)temperature_compensation_values[3]) << 8 | temperature_compensation_values[2];
	comp_data->dig_t3 = ((uint16_t)temperature_compensation_values[5]) << 8 | temperature_compensation_values[4];
}

// Formula provided by data sheet - Use compensation data and raw readings to obtain actual readings
static int32_t bme280_fixup_raw_temp(struct bme280_compensation_data *data, int32_t adc_temp)
{
	int32_t var1, var2;

	var1 = (((adc_temp >> 3) - ((int32_t)data->dig_t1 << 1)) * ((int32_t)data->dig_t2)) >> 11;

	var2 = (((((adc_temp >> 4) - ((int32_t)data->dig_t1)) *
		  ((adc_temp >> 4) - ((int32_t)data->dig_t1))) >>
		 12) *
		((int32_t)data->dig_t3)) >>
	       14;

	return ((var1 + var2) * 5 + 128) >> 8;
}

// Blocking semaphores
K_MUTEX_DEFINE(temp_data_queue_mutex);
K_SEM_DEFINE(temp_read_block_sem, 0, 1);
K_SEM_DEFINE(temp_avg_block_sem, 0, 1);
K_SEM_DEFINE(temp_avg_led_block_sem, 0, 1);
K_SEM_DEFINE(temp_avg_console_block_sem, 0, 1);

// Queue for temperature data. The index will wrap around
#define TEMP_DATA_QUEUE_MAX 10
#define TEMP_DATA_QUEUE_MIN 0
#define TEMP_DIFF_PN_THRESHOLD 0.01
static uint32_t temp_data_queue[TEMP_DATA_QUEUE_MAX];
static uint8_t temp_data_index = TEMP_DATA_QUEUE_MIN;

// Thread callbacks
// Toggles reading the temperature. Press to pause. Press again to resume
static bool temp_read_resume = true;
void temp_read_thread_cb(void)
{
	int ret = 0;
	uint8_t raw_temperature_value[3] = {0};

	while (1) 
	{
		// Pause button has been pressed. Block until the thread can resume
		if(!temp_read_resume)
		{
			k_sem_take(&temp_read_block_sem, K_FOREVER);
		}

		// Grab the raw temperature data and order the bytes
		ret = i2c_burst_read_dt(&temperature_sensor_interface, TEMPMSB_REG, raw_temperature_value, sizeof(raw_temperature_value));

		if (ret != 0) {
			LOG_WRN("Failed to read register %x \n", TEMPMSB_REG);
			k_msleep(SLEEP_TIME_MS);
			continue;
		}

		// Add the raw temperature data to the queue and fix the index
		k_mutex_lock(&temp_data_queue_mutex, K_FOREVER);
		temp_data_queue[temp_data_index % TEMP_DATA_QUEUE_MAX] = (raw_temperature_value[0] << 12) | (raw_temperature_value[1] << 4) | ((raw_temperature_value[2] >> 4) & 0x0F);
		k_mutex_unlock(&temp_data_queue_mutex);
		
		if(temp_data_index >= (TEMP_DATA_QUEUE_MAX - 1))
		{
			temp_data_index = TEMP_DATA_QUEUE_MIN;

			// Signal the averaging thread to start running
			// This just has to happen once. 
			k_sem_give(&temp_avg_block_sem);
		}
		else
		{
			temp_data_index++;
		}

		k_msleep(SLEEP_TIME_MS);
	}
}

void temp_avg_thread_cb(void)
{
	uint32_t moving_average_raw_temp = 0;
	uint32_t compensated_temperature = 0;
	double old_temperature_fahrenheit = 0;
	double new_temperature_fahrenheit = 0;
	double temperature_change_diff = 0;
	int temp_led_counter = TEMP_LED_NOTIFICATION_TIME;

	// Block until signaled by temp_read_thread_cb()
	k_sem_take(&temp_avg_block_sem, K_FOREVER);

	while(1)
	{
		// Reset the average and update the old temperature value
		moving_average_raw_temp = 0;
		old_temperature_fahrenheit = new_temperature_fahrenheit;

		// Find moving average
		k_mutex_lock(&temp_data_queue_mutex, K_FOREVER);
		for( uint8_t temp_index = 0; temp_index < TEMP_DATA_QUEUE_MAX; temp_index++)
		{
			moving_average_raw_temp += temp_data_queue[temp_index];
		}
		k_mutex_unlock(&temp_data_queue_mutex);
		moving_average_raw_temp /= TEMP_DATA_QUEUE_MAX;


		// Fixup the raw data using calibration values. Convert to farenheit
		compensated_temperature = bme280_fixup_raw_temp(&bme_comp_data, moving_average_raw_temp);
		new_temperature_fahrenheit = ((double)compensated_temperature / 100.0) * 1.8 + 32.0;
		temperature_change_diff = fabs(new_temperature_fahrenheit - old_temperature_fahrenheit);

		// Increment temp led task notification counter
		temp_led_counter++;

		// Find the difference and check the threshold.
		if(temperature_change_diff >= TEMP_DIFF_PN_THRESHOLD)
		{
			// There was a temperature change. Signal threads to run
			if(temp_led_counter >= TEMP_LED_NOTIFICATION_TIME)
			{
				k_sem_give(&temp_avg_led_block_sem);
				temp_led_counter = 0;
			}
			k_sem_give(&temp_avg_console_block_sem);
		}

		k_msleep(SLEEP_TIME_MS);
	}
}

void temp_avg_led_thread_cb(void)
{
	while(1)
	{
		// Block until signaled by temp_avg_thread_cb()
		k_sem_take(&temp_avg_led_block_sem, K_FOREVER);

		gpio_pin_set_dt(&temp_change_led, 1);

		k_msleep(2000);

		gpio_pin_set_dt(&temp_change_led, 0);
	}
}

void temp_avg_console_thread_cb(void)
{
	int ret = 0;
	char temp_change_msg[] = {"The temperature has changed!\r\n"};

	while(1)
	{
		// Block until signaled by temp_avg_thread_cb()
		k_sem_take(&temp_avg_console_block_sem, K_FOREVER);

		ret = uart_tx(temperature_console_interface, temp_change_msg, sizeof(temp_change_msg), SYS_FOREVER_US);
		if(ret < 0)
		{
			LOG_ERR("Failed to transmit message to UART\r\n");
		}
	}
}

K_THREAD_DEFINE(temp_read_thread, STACK_SIZE, temp_read_thread_cb, 
					NULL, NULL, NULL, TEMP_READ_THREAD_PRI, 0, SYS_FOREVER_MS );
K_THREAD_DEFINE(temp_avg_thread, STACK_SIZE, temp_avg_thread_cb, 
					NULL, NULL, NULL, TEMP_AVG_THREAD_PRI, 0, SYS_FOREVER_MS );
K_THREAD_DEFINE(temp_avg_led_thread, STACK_SIZE, temp_avg_led_thread_cb, 
					NULL, NULL, NULL, TEMP_AVG_LED_THREAD_PRI, 0, SYS_FOREVER_MS );
K_THREAD_DEFINE(temp_avg_console_thread, STACK_SIZE, temp_avg_console_thread_cb, 
					NULL, NULL, NULL, TEMP_AVG_CONSOLE_THREAD_PRI, 0, SYS_FOREVER_MS );

// Temperature pause callback
void temperature_pause_cb(const struct device* dev, struct gpio_callback* cb, uint32_t pins)
{
	temp_read_resume = !temp_read_resume;

	// Signal the reading thread to resume
	if(temp_read_resume)
	{
		k_sem_give(&temp_read_block_sem);
	}
}

// Init functions
int init_bme280(void)
{
	// Check if I2C bus is ready
	if(!device_is_ready(temperature_sensor_interface.bus))
	{
		LOG_ERR("I2c bus %s is not ready!\n\r", temperature_sensor_interface.bus->name);
		return -1;
	}

	// Verify IC by checking it's ID
	uint8_t bme280_id = 0;
	uint8_t bme280_id_reg[] = {ID_REG};

	int ret = i2c_write_read_dt(&temperature_sensor_interface, bme280_id_reg, sizeof(bme280_id_reg), &bme280_id, sizeof(bme280_id));

	if(ret != 0)
	{
		LOG_ERR("Failed to read register %x \n", bme280_id_reg[0]);
		return -1;
	}
	if(bme280_id != CHIP_ID)
	{
		LOG_ERR("Invalid chip id! %x \n", bme280_id);
		return -1;
	}
	
	// Get calibration values
	bme280_get_compensation_data(&temperature_sensor_interface, &bme_comp_data);

	// Reduce noise. Set temperature and pressure data to oversampling x8
	// Change from default sleep mode to normal mode for continuous readings
	uint8_t sensor_config[] = {CTRLMEAS_REG, 
		(SENSOR_CONFIG_TEMP_OVERSAMP_8 | SENSOR_CONFIG_PRESS_OVERSAMP_8 | SENSOR_CONFIG_NORMAL_MODE)};

	ret = i2c_write_dt(&temperature_sensor_interface, sensor_config, sizeof(sensor_config));

	if (ret != 0) {
		LOG_ERR("Failed to write register %x \n", sensor_config[0]);
		return -1;
	}

	return 0;
}

int init_uart_console(void)
{
	int ret = 0;
	ret = device_is_ready(temperature_console_interface);
	if(!ret)
	{
		LOG_ERR("Failed to initialize UART\n");
		return -1;
	}

	ret = uart_callback_set(temperature_console_interface, temperature_uart_console_cb, NULL);
	if(ret)
	{
		LOG_ERR("Failed to register UART callback\n");
		return -1;
	}

	uint8_t tx_buf[] = {"UART callback attachment successful\n\r"};
	ret = uart_tx(temperature_console_interface, tx_buf, sizeof(tx_buf), SYS_FOREVER_US);
	if(ret < 0)
	{
		LOG_ERR("Failed to transmit message to UART\n");
		return -1;
	}

	return ret;
}

int init_temp_change_led(void)
{
	int ret = 0;

	ret = gpio_is_ready_dt(&temp_change_led);
	if(!ret)
	{
		LOG_ERR("Failed to initialize the GPIO\n");
		return -1;
	}

	ret = gpio_pin_configure_dt(&temp_change_led, GPIO_OUTPUT | GPIO_ACTIVE_HIGH);
	if(ret < 0)
	{
		LOG_ERR("Failed to configure GPIO to output\n");
		return -1;
	}

	return ret;
}

int init_temp_pause_button(void)
{
	int ret = 0;

	ret = gpio_is_ready_dt(&pause_read_button);
	if(!ret)
	{
		LOG_ERR("Failed to initialize the GPIO\n");
		return -1;
	}

	ret = gpio_pin_configure_dt(&pause_read_button, GPIO_INPUT);
	if(ret < 0)
	{
		LOG_ERR("Failed to configure GPIO to input\n");
		return -1;
	}

	ret = gpio_pin_interrupt_configure_dt(&pause_read_button, GPIO_INT_EDGE_TO_ACTIVE);
	if(ret < 0)
	{
		LOG_ERR("Failed to set the button interrupt\r\n");
		return -1;
	}

	gpio_init_callback(&temperature_pause_cb_data, temperature_pause_cb, BIT(pause_read_button.pin));

	ret = gpio_add_callback(pause_read_button.port, &temperature_pause_cb_data);
	if(ret < 0)
	{
		LOG_ERR("Failed to add the button ISR callback\r\n");
		return -1;
	}

	return ret;
}

int main(void)
{
	int ret = 0;

	// Initialize the I2C temp sensor interface and BME280
	ret = init_bme280();
	if(ret != 0)
	{
		LOG_ERR("Failed to initialize temperature sensor\n");
		return ret;
	}

	// Initialize the temperature change led
	ret = init_temp_change_led();
	if(ret < 0)
	{
		LOG_ERR("Failed to initialize LED\r\n");
		return -1;
	}

	// Initialize the pause button
	ret = init_temp_pause_button();
	if(ret < 0)
	{
		LOG_ERR("Failed to initialize button\r\n");
		return -1;
	}

	// Initialize the UART console interface
	ret = init_uart_console();
	if(ret < 0)
	{
		LOG_ERR("Failed to initialize console\r\n");
		return -1;
	}

	// Start threads now that resources are initialized
	k_thread_start(temp_read_thread);
	k_thread_start(temp_avg_thread);
	k_thread_start(temp_avg_led_thread);
	k_thread_start(temp_avg_console_thread);

	return 0;
}
