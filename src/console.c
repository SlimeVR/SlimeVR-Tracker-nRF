#include "globals.h"
#include "system/system.h"
#include "system/battery_tracker.h"
#include "sensor/sensor.h"
#include "sensor/calibration.h"
#include "connection/esb.h"
#include "build_defines.h"
#include "parse_args.h"
#include "connection/pairing.h"
#include "console.h"

#if CONFIG_USB_DEVICE_STACK
#define USB DT_NODELABEL(usbd)
#define USB_EXISTS (DT_NODE_HAS_STATUS(USB, okay) && CONFIG_UART_CONSOLE)
#endif

#if (USB_EXISTS || CONFIG_RTT_CONSOLE) && CONFIG_USE_SLIMENRF_CONSOLE

#if USB_EXISTS
#include <zephyr/console/console.h>
#include <zephyr/logging/log_ctrl.h>
#else
#include "system/rtt_console.h"
#endif
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/base64.h>

#include <ctype.h>

#define DFU_EXISTS CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER
#define ADAFRUIT_BOOTLOADER CONFIG_BUILD_OUTPUT_UF2
#define NRF5_BOOTLOADER CONFIG_BOARD_HAS_NRF5_BOOTLOADER

LOG_MODULE_REGISTER(console, LOG_LEVEL_INF);

static void console_thread(void);
K_THREAD_DEFINE(console_thread_id, 1024, console_thread, NULL, NULL, NULL, CONSOLE_THREAD_PRIORITY, 0, 0);

struct k_event console_events;

#if NRF5_BOOTLOADER
static const struct device *gpio_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
#endif

static const char *meows[] = {
	"Mew",
	"Meww",
	"Meow",
	"Meow meow",
	"Mrrrp",
	"Mrrf",
	"Mreow",
	"Mrrrow",
	"Mrrr",
	"Purr",
	"mew",
	"meww",
	"meow",
	"meow meow",
	"mrrrp",
	"mrrf",
	"mreow",
	"mrrrow",
	"mrrr",
	"purr",
};

static const char *meow_punctuations[] = {
	".",
	"?",
	"!",
	"-",
	"~",
	""
};

static const char *meow_suffixes[] = {
	" :3",
	" :3c",
	" ;3",
	" ;3c",
	" x3",
	" x3c",
	" X3",
	" X3c",
	" >:3",
	" >:3c",
	" >;3",
	" >;3c",
	""
};

static uint8_t meow_colors[] = {
	212,
	176,
	177
};

static const char command_help[] = "help";

static const char command_info[] = "info";
static const char command_uptime[] = "uptime";
static const char command_reboot[] = "reboot";
static const char command_shutdown[] = "shutdown";
static const char command_battery[] = "battery";
static const char command_scan[] = "scan";
static const char command_calibrate[] = "calibrate";
static const char command_6_side[] = "6-side";
#if SENSOR_MAG_EXISTS
static const char command_mag[] = "mag";
#endif
static const char command_set[] = "set";
static const char command_ping[] = "ping";
static const char command_pair[] = "pair";
static const char command_clear[] = "clear";
static const char command_wake[] = "wake";
#if DFU_EXISTS
static const char command_dfu[] = "dfu";
#endif
static const char command_meow[] = "meow";
static const char command_led[] = "led";

// data
static const char command_reset_data[] = "reset_data";
static const char command_reset_arg_zro[] = "zro";
static const char command_reset_arg_acc[] = "acc";
#if SENSOR_MAG_EXISTS
static const char command_reset_arg_mag[] = "mag";
#endif
static const char command_reset_arg_bat[] = "bat";
static const char command_reset_arg_all[] = "all";

// settings
static const char command_list_config[] = "list_config";
static const char command_write_config[] = "write_config";
static const char command_read_config[] = "read_config";
static const char command_reset_config[] = "reset_config";
static const char command_wr_arg_all[] = "all";
static const char command_wr_arg_base64[] = "base64";

// debug
static const char command_nvs[] = "nvs";

static bool usb_connected = false;

void console_usb_connected(void) {
	usb_connected = true;
	k_event_post(&console_events, EVT_CONSOLE_USB_CONNECTED);
}

void console_usb_disconnected(void) {
	usb_connected = false;
}

static void print_board(void)
{
#if USB_EXISTS
	printk(CONFIG_USB_DEVICE_MANUFACTURER " " CONFIG_USB_DEVICE_PRODUCT "\n");
#endif
	printk(FW_STRING);
    printk("Commit: " TOSTRING(APP_BUILD_VERSION) "\n");
    printk("Build: %d-%02d-%02d %02d:%02d:%02d\n", BUILD_YEAR, BUILD_MONTH, BUILD_DAY, BUILD_HOUR, BUILD_MIN, BUILD_SEC);

	printk("\nBoard: " CONFIG_BOARD "\n");
	printk("SOC: " CONFIG_SOC "\n");
	printk("Target: " CONFIG_BOARD_TARGET "\n");

#if ADAFRUIT_BOOTLOADER
	// TODO: if anything else uses TIMER2, this needs to be stored at boot
	uint32_t bootloader_version = NRF_TIMER2->CC[0];
	printk("\nBootloader: UF2 Bootloader %d.%d.%d\n", (bootloader_version >> 16) & 255, (bootloader_version >> 8) & 255, bootloader_version & 255);
#elif NRF5_BOOTLOADER
	printk("\nBootloader: NRF5 Bootloader\n");
#else
	printk("\nBootloader: None\n");
#endif
}

static void print_sensor(void)
{
	printk("IMU: %s\n", (retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching");
	if (retained->imu_reg != 0xFF)
		printk("Interface: %s\n", (retained->imu_reg & 0x80) ? "SPI" : "I2C");
	printk("Address: 0x%02X%02X\n", retained->imu_addr, retained->imu_reg);

#if SENSOR_MAG_EXISTS
	printk("\nMagnetometer: %s\n", (retained->mag_addr & 0x7F) != 0x7F ? sensor_get_sensor_mag_name() : "Not searching");
	if (retained->mag_reg != 0xFF)
		printk("Interface: %s%s\n", (retained->mag_reg & 0x80) ? "SPI" : "I2C", (retained->mag_addr & 0x80) ? ", external" : "");
	printk("Address: 0x%02X%02X\n", retained->mag_addr, retained->mag_reg);
#endif

	if (CONFIG_1_SETTINGS_READ(CONFIG_1_SENSOR_USE_6_SIDE_CALIBRATION))
	{
		printk("\nAccelerometer matrix:\n");
		for (int i = 0; i < 3; i++)
			printk("%.5f %.5f %.5f %.5f\n", (double)retained->accBAinv[0][i], (double)retained->accBAinv[1][i], (double)retained->accBAinv[2][i], (double)retained->accBAinv[3][i]);
	}
	else
	{
		printk("\nAccelerometer bias: %.5f %.5f %.5f\n", (double)retained->accelBias[0], (double)retained->accelBias[1], (double)retained->accelBias[2]);
	}
	printk("Gyroscope bias: %.5f %.5f %.5f\n", (double)retained->gyroBias[0], (double)retained->gyroBias[1], (double)retained->gyroBias[2]);
#if SENSOR_MAG_EXISTS
//	printk("Magnetometer bridge offset: %.5f %.5f %.5f\n", (double)retained->magBias[0], (double)retained->magBias[1], (double)retained->magBias[2]);
	printk("Magnetometer matrix:\n");
	for (int i = 0; i < 3; i++)
		printk("%.5f %.5f %.5f %.5f\n", (double)retained->magBAinv[0][i], (double)retained->magBAinv[1][i], (double)retained->magBAinv[2][i], (double)retained->magBAinv[3][i]);
#endif

	printk("\nFusion: %s\n", sensor_get_sensor_fusion_name());
}

static void print_connection(void)
{
	bool paired = retained->paired_addr[0];
	printk(paired ? "Tracker ID: %u\n" : "Tracker ID: None\n", retained->paired_addr[1]);
	printk("Device address: %012llX\n", *(uint64_t *)NRF_FICR->DEVICEADDR & 0xFFFFFFFFFFFF);
	printk(paired ? "Receiver address: %012llX\n" : "Receiver address: None\n", (*(uint64_t *)&retained->paired_addr[0] >> 16) & 0xFFFFFFFFFFFF);
	printk("Channel frequency: %d\n", esb_get_frequency());
	printk("Device status: %d, ESB state: %d\n", get_status(SYS_STATUS_ALL), esb_get_tracker_state());
}

static void print_battery(void)
{
	int battery_mV = sys_get_valid_battery_mV();
	int16_t calibrated_pptt = sys_get_calibrated_battery_pptt(sys_get_valid_battery_pptt());
	uint64_t unplugged_time = sys_get_last_unplugged_time();
	uint64_t remaining = sys_get_battery_remaining_time_estimate();
	uint64_t runtime = sys_get_battery_runtime_estimate();
	if (battery_mV > 0)
	{
		unplugged_time = k_ticks_to_us_floor64(k_uptime_ticks() - unplugged_time);
		uint32_t hours = unplugged_time / 3600000000;
		unplugged_time %= 3600000000;
		uint8_t minutes = unplugged_time / 60000000;
		if (hours > 0 || minutes > 0)
			printk("Battery: %.0f%% (Read %uh %umin ago)\n", (double)calibrated_pptt / 100.0, hours, minutes);
		else
			printk("Battery: %.0f%%\n", (double)calibrated_pptt / 100.0);
	}
	else if (unplugged_time == 0)
	{
		printk("Battery: Waiting for valid reading\n");
	}
	else
	{
		printk("Battery: None\n");
	}
	if (remaining > 0)
	{
		remaining = k_ticks_to_us_floor64(remaining);
		uint32_t hours = remaining / 3600000000;
		remaining %= 3600000000;
		uint8_t minutes = remaining / 60000000;
		printk("Remaining runtime: %uh %umin\n", hours, minutes);
	}
	else
	{
		printk("Remaining runtime: Not available\n");
	}
	if (runtime > 0)
	{
		runtime = k_ticks_to_us_floor64(runtime);
		uint32_t hours = runtime / 3600000000;
		runtime %= 3600000000;
		uint8_t minutes = runtime / 60000000;
		printk("Fully charged runtime: %uh %umin\n", hours, minutes);
	}
	else
	{
		printk("Fully charged runtime: Not available\n");
	}
}

static void print_info(void)
{
	print_board();
	printk("\n");
	print_sensor();
	printk("\n");
	print_connection();
	printk("\n");
	print_battery();
}

static void print_uptime(const uint64_t ticks, const char *name)
{
	uint64_t uptime = k_ticks_to_us_floor64(ticks);

	uint32_t hours = uptime / 3600000000;
	uptime %= 3600000000;
	uint8_t minutes = uptime / 60000000;
	uptime %= 60000000;
	uint8_t seconds = uptime / 1000000;
	uptime %= 1000000;
	uint16_t milliseconds = uptime / 1000;
	uint16_t microseconds = uptime % 1000;

	printk("%s: %02u:%02u:%02u.%03u,%03u\n", name, hours, minutes, seconds, milliseconds, microseconds);
}

static void print_battery_tracker(void)
{
	int adc_mV = sys_get_battery_mV();
	printk("ADC: %d mV\n", adc_mV);

	int battery_mV = sys_get_valid_battery_mV();
	int16_t pptt = sys_get_valid_battery_pptt();
	int16_t calibrated_pptt = sys_get_calibrated_battery_pptt(pptt);
	uint64_t unplugged_time = sys_get_last_unplugged_time();
	if (battery_mV > 0)
		printk("\nBattery: %.2f%% (Raw %.2f%%, %d mV)\n", (double)calibrated_pptt / 100.0, (double)pptt / 100.0, battery_mV);
	else
		printk("\nBattery: None\n");
	if (unplugged_time > 0)
		print_uptime(k_uptime_ticks() - unplugged_time, "Last updated");
	else
		printk("Last updated: Never\n");

	uint64_t runtime = sys_get_battery_runtime_estimate();
	uint64_t runtime_min = sys_get_battery_runtime_min_estimate();
	uint64_t runtime_max = sys_get_battery_runtime_max_estimate();
	uint64_t remaining = sys_get_battery_remaining_time_estimate();
	if (remaining > 0)
		print_uptime(remaining, "\nRemaining runtime");
	else
		printk("Remaining runtime: Not available\n");
	if (runtime > 0)
		print_uptime(runtime, "Fully charged runtime");
	else
		printk("Fully charged runtime: Not available\n");
	if (runtime_min > 0)
		print_uptime(runtime_min, "Minimum runtime");
	else
		printk("Minimum runtime: Not available\n");
	if (runtime_max > 0)
		print_uptime(runtime_max, "Maximum runtime");
	else
		printk("Maximum runtime: Not available\n");

	int16_t last_min = sys_get_last_cycle_min_pptt();
	int16_t last_max = sys_get_last_cycle_max_pptt();
	int16_t last_calibrated_min = sys_get_calibrated_battery_pptt(last_min);
	int16_t last_calibrated_max = sys_get_calibrated_battery_pptt(last_max);
	uint64_t last_runtime = sys_get_last_cycle_runtime();
	if (last_min >= 0 && last_max >= 0 && last_runtime > 0)
	{
		printk("\nLast discharge cycle: %.2f%% -> %.2f%% (Raw %.2f%% -> %.2f%%)\n", (double)last_calibrated_max / 100.0, (double)last_calibrated_min / 100.0, (double)last_max / 100.0, (double)last_min / 100.0);
		print_uptime(last_runtime, "Last cycle runtime");
	}
	else
	{
		printk("\nLast cycle: Not available\n");
	}

	uint8_t coverage = sys_get_battery_calibration_coverage() * 5;
	int16_t min = sys_get_calibrated_battery_range_min_pptt();
	int16_t max = sys_get_calibrated_battery_range_max_pptt();
	if (min >= 0 && max >= 0)
		printk("\nCalibration: %.0f%% - %.0f%% (%.0f%% coverage)\n", (double)min / 100.0, (double)max / 100.0, (double)coverage);
	else
		printk("\nCalibration: None\n");
	printk("Cycle count: ~%.2f\n", (double)sys_get_battery_cycles() / 20.0);
}

static void print_meow(void)
{
	int64_t ticks = k_uptime_ticks();

	ticks %= ARRAY_SIZE(meows) * ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes) * ARRAY_SIZE(meow_colors); // silly number generator
	uint8_t meow = ticks / (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes) * ARRAY_SIZE(meow_colors));
	ticks %= ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes) * ARRAY_SIZE(meow_colors);
	uint8_t punctuation = ticks / (ARRAY_SIZE(meow_suffixes) * ARRAY_SIZE(meow_colors));
	ticks %= ARRAY_SIZE(meow_suffixes) * ARRAY_SIZE(meow_colors);
	uint8_t suffix = ticks / ARRAY_SIZE(meow_suffixes);
	uint8_t color = ticks % ARRAY_SIZE(meow_colors);

	printk("\033[38;5;%d;1m%s%s\033[0;38;2;255;255;255m%s\033[0m\n", meow_colors[color], meows[meow], meow_punctuations[punctuation], meow_suffixes[suffix]);
}

static int32_t parse_config_settings_id(char *s)
{
	int32_t id = parse_i32(s, 10);
	uint8_t buf[12];
	snprintk(buf, 12, "%d", id);
	if (strcmp(buf, s) != 0)
		return -1;
	return id;
}

static int parse_config_settings_write(char *s, int32_t v)
{
	int32_t id = parse_config_settings_id(s);
	uint16_t k = 0;
	int err = -1;
	for (int i = 0; i < CONFIG_SETTINGS_COUNT; i++)
	{
		for (int j = 0; j < config_settings_count[i]; j++)
		{
			if (id < 0 ? strcmp(s, config_settings_names[k]) == 0 : id == k)
			{
				switch (i)
				{
				case 0:
					if (v < 0 || v > 1)
						break;
					config_0_settings_write(j, v);
					err = 0;
					break;
				case 1:
					if (v < 0 || v > 1)
						break;
					config_1_settings_write(j, v);
					err = 0;
					break;
				case 2:
					if (v < INT16_MIN || v > INT16_MAX)
						break;
					config_2_settings_write(j, v);
					err = 0;
					break;
				case 3:
					config_3_settings_write(j, v);
					err = 0;
					break;
				default:
					break;
				}
				if (!err)
					printk("Updated config: %s=%d\n", config_settings_names[k], v);
				else
					printk("Invalid value\n");
				return err;
			}
			k++;
		}
	}
	printk("Invalid config name or id\n");
	return -1;
}

static void parse_config_settings_read(char *s)
{
	int32_t id = parse_config_settings_id(s);
	uint16_t k = 0;
	for (int i = 0; i < CONFIG_SETTINGS_COUNT; i++)
	{
		for (int j = 0; j < config_settings_count[i]; j++)
		{
			if (id < 0 ? strcmp(s, config_settings_names[k]) == 0 : id == k)
			{
				int32_t val = -1;
				switch (i)
				{
				case 0:
					val = CONFIG_0_SETTINGS_READ(j) ? 1 : 0;
					break;
				case 1:
					val = CONFIG_1_SETTINGS_READ(j) ? 1 : 0;
					break;
				case 2:
					val = CONFIG_2_SETTINGS_READ(j);
					break;
				case 3:
					val = CONFIG_3_SETTINGS_READ(j);
					break;
				default:
					break;
				}
				printk("Read config: %s=%d\n", config_settings_names[k], val);
				return;
			}
			k++;
		}
	}
	printk("Invalid config name or id\n");
}

static void parse_config_settings_read_all()
{
	uint16_t k = 0;
	for (int i = 0; i < CONFIG_SETTINGS_COUNT; i++)
	{
		for (int j = 0; j < config_settings_count[i]; j++)
		{
			int32_t val = -1;
			switch (i)
			{
			case 0:
				val = CONFIG_0_SETTINGS_READ(j) ? 1 : 0;
				break;
			case 1:
				val = CONFIG_1_SETTINGS_READ(j) ? 1 : 0;
				break;
			case 2:
				val = CONFIG_2_SETTINGS_READ(j);
				break;
			case 3:
				val = CONFIG_3_SETTINGS_READ(j);
				break;
			default:
				break;
			}
			printk("Read config: %s=%d\n", config_settings_names[k], val);
			k++;
		}
	}
}

static int parse_config_settings_reset(char *s)
{
	int32_t id = parse_config_settings_id(s);
	uint16_t k = 0;
	for (int i = 0; i < CONFIG_SETTINGS_COUNT; i++)
	{
		for (int j = 0; j < config_settings_count[i]; j++)
		{
			if (id < 0 ? strcmp(s, config_settings_names[k]) == 0 : id == k)
			{
				config_settings_reset(i, j);
				return 0;
			}
			k++;
		}
	}
	printk("Invalid config name or id\n");
	return -1;
}

static inline void strtolower(char *str)
{
	for (int i = 0; str[i]; i++)
		str[i] = tolower(str[i]);
}

static void print_help(void)
{
	printk("\nhelp                         Display this help text\n");

	printk("\ninfo                         Get device information\n");
	printk("uptime                       Get device uptime\n");
	printk("reboot                       Soft reset the device\n");
	printk("shutdown                     Power off the device\n");
	printk("battery                      Get battery information\n");
	printk("\nscan                         Restart sensor scan\n");
	printk("calibrate                    Calibrate sensor ZRO\n");
	printk("6-side                       Calibrate 6-side accelerometer\n");
#if SENSOR_MAG_EXISTS
	printk("mag                          Clear magnetometer calibration\n");
#endif
	printk("\nset <address> <id>         Manually set receiver\n");
	printk("\nping <address>             Ping specified address\n");
	printk("pair                         Enter pairing mode\n");
	printk("clear                        Clear pairing data\n");
	printk("wake                         Wake up ESB from suspended state\n");
#if DFU_EXISTS
	printk("\ndfu                          Enter DFU bootloader\n");
#endif
	printk("\nmeow                         Meow!\n");
	printk("\nled <r> <g> <b> <bright> <timeout>  LED Override\n");

#if SENSOR_MAG_EXISTS
	printk("\nreset_data (zro|acc|mag|bat|all)\n");
#else
	printk("\nreset_data (zro|acc|bat|all)\n");
#endif

	printk("\nlist_config                  Display available settings\n");
	printk("write_config (base64|<config name>|<config id>) <value>\n");
	printk("read_config (all|base64|<config name>|<config id>)\n");
	printk("reset_config (all|<config name>|<config id>)\n");
}

static void console_thread(void)
{
	#if USB_EXISTS
		console_getline_init();
	#endif
	bool was_connected = false;
	while (1) {
		// Todo Use events properly..
		// uint32_t evts = k_event_wait(&console_events, EVT_CONSOLE_USB_CONNECTED, false, K_FOREVER);
		// k_event_set_masked(&console_events, 0, EVT_CONSOLE_USB_CONNECTED);
		if(usb_connected) {
			if(!was_connected) {
				#if USB_EXISTS
					while (log_data_pending())
						k_usleep(1);
					k_msleep(100);
					printk("*** " CONFIG_USB_DEVICE_MANUFACTURER " " CONFIG_USB_DEVICE_PRODUCT " ***\n");
				#endif
				printk(FW_STRING);
				print_help();
				was_connected = true;
			}
	#if USB_EXISTS
			char *line = console_getline();
	#else
			char *line = rtt_console_getline();
	#endif

			char* argv[7] = {NULL}; // command and 4 args
			size_t argc = parse_args(line, argv, ARRAY_SIZE(argv));
			if(argc == 0)
				continue;
			if(argc > 0)
				strtolower(argv[0]); // lower case the command
			if(argc > 1)
				strtolower(argv[1]); // lower case the first argument
			// only care that the first words are matchable

			if (strcmp(argv[0], command_help) == 0)
			{
				print_help();
			}
			else if (strcmp(argv[0], command_info) == 0)
			{
				print_info();
			}
			else if (strcmp(argv[0], command_uptime) == 0)
			{
				uint64_t uptime = k_uptime_ticks();
				print_uptime(uptime, "Uptime");
				print_uptime(uptime - retained->uptime_latest + retained->uptime_sum, "Accumulated");
			}
			else if (strcmp(argv[0], command_reboot) == 0)
			{
				sys_request_system_reboot(false);
			}
			else if (strcmp(argv[0], command_shutdown) == 0)
			{
				sys_request_system_silent_off(true);
			}
			else if (strcmp(argv[0], command_battery) == 0)
			{
				print_battery_tracker();
			}
			else if (strcmp(argv[0], command_scan) == 0)
			{
				sensor_request_scan(true);
			}
			else if (strcmp(argv[0], command_calibrate) == 0)
			{
				sensor_request_calibration();
			}
			else if (strcmp(argv[0], command_wake) == 0)
			{
				esb_set_tracker_state(FIND_DONGLE);
			}
			else if (strcmp(argv[0], command_6_side) == 0)
			{
				sensor_request_calibration_6_side();
			}
	#if SENSOR_MAG_EXISTS
			else if (strcmp(argv[0], command_mag) == 0)
			{
				sensor_calibration_clear_mag(NULL, true);
			}
	#endif
			else if (strcmp(argv[0], command_set) == 0)
			{
				if (argc != 3)
				{
					printk("Invalid number of arguments\n");
					continue;
				}
				uint64_t addr = parse_u64(argv[1], 16);
				uint64_t tracker_id = parse_u64(argv[2], 10);
				uint8_t buf[17];
				snprintk(buf, 17, "%016llx", addr);
				if (addr != 0 && strcmp(buf, argv[1]) == 0)
					pairing_set_pair(addr, tracker_id);
				else
					printk("Invalid address\n");
			}
			else if (strcmp(argv[0], command_ping) == 0)
			{
				if (argc != 3)
				{
					printk("Invalid number of arguments\n");
					continue;
				}
				uint64_t addr = parse_u64(argv[1], 16);
				uint64_t channel = parse_u64(argv[2], 10);
				printk("Sending PING to %012llx on channel %d\n", addr, (int) channel);
				esb_ping(addr, channel);
			}
			else if (strcmp(argv[0], command_pair) == 0)
			{
				pairing_request_pair();
			}
			else if (strcmp(argv[0], command_clear) == 0)
			{
				pairing_clear_pair();
			}
	#if DFU_EXISTS
			else if (strcmp(argv[0], command_dfu) == 0)
			{
	#if ADAFRUIT_BOOTLOADER
				sys_request_system_dfu_uf2(false);
	#endif
	#if NRF5_BOOTLOADER
				gpio_pin_configure(gpio_dev, 19, GPIO_OUTPUT | GPIO_OUTPUT_INIT_LOW);
	#endif
			}
	#endif
			else if (strcmp(argv[0], command_meow) == 0)
			{
				print_meow();
			}
			else if (strcmp(argv[0], command_led) == 0)
			{
				if (argc != 6)
				{
					printk("Invalid number of arguments\n");
					continue;
				}
				uint64_t r = parse_u64(argv[1], 16);
				uint64_t g = parse_u64(argv[2], 16);
				uint64_t b = parse_u64(argv[3], 16);
				uint64_t br = parse_u64(argv[4], 16);
				uint64_t timeout = parse_u64(argv[5], 16);
				led_override(U_PATTERN_ON, r, g, b, br, timeout);
			}
			else if (strcmp(argv[0], command_reset_data) == 0)
			{
				if (argc != 2)
					printk("Invalid number of arguments\n");
				else if (strcmp(argv[1], command_reset_arg_zro) == 0)
					sensor_calibration_clear(NULL, NULL, true);
				else if (strcmp(argv[1], command_reset_arg_acc) == 0)
					sensor_calibration_clear_6_side(NULL, true);
	#if SENSOR_MAG_EXISTS
				else if (strcmp(argv[1], command_reset_arg_mag) == 0)
					sensor_calibration_clear_mag(NULL, true);
	#endif
				else if (strcmp(argv[1], command_reset_arg_bat) == 0)
					sys_reset_battery_tracker();
				else if (strcmp(argv[1], command_reset_arg_all) == 0)
					sys_clear();
				else
					printk("Invalid argument\n");
			}
			else if (strcmp(line, command_list_config) == 0)
			{
				uint16_t k = 0;
				for (int i = 0; i < CONFIG_SETTINGS_COUNT; i++)
				{
					printk("Config %d:\n", i);
					for (int j = 0; j < config_settings_count[i]; j++)
					{
						printk("%u: %s\n", k, config_settings_names[k]);
						k++;
					}
				}
			}
			else if (strcmp(argv[0], command_write_config) == 0)
			{
				if (argc != 3)
				{
					printk("Invalid number of arguments\n");
				}
				else if (strcmp(argv[1], command_wr_arg_base64) == 0)
				{
					uint8_t *tmp = k_malloc(128);
					uint16_t len = 0;
					int err = base64_decode(tmp, 128, (size_t *)&len, argv[2], 172);
					if (err)
					{
						printk("Unable to decode input");
						continue;
					}
					//printk("decode: %d, len %d\n", err, len);
					memcpy(retained->settings, tmp, sizeof(retained->settings));
					config_settings_init(); // reset any non-overridden values
					sys_write(SETTINGS_ID, NULL, retained->settings, sizeof(retained->settings));
					k_free(tmp);
					printk("Updated config\n");
				}
				else
				{
					int32_t val = parse_i32(argv[2], 10);
					parse_config_settings_write(argv[1], val);
				}
			}
			else if (strcmp(line, command_read_config) == 0)
			{
				if (argc != 2)
				{
					printk("Invalid number of arguments\n");
				}
				else if (strcmp(argv[1], command_wr_arg_all) == 0)
				{
					parse_config_settings_read_all();
				}
				else if (strcmp(argv[1], command_wr_arg_base64) == 0)
				{
					uint8_t *tmp = k_malloc(173);
					uint16_t len = 0;
					base64_encode(tmp, 173, (size_t *)&len, retained->settings, 128);
					//printk("encode: %d, len %d\n", err, len);
					printk("%s\n", tmp);
					k_free(tmp);
				}
				else
				{
					parse_config_settings_read(argv[1]);
				}
			}
			else if (strcmp(line, command_reset_config) == 0)
			{
				if (argc != 2)
				{
					printk("Invalid number of arguments\n");
				}
				else if (strcmp(argv[1], command_wr_arg_all) == 0)
				{
					config_settings_reset_all();
				}
				else
				{
					if (!parse_config_settings_reset(argv[1]))
						printk("Reset config: %s\n", argv[1]);
				}
			}
			else if (strcmp(line, command_nvs) == 0)
			{
				sys_nvs_stats();
			}
			else
			{
				printk("Unknown command\n");
			}
		} else {
			was_connected = false;
			k_msleep(10);
		}
	}
}

#endif