/*
 * Custom `led_ctrl` shell command for the shell test shield.
 * Command shape follows https://michaelangerer.dev/zephyr/2023/02/12/zephyr-basics-shell.html
 *
 *   led_ctrl turn_on red
 *   led_ctrl turn_off green
 *   led_ctrl blink blue
 *   led_ctrl blink *
 *
 * The `app say_hello <name>` command follows
 * https://www.luisllamas.es/en/zephyr-shell-tools/
 *
 * Board LEDs are read from devicetree, not hard-coded by pin number:
 *   nice_nano / chloroplast : blue_led (P0.15, active high)
 *   xiao_ble               : led0 red (P0.26), led1 green (P0.30),
 *                            led2 blue (P0.06), all active low
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/shell/shell.h>
#include <zephyr/devicetree.h>

#include <string.h>

#if DT_NODE_EXISTS(DT_NODELABEL(blue_led))
#define SHELL_LED_BLUE_NODE DT_NODELABEL(blue_led)
#elif DT_NODE_EXISTS(DT_NODELABEL(led2))
#define SHELL_LED_BLUE_NODE DT_NODELABEL(led2)
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(led0))
#define SHELL_LED_RED_NODE DT_NODELABEL(led0)
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(led1))
#define SHELL_LED_GREEN_NODE DT_NODELABEL(led1)
#endif

#if !defined(SHELL_LED_RED_NODE) && !defined(SHELL_LED_GREEN_NODE) && \
	!defined(SHELL_LED_BLUE_NODE)
#error "shell shield needs a gpio-leds node (blue_led, led0/led1/led2)"
#endif

enum shell_led_state {
	SHELL_LED_OFF,
	SHELL_LED_ON,
	SHELL_LED_BLINKING,
};

struct shell_led {
	const char *name;
	struct gpio_dt_spec spec;
	enum shell_led_state state;
};

#ifdef SHELL_LED_RED_NODE
#define SHELL_LED_RED_ENTRY \
	{"red", GPIO_DT_SPEC_GET(SHELL_LED_RED_NODE, gpios), SHELL_LED_OFF},
#define SHELL_LED_RED_CMD SHELL_CMD(red, NULL, "Red LED", NULL),
#else
#define SHELL_LED_RED_ENTRY
#define SHELL_LED_RED_CMD
#endif

#ifdef SHELL_LED_GREEN_NODE
#define SHELL_LED_GREEN_ENTRY \
	{"green", GPIO_DT_SPEC_GET(SHELL_LED_GREEN_NODE, gpios), SHELL_LED_OFF},
#define SHELL_LED_GREEN_CMD SHELL_CMD(green, NULL, "Green LED", NULL),
#else
#define SHELL_LED_GREEN_ENTRY
#define SHELL_LED_GREEN_CMD
#endif

#ifdef SHELL_LED_BLUE_NODE
#define SHELL_LED_BLUE_ENTRY \
	{"blue", GPIO_DT_SPEC_GET(SHELL_LED_BLUE_NODE, gpios), SHELL_LED_OFF},
#define SHELL_LED_BLUE_CMD SHELL_CMD(blue, NULL, "Blue LED", NULL),
#else
#define SHELL_LED_BLUE_ENTRY
#define SHELL_LED_BLUE_CMD
#endif

static struct shell_led shell_leds[] = {
	SHELL_LED_RED_ENTRY
	SHELL_LED_GREEN_ENTRY
	SHELL_LED_BLUE_ENTRY
};

static void apply_led_states(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(shell_leds); i++) {
		const struct gpio_dt_spec *spec = &shell_leds[i].spec;

		switch (shell_leds[i].state) {
		case SHELL_LED_OFF:
			(void)gpio_pin_set_dt(spec, 0);
			break;
		case SHELL_LED_ON:
			(void)gpio_pin_set_dt(spec, 1);
			break;
		case SHELL_LED_BLINKING:
			(void)gpio_pin_toggle_dt(spec);
			break;
		}
	}
}

static void shell_led_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		apply_led_states();
		k_sleep(K_MSEC(1000));
	}
}

K_THREAD_STACK_DEFINE(shell_led_stack, 1024);
static struct k_thread shell_led_thread_data;

static int shell_leds_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	for (size_t i = 0; i < ARRAY_SIZE(shell_leds); i++) {
		if (!device_is_ready(shell_leds[i].spec.port)) {
			printk("led_ctrl: GPIO port not ready for %s\n",
			       shell_leds[i].name);
			return -ENODEV;
		}
		(void)gpio_pin_configure_dt(&shell_leds[i].spec,
					    GPIO_OUTPUT_INACTIVE);
	}

	k_thread_create(&shell_led_thread_data, shell_led_stack,
			K_THREAD_STACK_SIZEOF(shell_led_stack), shell_led_thread,
			NULL, NULL, NULL, 7, 0, K_NO_WAIT);
	return 0;
}

SYS_INIT(shell_leds_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

static void set_led_state_by_name(enum shell_led_state state, const char *name)
{
	for (size_t i = 0; i < ARRAY_SIZE(shell_leds); i++) {
		if (strcmp(name, "*") == 0 ||
		    strcmp(name, shell_leds[i].name) == 0) {
			shell_leds[i].state = state;
		}
	}
}

static int handle_turn_on(const struct shell *sh, size_t argc, char **argv)
{
	for (size_t i = 1; i < argc; i++) {
		shell_print(sh, "Turning on %s LED", argv[i]);
		set_led_state_by_name(SHELL_LED_ON, argv[i]);
	}
	return 0;
}

static int handle_turn_off(const struct shell *sh, size_t argc, char **argv)
{
	for (size_t i = 1; i < argc; i++) {
		shell_print(sh, "Turning off %s LED", argv[i]);
		set_led_state_by_name(SHELL_LED_OFF, argv[i]);
	}
	return 0;
}

static int handle_blink(const struct shell *sh, size_t argc, char **argv)
{
	for (size_t i = 1; i < argc; i++) {
		shell_print(sh, "Blinking %s LED", argv[i]);
		set_led_state_by_name(SHELL_LED_BLINKING, argv[i]);
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(shell_led_names,
	SHELL_LED_RED_CMD
	SHELL_LED_GREEN_CMD
	SHELL_LED_BLUE_CMD
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(shell_led_actions,
	SHELL_CMD(turn_on, &shell_led_names, "Turn an LED on", handle_turn_on),
	SHELL_CMD(turn_off, &shell_led_names, "Turn an LED off", handle_turn_off),
	SHELL_CMD(blink, &shell_led_names, "Make an LED blink", handle_blink),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(led_ctrl, &shell_led_actions, "Control board LEDs", NULL);

/* app say_hello <name> - argument handling example from Luis Llamas. */
static int cmd_say_hello(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	shell_print(sh, "Hello %s!", argv[1]);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(shell_app_subcmds,
	SHELL_CMD_ARG(say_hello, NULL,
		      "Greets someone. Usage: app say_hello <name>",
		      cmd_say_hello, 2, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(app, &shell_app_subcmds, "My application commands", NULL);
