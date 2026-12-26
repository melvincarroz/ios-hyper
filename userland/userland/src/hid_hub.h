/*
 * (2026-12-02, popsicle) The sensor hub's other sensors for Darwin: the ambient light, the proximity, the compass and the
 * barometer, as HID services of backboardd's own event server beside the orientation's, the accelerometer's and the
 * gyroscope's (hid_orientation.h, hid_motion.h, hid_gyro.h).
 *
 * The kernel reads them from the audio DSP's sensor hub (drivers/board/ssc_sm8850.h, boot-arg ssc=3) and says the
 * latest of each in a sysctl; nothing else of Darwin's reads a sysctl of ours, so this file sends them through services
 * an iPhone's always-on processor would have:
 *
 *   ambient light   page 0xff00 usage 4; events of type 12 (IOHIDEventCreateAmbientLightSensorEvent): the level
 *                   (field 0xc0000) and the illuminance (0xc000b) in lux -- what CoreBrightness reads
 *                   (-[CBALSEvent initWithHIDEvent:andService:], iOS 27.0: type 12, 0xc0000 or 0xc000b) -- and, since
 *                   2026-12-19, the light's colour for True Tone: colour space 1 (0xc0006), X Y Z (0xc0007 to 0xc0009,
 *                   Y in lux) and the temperature (0xc000a). CoreBrightness takes the service for a colour sensor by its
 *                   properties "crgb" (not 0) and "ALSSensorType" (9). From hw.sensors.light (lux, then kelvin, in
 *                   thousandths: light_colour.h), at once on a change of a twentieth or more, else every 2 s.
 *   proximity       page 0xff00 usage 8; type 14 (IOHIDEventCreateProximtyEvent, Apple's spelling): near = large body
 *                   contact | receiver (0x41), far = 0. From hw.sensors.proximity, on each change and every 5 s.
 *   compass         page 0xff00 usage 0xa; type 21 (IOHIDEventCreateCompassEvent): x y z in uT on Darwin's axes. From
 *                   hw.sensors.mag, every COMPASS_MS.
 *   barometer       page 0x20 usage 0x31 (HID sensors: atmospheric pressure); type 31
 *                   (IOHIDEventCreateAtmosphericPressureEvent): kPa. From hw.sensors.pressure (Pa), every second.
 *
 * The services are made at once (from the input thread, before it lets CoreBrightness's wait for its light sensor end:
 * inject.c wait_for_als_arrival()) when the kernel has hw.sensors.lux -- a kernel without the hub's driver gets none, as
 * before. The usages of the compass and the barometer are those the Pixel 5 port (ios-redfin) chose from IOHIDFamily's
 * tables; which of the services Darwin opens is said in the log (the "ReportInterval" a client sets, see inject.c).
 * The calls that make the events are looked up by name: a Darwin without one gets no such service and a line.
 */
#ifndef HAKIOS_HID_HUB_H
#define HAKIOS_HID_HUB_H

#include "light_colour.h"

#define HUB_LOOK_MS             40      /* how often the kernel's numbers are looked at (the compass's pace) */
#define HUB_LIGHT_AGAIN_MS      2000
#define HUB_PROX_AGAIN_MS       5000
#define HUB_PRESSURE_MS         1000
#define HID_USAGE_ALS           0x04
#define HID_USAGE_PROXIMITY     0x08
#define HID_USAGE_COMPASS       0x0a
#define HID_USAGE_PRESSURE      0x31    /* (HID sensor page 0x20: environmental, atmospheric pressure) */
#define FIELD_ALS_LEVEL         0xc0000
#define FIELD_ALS_COLOR_SPACE   0xc0006
#define FIELD_ALS_X              0xc0007 /* ... 0xc0008 Y, 0xc0009 Z */
#define FIELD_ALS_KELVIN        0xc000a
#define FIELD_ALS_ILLUMINANCE   0xc000b
#define ALS_TYPE_COLOUR         9
#define PROX_NEAR_MASK          0x41    /* kIOHIDProximityDetectionLargeBodyContact | ...Receiver */

typedef IOHIDEventRef (*hub_als_fn)(CFAllocatorRef, uint64_t, int32_t, int32_t, int32_t, int32_t, int32_t, uint32_t);
typedef IOHIDEventRef (*hub_prox_fn)(CFAllocatorRef, uint64_t, uint32_t, uint32_t);
typedef IOHIDEventRef (*hub_xyz_fn)(CFAllocatorRef, uint64_t, double, double, double, uint32_t);
typedef IOHIDEventRef (*hub_pressure_fn)(CFAllocatorRef, uint64_t, double, uint32_t, uint32_t);
typedef void (*hub_set_double_fn)(IOHIDEventRef, uint32_t, double);

static hub_als_fn hub_als_create;
static hub_prox_fn hub_prox_create;
static hub_xyz_fn hub_compass_create;
static hub_pressure_fn hub_pressure_create;
static hub_set_double_fn hub_set_double;

struct hub_service {
	const char *name;
	IOHIDServiceClientRef service;
	struct service *kept;
	long long said;                 /* the "ReportInterval" last said in the log */
	unsigned sent;
};

static struct hub_service hub_als = { "light" }, hub_prox = { "proximity" }, hub_compass = { "compass" },
    hub_pressure = { "barometer" };

/*
 * Raise to wake: the hub's own detector (its sns_tilt_to_wake: the phone lifted and turned towards the face) counts in
 * hw.sensors.wake_gestures. A new one while the panel is dark (hw.backlight.power 0) and nothing is near the screen
 * (not in a pocket) wakes the display as a tap does here when the display is off (input_thread(): the lock button
 * pressed once). Never while the panel is lit: that press would lock the phone.
 */
static IOHIDServiceClientRef hub_buttons;

static void
hub_raise_to_wake(uint32_t *seen)
{
	int now = orientation_kernel_number("hw.sensors.wake_gestures"), power, prox;

	if (now < 0 || (uint32_t)now == *seen) {
		return;
	}
	*seen = (uint32_t)now;
	power = orientation_kernel_number("hw.backlight.power");
	prox = orientation_kernel_number("hw.sensors.proximity");
	if (hub_buttons == NULL || power != 0 || prox == 1) {
		say("hakios: hub: raise to wake #%d: not woken (panel %d, proximity %d)\n", now, power, prox);
		return;
	}
	press_lock_button(hub_buttons, mach_absolute_time());
	say("hakios: hub: raise to wake #%d: the display woken\n", now);
}

static bool
hub_kernel_text(const char *name, char *text, size_t size)
{
	size_t got = size - 1;

	if (sysctlbyname(name, text, &got, NULL, 0) != 0) {
		return false;
	}
	text[got < size ? got : size - 1] = '\0';
	return true;
}

static void
hub_dispatch(struct hub_service *h, IOHIDEventRef event)
{
	if (event == NULL) {
		return;
	}
	IOHIDEventSetIntegerValue(event, FIELD_IS_BUILT_IN, 1);
	IOHIDVirtualServiceClientDispatchEvent(h->service, event);
	CFRelease(event);
	if (h->sent++ == 0) {
		say("hakios: hub: the first %s event sent\n", h->name);
	}
}

/* a client's "ReportInterval" for a service, said when it changes: which of them Darwin opens */
static bool
hub_wanted(struct hub_service *h)
{
	long long asked = h->kept != NULL ? h->kept->report_interval : -1;

	if (asked != h->said) {
		say("hakios: hub: %s: a client asks for an event every %lld us\n", h->name, asked);
		h->said = asked;
	}
	return asked != 0;
}

static void *
hub_thread(__unused void *arg)
{
	int32_t lux_sent = -1, prox_sent = -2;
	uint64_t light_at = 0, prox_at = 0, pressure_at = 0;
	uint32_t sequence = 0, wakes_seen;
	int kelvin = LIGHT_KELVIN_DAY, kelvin_sent = 0, kelvin_said = 0;
	int first = orientation_kernel_number("hw.sensors.wake_gestures");

	wakes_seen = first > 0 ? (uint32_t)first : 0;
	pthread_setname_np("hakios hub");
	for (;;) {
		hub_raise_to_wake(&wakes_seen);
		uint64_t now = orientation_now_ms(), stamp = mach_absolute_time();
		int lux = orientation_kernel_number("hw.sensors.lux"), prox = orientation_kernel_number("hw.sensors.proximity");
		int pa = orientation_kernel_number("hw.sensors.pressure");
		char text[96], light[160];
		long long numbers[2];
		bool coloured = false;

		if (hub_set_double != NULL && hub_kernel_text("hw.sensors.light", light, sizeof(light)) &&
		    sscanf(light, "%lld %lld", &numbers[0], &numbers[1]) == 2) {
			coloured = true;
			kelvin = light_kelvin(numbers[0], numbers[1], kelvin);
		}
		if (hub_als.service != NULL && lux >= 0 && hub_wanted(&hub_als) &&
		    (lux_sent < 0 || now - light_at >= HUB_LIGHT_AGAIN_MS || (lux - lux_sent) * 20 > lux_sent ||
		    (lux_sent - lux) * 20 > lux_sent || abs(kelvin - kelvin_sent) * 20 > kelvin_sent)) {
			IOHIDEventRef e = hub_als_create(NULL, stamp, lux / 1000, 0, 0, 0, 0, 0);

			if (e != NULL) {
				IOHIDEventSetIntegerValue(e, FIELD_ALS_LEVEL, lux / 1000);
				IOHIDEventSetIntegerValue(e, FIELD_ALS_COLOR_SPACE, 0);
				if (hub_set_double != NULL) {
					hub_set_double(e, FIELD_ALS_ILLUMINANCE, lux / 1000.0);
				}
				if (coloured) {
					double xyz[3];

					light_xyz(lux / 1000.0, kelvin, xyz);
					IOHIDEventSetIntegerValue(e, FIELD_ALS_COLOR_SPACE, 1);
					for (uint32_t i = 0; i < 3; i++) {
						hub_set_double(e, FIELD_ALS_X + i, xyz[i]);
					}
					hub_set_double(e, FIELD_ALS_KELVIN, kelvin);
					if (abs(kelvin - kelvin_said) * 10 > kelvin_said) {
						say("hakios: hub: the light's colour: %d K (%d.%d lux), XYZ %.2f %.2f %.2f\n", kelvin, lux / 1000,
						    lux % 1000 / 100, xyz[0], xyz[1], xyz[2]);
						kelvin_said = kelvin;
					}
				}
			}
			kelvin_sent = kelvin;
			hub_dispatch(&hub_als, e);
			lux_sent = lux;
			light_at = now;
		}
		if (hub_prox.service != NULL && prox >= 0 && hub_wanted(&hub_prox) && (prox != prox_sent || now - prox_at >= HUB_PROX_AGAIN_MS)) {
			if (prox != prox_sent) {
				say("hakios: hub: proximity %s\n", prox ? "NEAR" : "far");
			}
			hub_dispatch(&hub_prox, hub_prox_create(NULL, stamp, prox ? PROX_NEAR_MASK : 0, 0));
			prox_sent = prox;
			prox_at = now;
		}
		if (hub_compass.service != NULL && hub_wanted(&hub_compass) && hub_kernel_text("hw.sensors.mag", text, sizeof(text))) {
			int m[4];

			if (sscanf(text, "%d %d %d %d", &m[0], &m[1], &m[2], &m[3]) == 4 && (m[0] | m[1] | m[2]) != 0) {
				hub_dispatch(&hub_compass, hub_compass_create(NULL, stamp, m[0] / 1000.0, m[1] / 1000.0, m[2] / 1000.0, 0));
			}
		}
		if (hub_pressure.service != NULL && pa > 0 && hub_wanted(&hub_pressure) && now - pressure_at >= HUB_PRESSURE_MS) {
			hub_dispatch(&hub_pressure, hub_pressure_create(NULL, stamp, pa / 1000.0, ++sequence, 0));
			pressure_at = now;
		}
		usleep(HUB_LOOK_MS * 1000);
	}
	return NULL;
}

/* one service, if its event call is there */
static void
hub_make(IOHIDEventSystemClientRef client, struct hub_service *h, const char *product, int page, int usage, void *call,
    const char *call_name, CFDictionaryRef more)
{
	if (call == NULL) {
		say("hakios: hub: this Darwin's IOKit has no %s: no %s service\n", call_name, h->name);
		return;
	}
	h->said = -2;
	h->service = make_service_with(client, product, page, usage, false, &h->kept, more);
	say("hakios: hub: %s service %p (page %#x, usage %#x)\n", h->name, (void *)h->service, page, usage);
}

/* From the input thread, before CoreBrightness's wait for a light sensor ends: the services, then their thread. */
static void
hub_start(IOHIDEventSystemClientRef client, IOHIDServiceClientRef buttons)
{
	pthread_t thread;
	int lux = 0;
	size_t size = sizeof(lux);

	if (sysctlbyname("hw.sensors.lux", &lux, &size, NULL, 0) != 0) {
		return;                 /* (a kernel without the sensor hub's driver: no such services, as before) */
	}
	hub_buttons = buttons;
	hub_als_create = (hub_als_fn)dlsym(RTLD_DEFAULT, "IOHIDEventCreateAmbientLightSensorEvent");
	hub_prox_create = (hub_prox_fn)dlsym(RTLD_DEFAULT, "IOHIDEventCreateProximtyEvent");
	hub_compass_create = (hub_xyz_fn)dlsym(RTLD_DEFAULT, "IOHIDEventCreateCompassEvent");
	hub_pressure_create = (hub_pressure_fn)dlsym(RTLD_DEFAULT, "IOHIDEventCreateAtmosphericPressureEvent");
	hub_set_double = (hub_set_double_fn)dlsym(RTLD_DEFAULT, "IOHIDEventSetDoubleValue");
	{
		char light[160];
		const int one = 1, type = ALS_TYPE_COLOUR;
		const void *keys[] = { CFSTR("crgb"), CFSTR("ALSSensorType") };
		const void *values[] = { CFNumberCreate(NULL, kCFNumberIntType, &one), CFNumberCreate(NULL, kCFNumberIntType, &type) };
		CFDictionaryRef colour = NULL;

		/* (a colour sensor only where the kernel tells the colour and this IOKit can put it into an event) */
		if (hub_set_double != NULL && hub_kernel_text("hw.sensors.light", light, sizeof(light))) {
			colour = CFDictionaryCreate(NULL, keys, values, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
		}
		hub_make(client, &hub_als, "HakiOS ambient light", HID_PAGE_APPLE_VENDOR, HID_USAGE_ALS, (void *)hub_als_create,
		    "IOHIDEventCreateAmbientLightSensorEvent", colour);
		if (colour != NULL) {
			CFRelease(colour);
		}
		CFRelease(values[0]);
		CFRelease(values[1]);
	}
	hub_make(client, &hub_prox, "HakiOS proximity", HID_PAGE_APPLE_VENDOR, HID_USAGE_PROXIMITY, (void *)hub_prox_create,
	    "IOHIDEventCreateProximtyEvent", NULL);
	hub_make(client, &hub_compass, "HakiOS compass", HID_PAGE_APPLE_VENDOR, HID_USAGE_COMPASS, (void *)hub_compass_create,
	    "IOHIDEventCreateCompassEvent", NULL);
	hub_make(client, &hub_pressure, "HakiOS barometer", HID_PAGE_SENSOR, HID_USAGE_PRESSURE, (void *)hub_pressure_create,
	    "IOHIDEventCreateAtmosphericPressureEvent", NULL);
	if (pthread_create(&thread, NULL, hub_thread, NULL) == 0) {
		pthread_detach(thread);
	}
}

#endif /* HAKIOS_HID_HUB_H */
