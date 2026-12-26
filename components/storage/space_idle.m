/*
 * libhakios-spaceidle.dylib, in spaceattributiond only. The helper attributes storage to apps with a feature of APFS ("clone mapping") that
 * this data volume does not have: it says so and exits, without having read the message that started it. launchd therefore starts it again
 * every 10 seconds, for good. Here it takes the messages, turns each caller away as a phone without the feature does, and sleeps.
 */
#import <Foundation/Foundation.h>
#include <dispatch/dispatch.h>
#include <objc/runtime.h>

/* (no xpc header in the open SDK) */
typedef void *xpc_object_t, *xpc_connection_t;
extern const struct _xpc_type_s _xpc_type_connection;
extern const void *xpc_get_type(xpc_object_t object);
extern xpc_connection_t xpc_connection_create_mach_service(const char *name, dispatch_queue_t queue, uint64_t flags);
extern void xpc_connection_set_event_handler(xpc_connection_t connection, void (^handler)(xpc_object_t));
extern void xpc_connection_resume(xpc_connection_t connection);
extern void xpc_connection_cancel(xpc_connection_t connection);
#define LISTENER 1                      /* XPC_CONNECTION_MACH_SERVICE_LISTENER */

static BOOL (*old_supported)(id, SEL);

static void
turn_away(const char *service)
{
	xpc_connection_t listener = xpc_connection_create_mach_service(service, dispatch_get_main_queue(),
	    LISTENER);

	xpc_connection_set_event_handler(listener, ^(xpc_object_t peer) {
		if (xpc_get_type(peer) != (const void *)&_xpc_type_connection) {
			return;
		}
		xpc_connection_set_event_handler(peer, ^(xpc_object_t event) {
			(void)event;
		});
		xpc_connection_resume(peer);
		xpc_connection_cancel(peer);
	});
	xpc_connection_resume(listener);
}

static BOOL
new_supported(id self, SEL cmd)
{
	if (old_supported(self, cmd)) {
		return YES;
	}
	turn_away("com.apple.spaceattributiond");
	turn_away("com.apple.spaceattributiond.public");
	dispatch_main();
}

__attribute__((constructor))
static void
start(void)
{
	Class helper = objc_getClass("SAHelper");
	Method m = helper != Nil ? class_getClassMethod(helper, sel_registerName("isSAFSupported")) : NULL;

	if (m != NULL) {
		old_supported = (BOOL (*)(id, SEL))method_setImplementation(m, (IMP)new_supported);
	}
}
