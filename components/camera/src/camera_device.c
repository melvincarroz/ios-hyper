/*
 * The phone's cameras as Darwin's capture stack wants them: a FigCaptureDevice with two FigCaptureStreams,
 * the wide camera as the back camera and the front one as the front camera, made for mediaserverd's
 * BWFigCaptureDeviceVendor in place of the device Apple's H10ISP.mediacapture makes of the iPhone's ISP
 * (part of libhakios-media.dylib; inject_media.c gives the vendor our device's create function when
 * the kernel has a camera: cam=5).
 *
 * Both are CoreMedia "derived objects" (CMDerivedObjectCreate): a table of functions for the base
 * class (properties) and one for the device or stream class, as H10ISP's are laid out in Darwin 16.5:
 *   device  RequestStreams, RelinquishStreams (and a processing session and Pearl calibration, not here)
 *   stream  Start, Stop, AddAttachmentsToSampleBuffer
 * A stream's frames go to the capture graph through the blocks it is given in its property
 * "VideoOutputHandlers" ({ output: { PixelBufferHandler: ^(CVPixelBufferRef, CMTime) } }), for the
 * outputs "VideoOutputConfigurations" describes (the graph's own buffer pools) and "VideoOutputsEnabled"
 * switches on. A frame: read from the kernel's /dev/hakios-camera (RAW10), made into a picture by
 * camera_isp.c (exposure, white balance kept to the sensor's reference lights, the colour matrix and
 * lens shading of the camera's own tuning, gamma, zoom), one pixel buffer for each output, with the
 * metadata the graph keeps its frame statistics and its zoom by. The kernel gives one sensor's frames
 * at a time: a stream that starts stops the other's frames and has the kernel change sensors.
 *
 * The formats the streams offer are named as the iPhone X's cameras' are in CMCapture's
 * D22/AVCaptureSession.plist (FigCaptureStreamFormats, by the sensor sizes and frame rates the plist
 * matches them by), so that their AVCaptureDevice formats and session presets resolve: the pictures
 * are scaled from the sensor's frames to whatever size is asked for.
 *
 * The shutter: StillImageCaptureNow asks for one frame of the whole sensor on the StillImage output
 * (the time machine's TimeMachineSuspendNow/ResumeNow are taken and ignored). Focus, where there is
 * a lens motor (all four lenses now): by contrast, continuous, and on the window a tap gives (af_frame()).
 *
 * Everything asked of the device and the streams that is not answered here is said in mediaserverd's
 * log ("hakios: camera: ..."), once per property.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <IOSurface/IOSurfaceRef.h>
#include <ctype.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <time.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <math.h>
#include <pthread.h>
#include <pthread/qos.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include "camera_isp.h"
#include "nv12_scale.h"
#ifdef HAKIOS_IOS27
#include "gpu_isp_internal.h"
#endif

#ifdef HAKIOS_IOS27
extern int hakios_camera_log;           /* (inject_capture.c: the standard error from before the Metal plug-in's pipe) */
#endif
void hakios_camera_say(const char *format, ...) __attribute__((format(printf, 1, 2)));

void
hakios_camera_say(const char *format, ...)
{
	char line[400];
	va_list ap;
#ifdef HAKIOS_IOS27
	/* (12-01: the time of day, to set the camera's start against the app's own os_log lines) */
	struct timeval tv;
	struct tm tm;

	gettimeofday(&tv, NULL);
	localtime_r(&tv.tv_sec, &tm);
	int n = snprintf(line, sizeof(line), "hakios: camera: %02d:%02d:%02d.%03d ", tm.tm_hour, tm.tm_min, tm.tm_sec,
	    (int)(tv.tv_usec / 1000));
#else
	int n = snprintf(line, sizeof(line), "hakios: camera: ");
#endif

	va_start(ap, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) {
		n = sizeof(line) - 2;
	}
	line[n++] = '\n';
#ifdef HAKIOS_IOS27
	write(hakios_camera_log, line, (size_t)n);
	{
		/*
		 * (2026-12-30) Keep the camera's own lines where they can be read over SSH:
		 * mediaserverd's original stderr is not readable, and /private/var/tmp lasts
		 * for this boot (enough for a measurement; cleared at the next boot).
		 */
		static pthread_mutex_t log_lock = PTHREAD_MUTEX_INITIALIZER;
		static int log = -1;

		pthread_mutex_lock(&log_lock);
		if (log < 0) {
			log = open("/private/var/tmp/camera_device.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
			if (log >= 0) {
				struct stat st;

				if (fstat(log, &st) == 0 && st.st_size > 8 << 20) {
					(void)ftruncate(log, 0);
				}
			}
		}
		if (log >= 0) {
			(void)write(log, line, (size_t)n);
		}
		pthread_mutex_unlock(&log_lock);
	}
#else
	write(2, line, (size_t)n);
#endif
}
#define say hakios_camera_say
#define SENSOR_TELE     4       /* (the kernel's sensor number of the telephoto: camera_sm8850.c links[3].ios) */
#define SENSOR_FRONT    2       /* (the kernel's sensor number of the front camera: camera_sm8850.c DARWIN_FRONT) */
#define SENSOR_WIDE     1       /* (the kernel's sensor number of the wide camera: camera_sm8850.c links[2].ios) */

/* ---- CoreMedia's derived objects, as Darwin 16.5 lays them out ---------------------------------------- */

typedef struct OpaqueCMBaseObject *CMBaseObjectRef;
typedef const void *CMBaseClassID;

struct base_class {
	uint64_t        version;
	uint64_t        storage_size;
	Boolean         (*equal)(CMBaseObjectRef, CMBaseObjectRef);
	OSStatus        (*invalidate)(CMBaseObjectRef);
	void            (*finalize)(CMBaseObjectRef);
	CFStringRef     (*copy_debug_description)(CMBaseObjectRef);
	OSStatus        (*copy_property)(CMBaseObjectRef, CFStringRef, CFAllocatorRef, void *);
	OSStatus        (*set_property)(CMBaseObjectRef, CFStringRef, CFTypeRef);
	OSStatus        (*notification_barrier)(CMBaseObjectRef);
	const void *    protocols;
	const void *    reserved;
};
struct device_class {
	uint64_t        version;                /* 3 */
	void *          processing_session_create;
	OSStatus        (*request_streams)(CMBaseObjectRef, CFArrayRef, CFDictionaryRef);
	OSStatus        (*relinquish_streams)(CMBaseObjectRef, CFArrayRef, CFDictionaryRef);
	void *          pearl_calibration;
};
struct stream_class {
	uint64_t        version;                /* 2 */
	OSStatus        (*start)(CMBaseObjectRef);
	OSStatus        (*stop)(CMBaseObjectRef);
	OSStatus        (*add_attachments)(CMBaseObjectRef, CMSampleBufferRef, CFDictionaryRef);
};
struct vtable {
	const void *    reserved;
	const struct base_class *base;
	const void *    derived;
};

#define ERR_PARAM               (-12780)
#define ERR_NOT_AVAILABLE       (-12783)
#define ERR_UNSUPPORTED         (-12782)

static OSStatus (*derived_create)(CFAllocatorRef, const struct vtable *, CMBaseClassID, CMBaseObjectRef *);
static void *(*derived_storage)(CMBaseObjectRef);
static CMBaseClassID (*device_class_id)(void);
static CMBaseClassID (*stream_class_id)(void);
static CFStringRef port_back;           /* kFigCapturePortType_BackFacingCamera */
static CFStringRef port_front;          /* kFigCapturePortType_FrontFacingCamera */

/*
 * The frames' metadata: what H10ISP's stream attaches to every frame (a dictionary under
 * kFigCaptureSampleBufferAttachmentKey_MetadataDictionary, through the stream's
 * AddAttachmentsToSampleBuffer when the graph defers it), and what the capture device keeps its frame
 * statistics of. -[BWFrameStatisticsByPortType updateWithFrameMetadata:updateFocusDistance:] counts
 * a frame only for a buffer that has it, and -[BWFigVideoCaptureDevice
 * _stillImageCaptureInProgressSubstateForFrameStatisticsByPortType:...] puts a standard photograph
 * off until more than four frames have been counted (then only while AFStatus is 2, a coarse focus
 * scan): without it the shutter's capture was put off on every frame (the retry in
 * _updateStateUsingVideoSampleBuffer:fromCaptureStream:), for ever, and StillImageCaptureNow never
 * came. The dictionary goes on the pixel buffer too, and mutable, as the ISP's does: FigImageControl_Focus
 * (the device's camera controls, on every frame once the sample buffer has metadata) reads it from
 * the pixel buffer with no check that it is there -- CFDictionaryGetValue(NULL, ...): mediaserverd
 * died of SIGSEGV -- and adds its own keys to it. The keys are CoreMedia's; the values come from the
 * frame's header and our ISP's levels, in Apple's units where they are known (the exposure in seconds,
 * gains with 256 for 1x); lux and SNR are rough.
 */
enum {
	MD_PORT, MD_PTS, MD_EXPOSURE, MD_AGC, MD_ISP_DGAIN, MD_SENSOR_DGAIN, MD_ISO_BASE, MD_FRAME_RATE, MD_LUX, MD_SNR,
	MD_AF_STATUS, MD_FOCUSING, MD_AE_STABLE, MD_AE_LOCKED, MD_AWB_STABLE, MD_AWB_LOCKED, MD_AF_LOCKED, MD_ZOOM,
	MD_CURRENT_FOCUS, MD_FOCUS_CMDID, MD_AF_STABLE, MD_FOCUS_PEAKS, MD_KEYS
};
static const char *const md_names[MD_KEYS] = {
	"kFigCaptureStreamMetadata_PortType", "kFigCaptureSampleBufferAttachmentKey_OriginalPresentationTimeStamp",
	"kFigCaptureStreamMetadata_ExposureTime", "kFigCaptureStreamMetadata_AGC", "kFigCaptureStreamMetadata_ispDGain",
	"kFigCaptureStreamMetadata_sensorDGain", "kFigCaptureStreamMetadata_ISOBase", "kFigCaptureStreamMetadata_CurrentFrameRate",
	"kFigCaptureStreamMetadata_LuxLevel", "kFigCaptureStreamMetadata_NormalizedSNR", "kFigCaptureStreamMetadata_AFStatus",
	"kFigCaptureStreamMetadata_FocusingMethod", "kFigCaptureStreamMetadata_AEStable", "kFigCaptureStreamMetadata_AELocked",
	"kFigCaptureStreamMetadata_AWBStable", "kFigCaptureStreamMetadata_AWBLocked", "kFigCaptureStreamMetadata_AFLocked",
	"kFigCaptureStreamMetadata_ZoomFactor", "kFigCaptureStreamMetadata_CurrentFocusPosition",
	"kFigCaptureStreamMetadata_FocusNowCommandID", "kFigCaptureStreamMetadata_AFStable",
	"kFigCaptureStreamMetadata_FocusPeakSumArray",
};
static CFStringRef md_key[MD_KEYS];
static CFStringRef md_attachment;       /* kFigCaptureSampleBufferAttachmentKey_MetadataDictionary */
/* CMCapture latches only a positive int32 command id; this bit pattern is not one. */
#define FOCUS_CMDID_IDLE (-559038737)
static CFArrayRef md_focus_peaks;       /* the sixteen zero focus peak sums every frame carries */

static bool
find_functions(void)
{
	CFStringRef *port;

	derived_create = dlsym(RTLD_DEFAULT, "CMDerivedObjectCreate");
	derived_storage = dlsym(RTLD_DEFAULT, "CMBaseObjectGetDerivedStorage");
	device_class_id = dlsym(RTLD_DEFAULT, "FigCaptureDeviceGetClassID");
	stream_class_id = dlsym(RTLD_DEFAULT, "FigCaptureStreamGetClassID");
	port = dlsym(RTLD_DEFAULT, "kFigCapturePortType_BackFacingCamera");
	port_back = port != NULL ? *port : NULL;
	port = dlsym(RTLD_DEFAULT, "kFigCapturePortType_FrontFacingCamera");
	port_front = port != NULL ? *port : NULL;
	port = dlsym(RTLD_DEFAULT, "kFigCaptureSampleBufferAttachmentKey_MetadataDictionary");
	md_attachment = port != NULL ? *port : NULL;
	for (int i = 0; i < MD_KEYS; i++) {
		port = dlsym(RTLD_DEFAULT, md_names[i]);
		md_key[i] = port != NULL ? *port : NULL;
		if (md_key[i] == NULL) {
			say("%s is not there: the frames' metadata go without it", md_names[i]);
		}
	}
	/*
	 * The autofocus sample buffer processor skips its FocusNow command confirmation when
	 * FocusPeakSumArray is absent; the reference-frame choice reads it too.  This HAL has no
	 * ISP focus statistics to fill it with, so use zeros, as the upstream camera HAL does.
	 */
	if (md_focus_peaks == NULL && md_key[MD_FOCUS_PEAKS] != NULL) {
		int64_t zero = 0;
		CFNumberRef z = CFNumberCreate(NULL, kCFNumberSInt64Type, &zero);

		if (z != NULL) {
			const void *peaks[16];

			for (size_t k = 0; k < sizeof(peaks) / sizeof(peaks[0]); k++) {
				peaks[k] = z;
			}
			md_focus_peaks = CFArrayCreate(NULL, peaks, (CFIndex)(sizeof(peaks) / sizeof(peaks[0])),
			    &kCFTypeArrayCallBacks);
			CFRelease(z);
		}
	}
	if (md_attachment == NULL || md_key[MD_PORT] == NULL) {
		say("kFigCaptureSampleBufferAttachmentKey_MetadataDictionary or the port's key is not there: frames without "
		    "metadata, and the shutter will wait for ever");
		md_attachment = NULL;
	}
	if (derived_create == NULL || derived_storage == NULL || device_class_id == NULL || stream_class_id == NULL || port_back == NULL ||
	    port_front == NULL) {
		say("CoreMedia's or CMCapture's functions are not there: no camera");
		return false;
	}
	return true;
}

/* ---- what is asked and not answered: said once per name ------------------------------------------- */

static CFMutableSetRef said_names;
static pthread_mutex_t said_lock = PTHREAD_MUTEX_INITIALIZER;

static void
say_value(const char *what, CFStringRef key, CFTypeRef value)
{
	char name[160] = "?", text[300] = "";

	CFStringGetCString(key, name, sizeof(name), kCFStringEncodingUTF8);
	if (value != NULL) {
		CFStringRef d = CFCopyDescription(value);

		CFStringGetCString(d, text, sizeof(text), kCFStringEncodingUTF8);
		CFRelease(d);
		for (char *c = text; *c; c++) {
			*c = *c == '\n' ? ' ' : *c;
		}
	}
	say("%s %s%s%s", what, name, value ? " = " : "", text);
}

static void
say_once(const char *what, CFStringRef key, CFTypeRef value)
{
	CFStringRef tag = CFStringCreateWithFormat(NULL, NULL, CFSTR("%s %@"), what, key);

	pthread_mutex_lock(&said_lock);
	if (said_names == NULL) {
		said_names = CFSetCreateMutable(NULL, 0, &kCFTypeSetCallBacks);
	}
	bool first = !CFSetContainsValue(said_names, tag);

	CFSetAddValue(said_names, tag);
	pthread_mutex_unlock(&said_lock);
	CFRelease(tag);
	if (first) {
		say_value(what, key, value);
	}
}

/* ---- numbers and dictionaries ---------------------------------------------------------------------- */

static CFNumberRef
number_i(int64_t v)
{
	return CFNumberCreate(NULL, kCFNumberSInt64Type, &v);
}

static CFNumberRef
number_i32(int32_t v)
{
	return CFNumberCreate(NULL, kCFNumberSInt32Type, &v);
}

static CFNumberRef
number_f(double v)
{
	return CFNumberCreate(NULL, kCFNumberDoubleType, &v);
}

static void
put(CFMutableDictionaryRef d, const char *key, CFTypeRef value)
{
	CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);

	CFDictionarySetValue(d, k, value);
	CFRelease(k);
	CFRelease(value);
}

static CFDictionaryRef
new_dict(void)
{
	return CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
}

static bool
key_is(CFStringRef key, const char *name)
{
	char buffer[128];

	return CFStringGetCString(key, buffer, sizeof(buffer), kCFStringEncodingUTF8) && strcmp(buffer, name) == 0;
}

/* ---- what the device and the stream say they have ---------------------------------------------------- */

/*
 * The capture stack asks only for the properties an object lists in its "SupportedPropertiesDictionary"
 * ({ name: { PropertyType, ReadWriteStatus } }). Listed here: what is answered, and what is taken
 * (and, for now, mostly not acted on) without failing the graph that sets it.
 */
struct prop {
	const char *name, *type, *access;
};

static const struct prop stream_props[] = {
	{ "PortType", "String", "ReadOnly" }, { "UniqueID", "String", "ReadOnly" }, { "NonLocalizedName", "String", "ReadOnly" },
#ifdef HAKIOS_IOS27
	{ "ModuleInfo", "Collection", "ReadOnly" },             /* (cameras[].module_sensor_id) */
#endif
	{ "SupportedFormatsArray", "Collection", "ReadOnly" }, { "FocalLength", "Number", "ReadOnly" },
	{ "LensFNumber", "Number", "ReadOnly" }, { "PixelSize", "Number", "ReadOnly" },
	{ "MaxZoomFactor", "Number", "ReadOnly" }, { "SupportedColorSpaces", "Collection", "ReadOnly" },
	{ "HasAutoFocusPositionSensor", "Boolean", "ReadOnly" }, { "Clock", "Clock", "ReadOnly" },
	{ "FormatIndex", "Number", "ReadWrite" }, { "MinimumFrameRate", "Number", "ReadWrite" }, { "MaximumFrameRate", "Number", "ReadWrite" },
	{ "MaximumAllowedFrameRate", "Number", "ReadWrite" }, { "VideoOutputConfigurations", "Collection", "ReadWrite" },
	{ "VideoOutputsEnabled", "Collection", "ReadWrite" }, { "VideoOutputHandlers", "Collection", "WriteOnly" },
	{ "DeferAdditionOfAttachments", "Boolean", "ReadWrite" }, { "TorchLevel", "Number", "ReadWrite" },
	{ "HasFlash", "Boolean", "ReadOnly" }, { "HasTorch", "Boolean", "ReadOnly" },
	{ "TorchAvailable", "Boolean", "ReadOnly" }, { "TorchActive", "Boolean", "ReadOnly" },
	{ "TorchBeamWidth", "Number", "ReadWrite" },
	{ "HighCurrentTorchEnabled", "Boolean", "ReadWrite" }, { "ColorSpace", "Number", "ReadWrite" }, { "ZoomFactor", "Number", "ReadWrite" },
	{ "ExposureBias", "Number", "ReadWrite" }, { "DeviceOrientation", "Number", "ReadWrite" }, { "FlashMode", "Number", "ReadWrite" },
	{ "StillImageCaptureNow", "Collection", "WriteOnly" }, { "LockAENow", "Boolean", "WriteOnly" }, { "UnlockAENow", "Boolean", "WriteOnly" },
	{ "LockAWBNow", "Boolean", "WriteOnly" }, { "UnlockAWBNow", "Boolean", "WriteOnly" }, { "MaxIntegrationTime", "Number", "ReadWrite" },
	{ "AEMaxGain", "Number", "ReadWrite" }, { "AEMinGain", "Number", "ReadWrite" }, { "FaceDetectionEnabled", "Boolean", "ReadWrite" },
	{ "VideoRecordingInProgress", "Boolean", "ReadWrite" }, { "MemoryPoolID", "Number", "ReadWrite" },
	{ "ChromaNoiseReductionEnabled", "Boolean", "ReadWrite" }, { "TemporalNoiseReductionEnabled", "Boolean", "ReadWrite" },
	{ "MultipleOutputSupportEnabled", "Boolean", "ReadWrite" }, { "VideoOutputsColorInfo", "Collection", "ReadWrite" },
	{ "RegionOfInterestForCameraControls", "Collection", "ReadWrite" }, { "AEMeteringMode", "Number", "ReadWrite" },
	{ "MaxFrameCoalescingDuration", "Number", "ReadWrite" }, { "LimitAERange", "Boolean", "ReadWrite" },
	{ "TimeMachineSuspendNow", "Boolean", "WriteOnly" }, { "TimeMachineResumeNow", "Boolean", "WriteOnly" },
	/* focus (the lens motors; see af_frame()) */
	{ "AutoFocusNow", "Collection", "WriteOnly" }, { "ContinuousAutoFocusNow", "Collection", "WriteOnly" },
	{ "FocusNow", "Collection", "WriteOnly" }, { "PeakTrackingFocusNow", "Collection", "WriteOnly" },
	{ "LockAFNow", "Boolean", "WriteOnly" }, { "ManualFocusNow", "Collection", "WriteOnly" },
	{ "AFWindowParams", "Collection", "ReadWrite" }, { "AutoFocusMode", "Number", "ReadWrite" },
}, device_props[] = {
	{ "StreamArray", "Collection", "ReadOnly" }, { "Clock", "Clock", "ReadOnly" }, { "ClientIsActive", "Boolean", "ReadWrite" },
	{ "SupportedSynchronizedStreamsGroups", "Collection", "ReadOnly" }, { "MemoryPoolID", "Number", "ReadWrite" },
	/* (the AVCaptureDevice capability queries may look at the device, not only its stream) */
	{ "HasFlash", "Boolean", "ReadOnly" }, { "HasTorch", "Boolean", "ReadOnly" },
	{ "TorchAvailable", "Boolean", "ReadOnly" }, { "TorchActive", "Boolean", "ReadOnly" },
	{ "TorchBeamWidth", "Number", "ReadWrite" },
};

static CFDictionaryRef
supported(const struct prop *p, size_t n)
{
	CFMutableDictionaryRef all = (CFMutableDictionaryRef)new_dict();

	for (size_t i = 0; i < n; i++) {
		CFMutableDictionaryRef one = (CFMutableDictionaryRef)new_dict();

		put(one, "PropertyType", CFStringCreateWithCString(NULL, p[i].type, kCFStringEncodingUTF8));
		put(one, "ReadWriteStatus", CFStringCreateWithCString(NULL, p[i].access, kCFStringEncodingUTF8));
		put(all, p[i].name, one);
	}
	return all;
}

/*
 * A stream format as the plist's matches it (csu_resolveFormatIndexForNamedStreamFormat): the sensor's
 * size, the frame rate ("MaxFrameRate", compared exactly), SIFR ("SIFREnabled", iOS 26/27), the front-end
 * scaler's output where the plist's format is an FES one; and the crop the picture is taken from (0: all
 * of the sensor), which the scalers' and the still image's native sizes are as well.
 */
struct fmt {
	int             width, height, fps;
	bool            sifr;
	int             fes_width, fes_height, crop_width, crop_height;
};
#define FORMATS 4

/* ---- the formats ----------------------------------------------------------------------------------- */

#define PF_420F         0x34323066      /* '420f' */
#define PF_420V         0x34323076      /* '420v' */
#define PF_BGRA         0x42475241      /* 'BGRA' */

static CFDictionaryRef
output_info(int width, int height)
{
	CFMutableDictionaryRef o = (CFMutableDictionaryRef)new_dict();
	CFNumberRef pf[3] = { number_i(PF_420F), number_i(PF_420V), number_i(PF_BGRA) };
	CFArrayRef pfs = CFArrayCreate(NULL, (const void **)pf, 3, &kCFTypeArrayCallBacks);

	for (int i = 0; i < 3; i++) {
		CFRelease(pf[i]);
	}
	put(o, "SupportedPixelFormats", pfs);
	put(o, "NativeWidth", number_i(width));
	put(o, "NativeHeight", number_i(height));
	put(o, "MaxDownscaleFactor", number_f(32));
	put(o, "MaxScaleFactor", number_f(1));
	put(o, "MinScaleFactor", number_f(1.0 / 32));
	put(o, "OutputWidthAlignmentRequirement", number_i(16));
	return o;
}

static CFDictionaryRef
format(const struct fmt *spec, bool binned, double fov)
{
	CFMutableDictionaryRef f = (CFMutableDictionaryRef)new_dict(), outputs = (CFMutableDictionaryRef)new_dict();
	CMVideoFormatDescriptionRef fd = NULL;
	int sensor_width = spec->width, sensor_height = spec->height, max_fps = spec->fps;
	int crop_width = spec->crop_width ? spec->crop_width : sensor_width;
	int crop_height = spec->crop_height ? spec->crop_height : sensor_height;
	int scaler_width = spec->fes_width ? spec->fes_width : crop_width;
	int scaler_height = spec->fes_height ? spec->fes_height : crop_height;

	CMVideoFormatDescriptionCreate(NULL, PF_420F, sensor_width, sensor_height, NULL, &fd);
	if (fd != NULL) {
		put(f, "FormatDescription", fd);
	}
	put(f, "VideoMinFrameRate", number_f(2));
	put(f, "VideoMaxFrameRate", number_f(max_fps));
	put(f, "VideoIsBinned", CFRetain(binned ? kCFBooleanTrue : kCFBooleanFalse));
	put(f, "VideoBinningFactorHorizontal", number_i(binned ? 2 : 1));
	put(f, "VideoBinningFactorVertical", number_i(binned ? 2 : 1));
	put(f, "VideoFieldOfView", number_f(fov));
	put(f, "VideoMinIntegrationTime", number_i(100));
	put(f, "VideoMaxIntegrationTime", number_i(1000000 / 15));
	put(f, "VideoRawBitDepth", number_i(10));
	put(f, "VideoMaxWidth", number_i(sensor_width));
	put(f, "VideoMaxHeight", number_i(sensor_height));
	put(f, "Experimental", CFRetain(kCFBooleanFalse));
	put(f, "SensorWidth", number_i(sensor_width));
	put(f, "SensorHeight", number_i(sensor_height));
	put(f, "ISOBase", number_f(32));
	put(f, "DefaultAEMaxGain", number_f(64));

	/*
	 * The sensor crop geometry the capture-graph builder reads off this format to resolve non-zero
	 * output dimensions (confirmed by a hook: -[FigCaptureSourceVideoFormat sensorCropDimensions] /
	 * postGDCCropDimensions] return these). Everything spans the full sensor: no GDC crop.
	 */
	put(f, "SensorCropWidth", number_i(crop_width));
	put(f, "SensorCropHeight", number_i(crop_height));
	put(f, "PreGDCSensorCropWidth", number_i(crop_width));
	put(f, "PreGDCSensorCropHeight", number_i(crop_height));
	put(f, "PostGDCCropWidth", number_i(crop_width));
	put(f, "PostGDCCropHeight", number_i(crop_height));
	put(f, "GeometricDistortionCorrectedNativeWidth", number_i(crop_width));
	put(f, "GeometricDistortionCorrectedNativeHeight", number_i(crop_height));
	/* (iOS 26/27: what the plist's format is matched on besides the sizes and the frame rate) */
	if (spec->sifr) {
		put(f, "SIFREnabled", CFRetain(kCFBooleanTrue));
	}
	if (spec->fes_width) {
		put(f, "FrontEndScalerOutputWidth", number_i(spec->fes_width));
		put(f, "FrontEndScalerOutputHeight", number_i(spec->fes_height));
	}

	put(outputs, "PrimaryScaler", output_info(scaler_width, scaler_height));
	put(outputs, "SecondaryScaler", output_info(scaler_width, scaler_height));
	put(outputs, "StillImage", output_info(crop_width, crop_height));
	put(f, "SupportedOutputs", outputs);
	return f;
}

/* ---- the stream ------------------------------------------------------------------------------------- */

#define HELD    3               /* the moving pictures kept from the pool after they are given (see deliver) */

struct output {
	const char *    name;
	CFDictionaryRef config;                 /* from VideoOutputConfigurations */
	bool            enabled;
	void *          handler;                /* a block: ^(CVPixelBufferRef, CMTime) */
	bool            said_shape;
	uint64_t        delivered, refused;
	uint32_t        told_width, told_height;        /* (the last picture's whose geometry was said) */
	CVPixelBufferRef held[HELD];            /* the pictures given last, kept from the pool (see deliver) */
	unsigned        held_next;
	bool            said_pool;
	bool            said_lock;
};

static void let_go(struct output *out);

#define OUTPUTS 3
static const char *const output_names[OUTPUTS] = { "PrimaryScaler", "SecondaryScaler", "StillImage" };

#ifdef HAKIOS_IOS27
#define MAX_ZOOM        40              /* (12-03: the telephoto from 10, its middle quarter at 40 = "20x"; inject_camera_app.c) */
#else
#define MAX_ZOOM        16              /* (the most the iPhone X's wide camera zooms digitally) */
#endif
#define FRONT_MAX_ZOOM  2.0f            /* (12-31: the front camera's digital zoom, 1x..2x) */

#ifdef HAKIOS_IOS27
/*
 * (2026-12-01) The iPhone 11's back camera is the Dual Wide: the Camera app's zoom counts from the ultra wide, so its
 * "1x" -- the wide's whole frame -- reaches this stream as ZoomFactor 2.0 (always "stream: zoom 2.00x" at the
 * start; the app opened at 2x). The back sensor here is the wide, so 2.0 is its whole frame: the crop is
 * ZoomFactor / 2 (no less than 1; below 2 -- the ultra wide's range -- the whole frame too). The metadata still says
 * the ZoomFactor asked for was applied, or the graph would crop the rest itself.
 */
#define BACK_BASE_ZOOM  2.0f
/*
 * Preliminary zoom data (12-31): these ratios come from the modules' reported focal lengths and
 * still need calibration against real captures (the ultra-wide crop point, the wide/tele switch
 * and the front 1x/2x framing).  Do not treat them as measured calibration values yet.
 */
/*
 * (12-03) The ultra wide behind the same back camera: the zoom counts in the ultra wide's units already (Dual Wide), so
 * a ZoomFactor below the wide's whole frame (2.0) is the ultra wide's sensor (the kernel's 3), cropped to what was asked.
 * HyperOS's numbers (dumpsys media.camera): wide 9.994 mm sensor / 6.62 mm lens = 1.510, ultra 5.014 / 2.57 = 1.951 --
 * the ultra wide sees 1.292x wider (both streamed 4096 x 2304 over the sensor's whole width). So the ultra's crop is
 * ZoomFactor * 1.292 / 2 (no less than 1: below ZoomFactor 1.55 its whole frame, ~17.7 mm). One sensor streams at a time:
 * a change of sensor is a pause of the preview (~0.9 s to the ultra, ~1.7 s back to the wide). Hysteresis: to the ultra
 * below 1.97, back to the wide at 2.0 and above (the app's "1x" button is exactly 2.0).
 */
#define SENSOR_ULTRA    3
#define ULTRA_TO_WIDE   1.292f
#define ULTRA_BELOW     1.97f
/*
 * (12-03) ... and the telephoto above: HyperOS's tele 6.554 mm sensor / 21.77 mm lens = 0.301, the wide 1.510: 5.016x the
 * wide, its whole frame at ZoomFactor 2 x 5.016 = 10.03 (the app's "5x" button, zoom points [1 2 10] -> [0.5 1 5]: see
 * inject_camera_app.c). To the tele at 10 and above, back to the wide below 9.5.
 */
#define WIDE_TO_TELE    5.016f
#define TELE_FROM       10.0f
#define TELE_BELOW      9.5f
#else
#define BACK_BASE_ZOOM  1.0f
#endif

/*
 * The device's cameras, a stream each, as the iPhone X's are in CMCapture's D22/AVCaptureSession.plist
 * (its devices' uniqueIDs, and the stream formats its formats and presets are matched to by sensor size
 * and frame rate). Which of the phone's sensors is the back camera and which the front one is the
 * board's (camera { } darwin-sensor and darwin-front), and so is whether a sensor's pictures are upside down:
 * the kernel says it in every frame's header. It gives one sensor's frames at a time; a stream's frames
 * start with its own sensor's (see worker()).
 */

static const struct camera {
	bool            front;          /* the front camera (else the back one) */
	const char      *name, *unique_id;
	double          focal_length, f_number, pixel_size, fov;
	struct fmt      formats[FORMATS];       /* those there are (width 0 after the last) */
	/*
	 * The camera module's sensor, as ModuleInfo's "sensorID" (0: not answered). cameracaptured looks it up
	 * in CMCapture.framework/<the identity's model>/CameraSetup.plist (TuningParameters, "0x0503") for the
	 * camera's tuning and its camera information. Without it the camera had no information at all: no
	 * BaseZoomFactor, read as 0, which the preview stitcher divides by, so the preview's crop was NaN, the
	 * Preview Scaler's picture 16x16 and every transfer -21774 (a dark preview).
	 */
	uint32_t        module_sensor_id;
} cameras[2] = {
#ifdef HAKIOS_IOS27
	/*
	 * Darwin 26/27: the identity is an iPhone 11 (iPhone12,1), so the formats are N104's, from
	 * CMCapture.framework/N104/AVCaptureSession.plist: "Photo", "Video-FullSensor-FES-30" (1080p and 720p at
	 * 30 and the High preset), "Video-60" (back 4K) and "Video-FES-60" (back 1080p/720p 60); the front is
	 * "Video-30" (UHD). None of D22's would match.
	 */
	/*
	 * (12-11, owner: the photo in Photos was cut to ~2/3 of the preview) the Camera app's session runs format 1 (the
	 * 30 fps FES one), whose crop -- the StillImage output's native size -- was 16:9 (back 4224x2376, front 4032x2268): a
	 * 10 MP 4224x2376 photo, the middle 75% of the 4:3 preview's width. The sensors stream 4:3 since 12-03 (kernel cam6+),
	 * so format 1's crop is 4:3 now as format 0's: the iPhone 11's 12 MP 4032x3024 photo, all of what the preview shows.
	 */
	{ false, "Back Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:0", 4.25, 1.8, 1.4, 68.0,
	  { { 4224, 3168, 60, true, 0, 0, 4032, 3024 }, { 4224, 3168, 30, true, 2304, 1728, 4032, 3024 },
	    { 4224, 2384, 60, true, 0, 0, 4224, 2376 },
	    { 4224, 2384, 60, true, 2304, 1296, 0, 0 } }, 0x0503 },       /* N104's Photo, FES-30, Video-60 and Video-FES-60 */
	{ true, "Front Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:1", 2.71, 2.2, 1.0, 70.0,
	  { { 4032, 3024, 30, true, 0, 0, 4032, 3024 }, { 4032, 3024, 30, true, 2112, 1584, 4032, 3024 },
	    { 4032, 2272, 30, true, 0, 0, 4032, 2268 } }, 0x0514 },
#else
	{ false, "Back Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:0", 4.0, 1.8, 1.22, 65.0,
	  { { 4032, 3024, 30 }, { 4224, 2376, 60 } } },        /* "Photo", "Video-60" */
	{ true, "Front Camera", "com.apple.avfoundation.avcapturedevice.built-in_video:1", 2.87, 2.2, 1.0, 70.0,
	  { { 3088, 2320, 30 }, { 3840, 2160, 30 } } },        /* "Photo", "Video-30" */
#endif
};

struct stream;

/* the kernel's sensor whose frames a camera shows: the board's; a phone with no front camera gives the back one's */
static uint32_t
sensor_of(const struct camera *camera, const struct hakios_camera_frame *head)
{
	return camera->front && head->darwin_front != HAKIOS_CAMERA_NONE ? head->darwin_front : head->darwin_back;
}

struct stream {
	CFArrayRef      formats;
	CFDictionaryRef supported;
	CFDictionaryRef colour_info;    /* from VideoOutputsColorInfo */
	CFDictionaryRef metadata;       /* the last frame's (frame_metadata()), for a buffer that has none of its own */
	pthread_mutex_t metadata_lock;  /* (not `lock': AddAttachmentsToSampleBuffer may come while a frame is given out) */
	unsigned        stills_wanted;  /* photographs asked for by StillImageCaptureNow, not yet given */
	int             format_index;
	double          min_fps, max_fps;
	float           zoom;           /* ZoomFactor: the picture is the middle 1/zoom of the sensor each way */
	int32_t         exposure_bias_raw; /* (ExposureBias: Q8.8 EV, 256 = 0 EV; see isp_ae) */
	float           exposure_bias;  /* (EV, clamped to HyperOS AEC_EVConfig's -4..+4) */
	bool            ae_locked;      /* (LockAENow, until UnlockAENow) */
	bool            awb_locked;     /* (LockAWBNow, until UnlockAWBNow) */
	bool            awb_locked_by_video; /* (AWB lock applied automatically for a video clip) */
	bool            video_recording; /* (VideoRecordingInProgress) */
	int32_t         ae_max_gain;    /* (AEMaxGain, in the frames' 1/256 gain units; 0: not set) */
	bool            chroma_nr;      /* (ChromaNoiseReductionEnabled) */
	bool            temporal_nr;    /* (TemporalNoiseReductionEnabled) */
	bool            meter_center;   /* AEMeteringMode Face/Center/Spot */
	const struct camera *camera;
	CFStringRef     port;
	bool            af_now;         /* a focus asked for (AutoFocusNow and the like): a search at the next frame */
	bool            af_locked;      /* LockAFNow: no search but one asked for */
	uint64_t        af_locked_at;   /* FocusNow LockTimeout: when the lock began (mach time) */
	unsigned        af_lock_timeout_ms; /* FocusNow LockTimeout in ms; 0: no timeout */
	float           af_window[4];   /* AFWindowParams: where to focus, as fractions of the frame (x0, y0, x1, y1) */
	int64_t         focus_cmdid;    /* FocusNow CommandID the next frame metadata answers */
	struct output   out[OUTPUTS];
	pthread_mutex_t lock;
	pthread_t       worker;
	/* (running and worker_started change only under run_lock, in the starts and stops: see stream_begin()) */
	bool            running;        /* the worker is to go on: false asks it to end */
	bool            worker_started; /* there is a worker to be joined */
	bool            worker_done;    /* the worker has ended, by itself or asked to: set by the worker alone, as it ends */
	volatile bool   graph_running;  /* the capture graph has started this stream: frames may be given out */
	int             torch;
	int             flash;          /* /dev/hakios-flash: the still photograph's photo-flash channel */
	float           torch_level;    /* the last TorchLevel asked for (0: off; TorchActive) */
	bool            flash_on;       /* the LED is on for a photograph asked for by StillImageCaptureNow */
	unsigned        flash_wait;     /* frames left before that frame is taken (the exposure after the LED came on) */
	uint8_t         flash_mode;     /* FlashMode: 0 off, 1 on, 2 auto */
	uint64_t        frames, stills_given;
	uint32_t        alt;            /* (iOS 27, the back camera) the other back sensor the zoom wants: 0 the wide, 3 ultra, 4 tele */
	uint64_t        alt_asked;      /* (mach time) when it was asked for: no frame of it in 5 s -> the wide again */
	uint64_t        alt_ultra_since; /* (mach time) the zoom first wanted the ultra wide: debounces the app's startup 1.0 */
	uint64_t        first_frame_at; /* (mach time) first frame of this graph start */
	bool            alt_ultra_settled; /* the app's opening zoom sequence has had time to finish */
};

/*
 * (12-03 all118: the ultra wide asked for, powered and streaming, but no frame of it came -- the preview black, and black at
 * every open after, the app keeping its zoom) A back sensor other than the wide is given up for the rest of the process
 * after a try that brought no frame in 5 s: the wide's frames again, whatever the zoom. A bit per kernel sensor number.
 */
static uint32_t alt_failed;

#ifdef HAKIOS_IOS27
/* the back sensor for a zoom, from the one streaming now (hysteresis both ways); 0 = the wide */
static uint32_t
alt_for_zoom(uint32_t now, float zoom)
{
	uint32_t want = 0;

	if (now == SENSOR_ULTRA ? zoom < BACK_BASE_ZOOM : zoom < ULTRA_BELOW) {
		want = SENSOR_ULTRA;
	} else if (now == SENSOR_TELE ? zoom >= TELE_BELOW : zoom >= TELE_FROM) {
		want = SENSOR_TELE;
	}
	return alt_failed & (1u << want) ? 0 : want;
}

static const char *
alt_name(uint32_t alt)
{
	return alt == SENSOR_ULTRA ? "ultra wide" : alt == SENSOR_TELE ? "telephoto" : "wide";
}
#endif

/*
 * How much more exposure a lens needs than the wide for the same light.  The rear sensors differ
 * in pixel sensitivity and readout: at the same office light the wide settles near 80 ms of
 * equivalent exposure (lines x gain), the ultra wide near 238 ms and the telephoto near 189 ms.
 * Carrying a wide frame's raw exposure to the ultra wide left it three times too dark, and the
 * reverse left the wide three times too bright, so convert with these ratios before seeding.
 * A lens without a measured ratio uses the previous lens's exposure unchanged.
 */
static double
ae_sensor_sensitivity(uint32_t sensor)
{
	switch (sensor) {
	case SENSOR_ULTRA:
		return 3.0;
	case SENSOR_TELE:
		return 2.4;
	default:
		return 1.0;
	}
}


/* (12-03) the sensor a stream shows now: the camera's, or the ultra wide for a back camera zoomed out past the wide's frame */
static uint32_t
stream_sensor(const struct stream *s, const struct hakios_camera_frame *head)
{
#ifdef HAKIOS_IOS27
	if (!s->camera->front && s->alt != 0 && !(alt_failed & (1u << s->alt))) {
		return s->alt;
	}
#endif
	return sensor_of(s->camera, head);
}

static struct stream *
stream_of(CMBaseObjectRef o)
{
	return derived_storage(o);
}

static int
output_index(CFStringRef name)
{
	for (int i = 0; i < OUTPUTS; i++) {
		if (key_is(name, output_names[i])) {
			return i;
		}
	}
	return -1;
}

static OSStatus
stream_copy_property(CMBaseObjectRef o, CFStringRef key, CFAllocatorRef allocator, void *out)
{
	struct stream *s = stream_of(o);
	CFTypeRef value = NULL;

	(void)allocator;
	if (key_is(key, "PortType")) {
		value = CFRetain(s->port);
	} else if (key_is(key, "ModuleInfo") && s->camera->module_sensor_id != 0) {
		CFMutableDictionaryRef info = (CFMutableDictionaryRef)new_dict();

		put(info, "sensorID", number_i(s->camera->module_sensor_id));
		/*
		 * With a sensor known, the motion processing (FigMotionProcessingUtilities) asks the module's lens,
		 * focus actuator and stabilisation integrator as well, and fails the stream's start without them
		 * ("lensIDcf && actuatorIDcf && integratorIDcf", -12783: the session never ran). The back
		 * camera and the front OV50M both have an actuator now: the front's PD9302AB is driven by the
		 * kernel (camera_sm8850.c), so both report actuator 1.
		 */
		put(info, "ModuleLensID", number_i(1));
		put(info, "ModuleActuatorID", number_i(1));
		put(info, "ModuleIntegratorID", number_i(1));
		value = info;
	} else if (key_is(key, "UniqueID") || key_is(key, "ModelID")) {
		value = CFStringCreateWithCString(NULL, s->camera->unique_id, kCFStringEncodingUTF8);
	} else if (key_is(key, "NonLocalizedName") || key_is(key, "LocalizedName")) {
		value = CFStringCreateWithCString(NULL, s->camera->name, kCFStringEncodingUTF8);
	} else if (key_is(key, "Manufacturer")) {
		value = CFRetain(CFSTR("Apple Inc."));
	} else if (key_is(key, "SupportedFormatsArray")) {
		value = CFRetain(s->formats);
	} else if (key_is(key, "FormatIndex")) {
		value = number_i(s->format_index);
	} else if (key_is(key, "MinimumFrameRate")) {
		value = number_f(s->min_fps);
	} else if (key_is(key, "MaximumFrameRate")) {
		value = number_f(s->max_fps);
	} else if (key_is(key, "Clock")) {
		value = CFRetain(CMClockGetHostTimeClock());
	} else if (key_is(key, "TorchLevel") || key_is(key, "ExposureBias")) {
		value = number_f(0);
	} else if (key_is(key, "HasFlash") || key_is(key, "HasTorch") || key_is(key, "TorchAvailable")) {
		/* (the flash is on the back camera; the front has none, as on the phones this models) */
		value = CFRetain(!s->camera->front ? kCFBooleanTrue : kCFBooleanFalse);
	} else if (key_is(key, "TorchActive")) {
		value = CFRetain(!s->camera->front && s->torch_level > 0.0f ? kCFBooleanTrue : kCFBooleanFalse);
	} else if (key_is(key, "TorchBeamWidth")) {
		value = number_f(0);
	} else if (key_is(key, "VideoOutputConfigurations") || key_is(key, "VideoOutputsEnabled")) {
		/*
		 * ReadWrite, but the capture-graph builder READS these back while it builds the graph
		 * (BWMultiStreamCameraSourceNode's _updateOutputsStorage does a getProperty: for
		 * VideoOutputConfigurations, not IfSupported:), and a failed read tears the graph down. Return
		 * what each output holds now.
		 */
		bool configs = key_is(key, "VideoOutputConfigurations");
		CFMutableDictionaryRef d = (CFMutableDictionaryRef)new_dict();

		pthread_mutex_lock(&s->lock);
		for (int i = 0; i < OUTPUTS; i++) {
			CFStringRef name = CFStringCreateWithCString(NULL, output_names[i], kCFStringEncodingUTF8);

			if (configs) {
				if (s->out[i].config != NULL) {
					CFDictionarySetValue(d, name, s->out[i].config);
				}
			} else {
				CFDictionarySetValue(d, name, s->out[i].enabled ? kCFBooleanTrue : kCFBooleanFalse);
			}
			CFRelease(name);
		}
		pthread_mutex_unlock(&s->lock);
		value = d;
	} else if (key_is(key, "VideoOutputsColorInfo")) {
		/*
		 * ReadWrite, and the capture graph READS it before it starts the session:
		 * -[BWMultiStreamCameraSourceNode _verifyColorSpacePropertiesForAllOutputs] does a
		 * getProperty:error: for it, and an error there fails the session's transition to running
		 * and tears the whole graph down again. For each output whose colour space the node has set
		 * (0 is "unset"; 1 is sRGB, Rec. 709 primaries and transfer with the 601 matrix), the
		 * pixel buffer attachments of that colour space must equal this property's entry for the
		 * output, key for key. On iOS 26/27 the still image output always has one (sRGB, the iPhone
		 * 11's 12 MP format uses packed 10-bit stills), and with no entry for it every start of the
		 * session failed there (BWMultiStreamCameraSourceNode.m:15630, err -12780: some 160 tries a
		 * run, the preview black, no photograph): H10ISP gives an entry for every output, as here --
		 * the attachments this stream's buffers carry (see deliver()), its only colour space.
		 */
		CFMutableDictionaryRef all = (CFMutableDictionaryRef)new_dict();
		const void *keys[] = { kCVImageBufferColorPrimariesKey, kCVImageBufferYCbCrMatrixKey, kCVImageBufferTransferFunctionKey };
		const void *values[] = { kCVImageBufferColorPrimaries_ITU_R_709_2, kCVImageBufferYCbCrMatrix_ITU_R_601_4,
					 kCVImageBufferTransferFunction_ITU_R_709_2 };
		CFDictionaryRef one = CFDictionaryCreate(NULL, keys, values, 3, &kCFTypeDictionaryKeyCallBacks,
		    &kCFTypeDictionaryValueCallBacks);

		for (int i = 0; i < OUTPUTS; i++) {
			put(all, output_names[i], CFRetain(one));
		}
		put(all, "IntermediateTap", CFRetain(one));
		CFRelease(one);
		value = all;
	} else if (key_is(key, "SupportedPropertiesDictionary")) {
		value = CFRetain(s->supported);
	} else if (key_is(key, "FocalLength")) {
		value = number_f(s->camera->focal_length);     /* (the iPhone X's cameras', in millimetres) */
	} else if (key_is(key, "LensFNumber")) {
		value = number_f(s->camera->f_number);
	} else if (key_is(key, "PixelSize")) {
		/*
		 * The capture-graph builder REQUIRES this of the stream: -[BWFigVideoCaptureStream
		 * initWithCaptureStream:...] does a getProperty: (not IfSupported:) for it, and without it the
		 * init fails, so FigVideoCaptureSourcesActivateAndCreateDevices errors and the graph is never
		 * built. The sensor's pixel pitch in micrometres (the iPhone X cameras'); any value in
		 * (0, 100) is accepted.
		 */
		value = number_f(s->camera->pixel_size);
	} else if (key_is(key, "MaxZoomFactor")) {
		value = number_f(s->camera->front ? FRONT_MAX_ZOOM : MAX_ZOOM);
	} else if (key_is(key, "ZoomFactor")) {
		value = number_f(s->zoom);
	} else if (key_is(key, "SupportedColorSpaces")) {
		CFNumberRef srgb = number_i(0);

		value = CFArrayCreate(NULL, (const void **)&srgb, 1, &kCFTypeArrayCallBacks);
		CFRelease(srgb);
	} else if (key_is(key, "ColorSpace") || key_is(key, "DeviceOrientation") || key_is(key, "FlashMode")) {
		value = number_i(0);
	} else if (key_is(key, "HasAutoFocusPositionSensor") || key_is(key, "HighCurrentTorchEnabled") ||
	    key_is(key, "DeferAdditionOfAttachments")) {
		value = CFRetain(kCFBooleanFalse);
	} else if (key_is(key, "AEMaxGain")) {
		/*
		 * Listed in the supported properties, so asked for with IfSupported: at the stream's start, where an
		 * error is a failure (iOS 26/27). The format's own limits: 64x the most gain, 1x the least, the
		 * longest exposure a fifteenth of a second, and the frame rate the format's.
		 */
		value = number_f(64);
	} else if (key_is(key, "AEMinGain")) {
		value = number_f(1);
	} else if (key_is(key, "MaxIntegrationTime")) {
		value = number_i(1000000 / 15);
	} else if (key_is(key, "MaximumAllowedFrameRate")) {
		value = number_f(s->max_fps);
	} else {
		say_once("stream: no answer for", key, NULL);
		return ERR_NOT_AVAILABLE;
	}
	*(CFTypeRef *)out = value;
	return 0;
}

static void torch_set(struct stream *s, CFTypeRef value);
static void torch_level_set(struct stream *s, float level);
static void flash_level_set(struct stream *s, float level);

static double
dict_number(CFDictionaryRef d, const char *name, double otherwise)
{
	CFStringRef k = CFStringCreateWithCString(NULL, name, kCFStringEncodingUTF8);
	CFTypeRef v = CFDictionaryGetValue(d, k);
	double n = otherwise;

	CFRelease(k);
	if (v != NULL && CFGetTypeID(v) == CFNumberGetTypeID()) {
		CFNumberGetValue(v, kCFNumberDoubleType, &n);
	}
	return n;
}

/* AFWindowParams: the first window, as fractions of the frame; none (or not one) is the middle */
static void
af_window(struct stream *s, CFTypeRef value)
{
	CFDictionaryRef w = NULL;
	double x0, y0, width, height;

	if (value != NULL && CFGetTypeID(value) == CFArrayGetTypeID() && CFArrayGetCount(value) > 0) {
		w = CFArrayGetValueAtIndex(value, 0);
	}
	if (w == NULL || CFGetTypeID(w) != CFDictionaryGetTypeID() || !((width = dict_number(w, "width", 0)) > 0) ||
	    !((height = dict_number(w, "height", 0)) > 0)) {
		s->af_window[0] = s->af_window[1] = 0.3f;
		s->af_window[2] = s->af_window[3] = 0.7f;
		say("focus: window middle (no window) 0.300 0.300 0.700 0.700");
		return;
	}
	x0 = dict_number(w, "hStart", 0);
	y0 = dict_number(w, "vStart", 0);
	say("focus: window raw hStart %.0f vStart %.0f width %.0f height %.0f", x0, y0, width, height);
	x0 /= 1000;
	y0 /= 1000;
	/* (at most the whole frame: isp_sharpness() takes fractions of it, and a NaN start is its left or top) */
	width = width > 1000 ? 1 : width / 1000;
	height = height > 1000 ? 1 : height / 1000;
	x0 = isnan(x0) ? 0 : x0;
	y0 = isnan(y0) ? 0 : y0;
	/* (at least a tenth of the frame each way, about the middle of what was asked) */
	if (width < 0.1) {
		x0 -= (0.1 - width) / 2;
		width = 0.1;
	}
	if (height < 0.1) {
		y0 -= (0.1 - height) / 2;
		height = 0.1;
	}
	x0 = x0 < 0 ? 0 : x0 + width > 1 ? 1 - width : x0;
	y0 = y0 < 0 ? 0 : y0 + height > 1 ? 1 - height : y0;
	s->af_window[0] = (float)x0;
	s->af_window[1] = (float)y0;
	s->af_window[2] = (float)(x0 + width);
	s->af_window[3] = (float)(y0 + height);
	say("focus: window %.3f %.3f %.3f %.3f", s->af_window[0], s->af_window[1], s->af_window[2], s->af_window[3]);
}

/*
 * (2026-12-30) FocusNow's value is a dictionary, e.g. { CommandID = 1; FocusSpeed = 9;
 * LockAfterFocus = 1; LockTimeout = 5000; ... }.  Camera.app sends LockAFNow, the window and then
 * this command for a tap; LockAfterFocus asks that this one focus be followed by a lock until the
 * next focus request or LockTimeout (Camera.app sends 5000 ms).  Treating the command as always
 * "unlocked" made a tap followed by 1-3 s of automatic refocusing after every later scene
 * change, which is not what the app asked for; keeping the lock forever instead stopped later
 * taps from starting a new focus.  So the lock expires at LockTimeout and automatic focus resumes.
 */
static bool
focus_locks_after(CFTypeRef value)
{
	CFTypeRef lock;

	if (value == NULL || CFGetTypeID(value) != CFDictionaryGetTypeID()) {
		return false;
	}
	lock = CFDictionaryGetValue(value, CFSTR("LockAfterFocus"));
	if (lock == NULL) {
		return false;
	}
	if (CFGetTypeID(lock) == CFBooleanGetTypeID()) {
		return CFBooleanGetValue(lock);
	}
	if (CFGetTypeID(lock) == CFNumberGetTypeID()) {
		int i = 0;

		CFNumberGetValue(lock, kCFNumberIntType, &i);
		return i != 0;
	}
	return false;
}

/* LockTimeout is in milliseconds; 5000 is what Camera.app sends with LockAfterFocus=1. */
static unsigned
focus_lock_timeout(CFTypeRef value)
{
	CFTypeRef timeout;
	int ms = 5000;

	if (value == NULL || CFGetTypeID(value) != CFDictionaryGetTypeID()) {
		return 5000;
	}
	timeout = CFDictionaryGetValue(value, CFSTR("LockTimeout"));
	if (timeout != NULL && CFGetTypeID(timeout) == CFNumberGetTypeID()) {
		CFNumberGetValue(timeout, kCFNumberIntType, &ms);
	}
	if (ms < 0) {
		ms = 0;
	} else if (ms > 60000) {
		ms = 60000;
	}
	return (unsigned)ms;
}

/*
 * (2027-01-01) Camera.app's Settings > Camera > Record Video > Lock White Balance preference.  Camera.app does
 * not send LockAWBNow to this custom FigCaptureSource, so the stream reads the preference when recording starts
 * and freezes the ISP's white balance gains itself (VideoRecordingInProgress).  Explicit LockAWBNow/UnlockAWBNow
 * still works independently for other clients.
 */
static bool
camera_app_locks_wb_for_video(void)
{
	CFPropertyListRef v = CFPreferencesCopyValue(CFSTR("CAMUserPreferenceLockWhiteBalanceDuringVideoRecording"),
	    CFSTR("com.apple.camera"), CFSTR("mobile"), kCFPreferencesAnyHost);
	bool on = v != NULL && CFGetTypeID(v) == CFBooleanGetTypeID() && CFBooleanGetValue(v);

	if (v != NULL) {
		CFRelease(v);
	}
	return on;
}

static OSStatus
stream_set_property(CMBaseObjectRef o, CFStringRef key, CFTypeRef value)
{
	struct stream *s = stream_of(o);

	if (key_is(key, "FormatIndex")) {
		int64_t i = 0;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberSInt64Type, &i);
		}
		if (i < 0 || i >= CFArrayGetCount(s->formats)) {
			return ERR_PARAM;
		}
		s->format_index = (int)i;
		say("stream: the %s's format %lld", s->camera->name, (long long)i);
		return 0;
	}
	if (key_is(key, "ZoomFactor")) {
		/*
		 * The zoom: the camera's pictures -- moving and still alike -- made of the middle of the sensor
		 * (src/camera_isp.c, crop()), as the iPhone's ISP crops for it. Digital: no more detail than
		 * that part of the sensor has.
		 */
		double zoom = 1;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberDoubleType, &zoom);
		}
		double most = s->camera->front ? FRONT_MAX_ZOOM : MAX_ZOOM;

		zoom = !(zoom >= 1) ? 1 : zoom > most ? most : zoom;        /* (NaN: 1, not a NaN crop) */
		if (fabs(zoom - s->zoom) >= 0.25 || (zoom == 1) != (s->zoom == 1)) {
			say("stream: zoom %.2fx", zoom);
		}
		s->zoom = (float)zoom;
		return 0;
	}
	if (key_is(key, "ExposureBias")) {
		/*
		 * (2027-01-01) iOS Camera app's exposure slider: the capture graph sets ExposureBias as a
		 * Q8.8 fixed-point EV (256 = 0 EV, e.g. 512 = +1 EV, 0 = -1 EV); the value was read as 0
		 * before and every set ignored, which is why manual exposure did nothing.  HyperOS's
		 * AEC_EVConfig limits its manual EV control to ev_ctrl_min -4 .. ev_ctrl_max +4.
		 */
		int32_t raw = 0;
		float ev;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberSInt32Type, &raw);
		}
		ev = ((float)raw - 256.0f) / 256.0f;
		if (ev < -4.0f) {
			ev = -4.0f;
		} else if (ev > 4.0f) {
			ev = 4.0f;
		}
		if (raw != s->exposure_bias_raw) {
			s->exposure_bias_raw = raw;
			s->exposure_bias = ev;
			say("ae: ExposureBias raw %d -> %+.3f EV", raw, ev);
		}
		return 0;
	}
	if (key_is(key, "AEMaxGain")) {
		int32_t raw = 0;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberSInt32Type, &raw);
		}
		if (raw != s->ae_max_gain) {
			s->ae_max_gain = raw;
			say("ae: AEMaxGain %d (the frames' 1/256 gain units)", raw);
		}
		return 0;
	}
	if (key_is(key, "LockAENow") || key_is(key, "UnlockAENow")) {
		bool locked = key_is(key, "LockAENow");

		if (s->ae_locked != locked) {
			s->ae_locked = locked;
			say("ae: %s", locked ? "AE locked" : "AE unlocked");
		}
		return 0;
	}
	if (key_is(key, "LockAWBNow") || key_is(key, "UnlockAWBNow")) {
		bool locked = key_is(key, "LockAWBNow");

		if (s->awb_locked != locked) {
			s->awb_locked = locked;
			if (locked) {
				s->awb_locked_by_video = false;
			}
			say("awb: %s", locked ? "AWB locked" : "AWB unlocked");
		}
		return 0;
	}
	if (key_is(key, "VideoRecordingInProgress")) {
		bool on = value != NULL && CFGetTypeID(value) == CFBooleanGetTypeID() ? CFBooleanGetValue(value) != 0 : false;

		if (s->video_recording != on) {
			s->video_recording = on;
			if (on) {
				bool want = camera_app_locks_wb_for_video();

				say("stream: video recording started (Lock White Balance preference %s)", want ? "on" : "off");
				if (want && !s->awb_locked) {
					s->awb_locked = true;
					s->awb_locked_by_video = true;
					say("awb: AWB locked for video recording");
				}
			} else {
				say("stream: video recording stopped");
				if (s->awb_locked_by_video) {
					s->awb_locked = false;
					s->awb_locked_by_video = false;
					say("awb: AWB unlocked after video recording");
				}
			}
		}
		return 0;
	}
	if (key_is(key, "ChromaNoiseReductionEnabled") || key_is(key, "TemporalNoiseReductionEnabled")) {
		bool on = value != NULL && CFGetTypeID(value) == CFBooleanGetTypeID() ? CFBooleanGetValue(value) != 0 : false;

		if (key_is(key, "ChromaNoiseReductionEnabled")) {
			s->chroma_nr = on;
		} else {
			s->temporal_nr = on;
		}
		say("ae: %s noise reduction %s", key_is(key, "ChromaNoiseReductionEnabled") ? "chroma" : "temporal",
		    on ? "on" : "off");
		return 0;
	}
	if (key_is(key, "AEMeteringMode")) {
		char text[64] = "";
		bool center = false;

		if (value != NULL && CFGetTypeID(value) == CFStringGetTypeID()) {
			CFStringGetCString(value, text, sizeof(text), kCFStringEncodingUTF8);
		} else if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			int64_t n = 0;
			CFNumberGetValue(value, kCFNumberSInt64Type, &n);
			snprintf(text, sizeof(text), "%lld", (long long)n);
		}
		center = strstr(text, "Face") != NULL || strstr(text, "Center") != NULL || strstr(text, "Spot") != NULL;
		s->meter_center = center;
		say("ae: AEMeteringMode \"%s\" (centre-weighted green %s)", text, center ? "on" : "off");
		return 0;
	}
	if (key_is(key, "MaxIntegrationTime") || key_is(key, "LimitAERange")) {
		say_once("stream: set (not used)", key, value);
		return 0;
	}
	if (key_is(key, "MinimumFrameRate") || key_is(key, "MaximumFrameRate")) {
		double fps = 0;

		if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			CFNumberGetValue(value, kCFNumberDoubleType, &fps);
		}
		if (key_is(key, "MinimumFrameRate")) {
			if (s->min_fps != fps) {
				s->min_fps = fps;
				say("stream: MinimumFrameRate %.2f", fps);
			}
		} else if (s->max_fps != fps) {
			s->max_fps = fps;
			say("stream: MaximumFrameRate %.2f", fps);
		}
		return 0;
	}
	if (key_is(key, "VideoOutputConfigurations") || key_is(key, "VideoOutputsEnabled") || key_is(key, "VideoOutputHandlers")) {
		bool configs = key_is(key, "VideoOutputConfigurations"), enabled = key_is(key, "VideoOutputsEnabled");

		say_once("stream: set", key, value);
		if (value == NULL || CFGetTypeID(value) != CFDictionaryGetTypeID()) {
			return 0;
		}
		pthread_mutex_lock(&s->lock);
		CFIndex n = CFDictionaryGetCount(value);
		const void **keys = calloc((size_t)n + 1, sizeof(void *)), **values = calloc((size_t)n + 1, sizeof(void *));

		CFDictionaryGetKeysAndValues(value, keys, values);
		for (CFIndex i = 0; i < n; i++) {
			int k = CFGetTypeID(keys[i]) == CFStringGetTypeID() ? output_index(keys[i]) : -1;
			struct output *out;

			if (k < 0) {
				say_once("stream: an output not here:", keys[i], NULL);
				continue;
			}
			out = &s->out[k];
			if (configs) {
				if (out->config != NULL) {
					CFRelease(out->config);
				}
				let_go(out);
				out->config = CFGetTypeID(values[i]) == CFDictionaryGetTypeID() ? CFRetain(values[i]) : NULL;
			} else if (enabled) {
				int64_t on = 1;

				if (CFGetTypeID(values[i]) == CFBooleanGetTypeID()) {
					on = CFBooleanGetValue(values[i]);
				} else if (CFGetTypeID(values[i]) == CFNumberGetTypeID()) {
					CFNumberGetValue(values[i], kCFNumberSInt64Type, &on);
				}
				out->enabled = on != 0;
			} else {
				CFTypeRef h = CFGetTypeID(values[i]) == CFDictionaryGetTypeID() ?
				    CFDictionaryGetValue(values[i], CFSTR("PixelBufferHandler")) : NULL;

				if (out->handler != NULL) {
					CFRelease(out->handler);
				}
				/* (the graph writes kCFNull to take its handler away: calling that ended cameracaptured, lakemonth) */
				if (h != NULL && CFGetTypeID(h) == CFNullGetTypeID()) {
					h = NULL;
				}
				out->handler = h != NULL ? (void *)CFRetain(h) : NULL;
			}
		}
		free(keys);
		free(values);
		pthread_mutex_unlock(&s->lock);
		return 0;
	}
	if (key_is(key, "FlashMode")) {
		/*
		 * Camera.app sends the still flash as a string: ForceFlashOff, ForceFlashOn, and the
		 * Auto/Off variants.  Numbers off=0, on=1, auto=2 are the older AVCaptureFlashMode values.
		 */
		char text[64] = "";
		uint8_t mode = 0;

		if (value != NULL && CFGetTypeID(value) == CFStringGetTypeID()) {
			CFStringGetCString(value, text, sizeof(text), kCFStringEncodingUTF8);
		} else if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
			int64_t n = 0;
			CFNumberGetValue(value, kCFNumberSInt64Type, &n);
			snprintf(text, sizeof(text), "%lld", (long long)n);
		}
		if (strstr(text, "Off") != NULL || strcmp(text, "0") == 0) {
			mode = 0;
		} else if (strstr(text, "Auto") != NULL || strcmp(text, "2") == 0) {
			mode = 2;
		} else if (strstr(text, "On") != NULL || strcmp(text, "1") == 0) {
			mode = 1;
		}
		pthread_mutex_lock(&s->lock);
		s->flash_mode = mode;
		pthread_mutex_unlock(&s->lock);
		say("stream: FlashMode \"%s\" (%s)", text, mode == 1 ? "on" : mode == 2 ? "auto" : "off");
		return 0;
	}
	if (key_is(key, "StillImageCaptureNow")) {
		/*
		 * The shutter: the capture graph's still image coordinator asks for a photograph by writing
		 * this, with what it wants of it (how many pictures, the flash, the settings' number by which
		 * it will know the frames again). One frame of the sensor goes to the StillImage output for
		 * each ask.  ForceFlashOn turns the flash LED on here; the worker lets two frames go by
		 * before delivering the photograph and turns the LED off just before the still render, so
		 * the exposure that becomes the photograph is taken after the LED is lit.
		 */
		bool flash;

		pthread_mutex_lock(&s->lock);
		s->stills_wanted++;
		flash = s->flash_mode == 1;
		if (flash) {
			s->flash_on = true;
			s->flash_wait = 2;
			flash_level_set(s, 1.0f);
		}
		pthread_mutex_unlock(&s->lock);
		if (flash) {
			say("stream: still flash on (FlashMode ForceFlashOn), waiting %u frames", 2u);
		}
		say_once("stream: a photograph asked for", key, value);
		return 0;
	}
	if (key_is(key, "VideoOutputsColorInfo")) {
		pthread_mutex_lock(&s->lock);
		if (s->colour_info != NULL) {
			CFRelease(s->colour_info);
		}
		s->colour_info = value != NULL && CFGetTypeID(value) == CFDictionaryGetTypeID() ? CFRetain(value) : NULL;
		pthread_mutex_unlock(&s->lock);
		return 0;
	}
	if (key_is(key, "TorchLevel")) {
		torch_set(s, value);
		return 0;
	}
	if (key_is(key, "AutoFocusNow") || key_is(key, "ContinuousAutoFocusNow") || key_is(key, "FocusNow") ||
	    key_is(key, "PeakTrackingFocusNow") || key_is(key, "LockAFNow") || key_is(key, "ManualFocusNow") ||
	    key_is(key, "AFWindowParams") || key_is(key, "AutoFocusMode")) {
		/*
		 * Camera.app's tap: AutoFocusMode "AutoFocusModeWeightedSum", AFWindowParams an array of
		 * { hStart, vStart, width, height, weight } in thousandths of the frame (the first window is
		 * the one taken here; an empty value is the middle), then AutoFocusNow (true). LockAFNow
		 * keeps the lens where it is until focus is asked for again.
		 */
		if (!key_is(key, "AFWindowParams") || (value != NULL && CFGetTypeID(value) == CFArrayGetTypeID() &&
		    CFArrayGetCount(value) > 0)) {
			say_value("stream: focus:", key, value);        /* (an empty window, the middle: often, unsaid) */
		}
		if (key_is(key, "AFWindowParams")) {
			af_window(s, value);
		} else if (key_is(key, "LockAFNow")) {
			s->af_locked = true;
			s->af_lock_timeout_ms = 0;
		} else if (key_is(key, "AutoFocusNow") || key_is(key, "ContinuousAutoFocusNow") || key_is(key, "FocusNow") ||
		    key_is(key, "PeakTrackingFocusNow")) {
			unsigned lock_ms = 0;
			CFTypeRef command = value != NULL && CFGetTypeID(value) == CFDictionaryGetTypeID() ? value : NULL;
			CFTypeRef cid = command != NULL ? CFDictionaryGetValue(command, CFSTR("CommandID")) : NULL;
			int64_t command_id = 0;

			s->focus_cmdid = cid != NULL && CFGetTypeID(cid) == CFNumberGetTypeID() &&
			    CFNumberGetValue(cid, kCFNumberSInt64Type, &command_id) ? command_id : 0;

			s->af_locked = key_is(key, "FocusNow") && focus_locks_after(value);
			if (s->af_locked) {
				lock_ms = focus_lock_timeout(value);
				s->af_locked_at = mach_absolute_time();
				s->af_lock_timeout_ms = lock_ms;
			} else {
				s->af_lock_timeout_ms = 0;
			}
			s->af_now = true;
			if (s->af_locked) {
				say("focus: this search, then locked as the app asks (LockAfterFocus, timeout %u ms)", lock_ms);
			}
		}
		return 0;
	}
	say_once("stream: set (not used)", key, value);
	return 0;
}

/* the flashlight: TorchLevel (0 to 1) as thousandths to the kernel's /dev/hakios-torch (torch=3) */
static void
torch_level_set(struct stream *s, float level)
{
	uint32_t thousandths;
	ssize_t written;

	level = level < 0 ? 0 : level > 1 ? 1 : level;
	thousandths = (uint32_t)(level * 1000 + 0.5f);
	if (s->torch < 0) {
		s->torch = open("/dev/hakios-torch", O_WRONLY);
		if (s->torch < 0) {
			s->torch_level = 0;
			say("the flashlight at %u of 1000 NOT TAKEN (no /dev/hakios-torch: %s)", thousandths, strerror(errno));
			return;
		}
	}
	written = write(s->torch, &thousandths, sizeof(thousandths));
	if (written != (ssize_t)sizeof(thousandths)) {
		/* (the kernel refuses a write when it has given up its torch, e.g. battery too hot) */
		if (thousandths == 0) {
			s->torch_level = 0;        /* (off was asked: do not keep claiming it is lit) */
		}
		say("the flashlight at %u of 1000 NOT TAKEN (the kernel refused it: %s)", thousandths,
		    written < 0 ? strerror(errno) : "short write");
	} else {
		s->torch_level = level;
		say("the flashlight at %u of 1000", thousandths);
	}
}

static void
torch_set(struct stream *s, CFTypeRef value)
{
	float level = 0;

	if (value != NULL && CFGetTypeID(value) == CFNumberGetTypeID()) {
		CFNumberGetValue(value, kCFNumberFloatType, &level);
	}
	torch_level_set(s, level);
}

/* the still photograph's flash: 0 off or the board's 450 mA pulse through /dev/hakios-flash */
static void
flash_level_set(struct stream *s, float level)
{
	uint32_t microamps;
	ssize_t written;

	level = level < 0 ? 0 : level > 1 ? 1 : level;
	microamps = (uint32_t)(level * 450000.0f + 0.5f);
	if (s->flash < 0) {
		s->flash = open("/dev/hakios-flash", O_WRONLY);
		if (s->flash < 0) {
			say("the photo flash at %u mA NOT TAKEN (no /dev/hakios-flash: %s)", microamps / 1000, strerror(errno));
			return;
		}
	}
	written = write(s->flash, &microamps, sizeof(microamps));
	if (written != (ssize_t)sizeof(microamps)) {
		say("the photo flash at %u mA NOT TAKEN (the kernel refused it: %s)", microamps / 1000,
		    written < 0 ? strerror(errno) : "short write");
	} else {
		say("the photo flash at %u mA", microamps / 1000);
	}
}

/* ---- the frames ------------------------------------------------------------------------------------- */

/*
 * (12-22 ispcam1, PRIVATE) Frames the phone's own ISP made: with boot-arg cam8i=1 the kernel gives the wide camera's
 * frames as Qualcomm's ISP made them with HyperOS's tuning -- 8-bit YCbCr 4:2:0, NV12 (format 2): `height' lines of Y,
 * then height / 2 lines of interleaved Cb Cr, each `stride' bytes; the header's black is the range (0 full, 16 video).
 * Exposure, white balance, colour, lens shading and gamma are the ISP's: here such a frame is only cropped to the zoom,
 * scaled (bilinear), turned, and put into the graph's buffers. RAW10 frames (format 1) go on as before.
 */
#define FRAME_NV12      2

static bool
frame_is_nv12(const struct hakios_camera_frame *f)
{
	return f->format == FRAME_NV12 && f->width >= 4 && f->height >= 4 && f->width % 2 == 0 && f->height % 2 == 0 &&
	    f->stride >= f->width;
}

/* a frame's bytes after its header: RAW10 stride x height, NV12 half as much again for its CbCr lines */
static size_t
frame_bytes(const struct hakios_camera_frame *f)
{
	return (size_t)f->stride * f->height * (f->format == FRAME_NV12 ? 3u : 2u) / 2u;
}

struct nv12_src {
	const uint8_t   *y, *uv;
	uint32_t        w, h, stride;
	float           x0, y0, cw, ch; /* the part shown (the zoom's middle, the picture's proportions), in Y pixels */
};

static void
nv12_source(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *data, uint32_t width, uint32_t height,
    struct nv12_src *s)
{
	float w = (float)f->width, h = (float)f->height, zoom = isp->zoom < 1 ? 1 : isp->zoom;

	s->y = data;
	s->uv = data + (size_t)f->stride * f->height;
	s->w = f->width;
	s->h = f->height;
	s->stride = f->stride;
	if ((double)width * h > (double)height * w) {
		s->cw = w;
		s->ch = w * height / width;
	} else {
		s->ch = h;
		s->cw = h * width / height;
	}
	s->cw /= zoom;
	s->ch /= zoom;
	s->x0 = (w - s->cw) / 2;
	s->y0 = (h - s->ch) / 2;
}

/* Y at (fx, fy) in the frame's pixels, between the four around it */
static inline float
nv12_y(const struct nv12_src *s, float fx, float fy)
{
	fx = fx < 0 ? 0 : fx > (float)(s->w - 1) ? (float)(s->w - 1) : fx;
	fy = fy < 0 ? 0 : fy > (float)(s->h - 1) ? (float)(s->h - 1) : fy;
	uint32_t x0 = (uint32_t)fx, y0 = (uint32_t)fy, x1 = x0 + 1 < s->w ? x0 + 1 : x0, y1 = y0 + 1 < s->h ? y0 + 1 : y0;
	float tx = fx - (float)x0, ty = fy - (float)y0;
	const uint8_t *a = s->y + (size_t)y0 * s->stride, *b = s->y + (size_t)y1 * s->stride;
	float top = a[x0] + (a[x1] - a[x0]) * tx, bottom = b[x0] + (b[x1] - b[x0]) * tx;

	return top + (bottom - top) * ty;
}

/* Cb and Cr at (fx, fy) in the frame's Y pixels (its chroma samples' centres between each 2x2's) */
static inline void
nv12_c(const struct nv12_src *s, float fx, float fy, float *cb, float *cr)
{
	uint32_t cw = s->w / 2, ch = s->h / 2;
	float cx = (fx + 0.5f) / 2 - 0.5f, cy = (fy + 0.5f) / 2 - 0.5f;

	cx = cx < 0 ? 0 : cx > (float)(cw - 1) ? (float)(cw - 1) : cx;
	cy = cy < 0 ? 0 : cy > (float)(ch - 1) ? (float)(ch - 1) : cy;
	uint32_t x0 = (uint32_t)cx, y0 = (uint32_t)cy, x1 = x0 + 1 < cw ? x0 + 1 : x0, y1 = y0 + 1 < ch ? y0 + 1 : y0;
	float tx = cx - (float)x0, ty = cy - (float)y0;
	const uint8_t *a = s->uv + (size_t)y0 * s->stride, *b = s->uv + (size_t)y1 * s->stride;

	for (int k = 0; k < 2; k++) {
		float top = a[2 * x0 + k] + (a[2 * x1 + k] - a[2 * x0 + k]) * tx;
		float bottom = b[2 * x0 + k] + (b[2 * x1 + k] - b[2 * x0 + k]) * tx;

		*(k ? cr : cb) = top + (bottom - top) * ty;
	}
}

static inline uint8_t
nv12_clamp(float v)
{
	return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v + 0.5f);
}

/*
 * (ispcam1b) the ISP picture's own white balance. The kernel replays HyperOS's ISP settings with the white balance of
 * the scene they were recorded in; this measures the picture the ISP made (grey world on a 64 x 48 grid, the nearly
 * neutral, neither dark nor clipped samples) and turns it into R G B gains that keep a grey's brightness. Applied in
 * nv12_render(), slowly (about a second), as the raw path's isp_awb().
 */
static float nv_gain[3] = { 1, 1, 1 };

static void
nv12_awb(const struct hakios_camera_frame *f, const uint8_t *data)
{
	const uint8_t *uv = data + (size_t)f->stride * f->height;
	double sr = 0, sg = 0, sb = 0;
	uint32_t n = 0;
	static unsigned seen;

	for (uint32_t gy = 0; gy < 48; gy++) {
		uint32_t y = ((gy * 2 + 1) * f->height / 96) & ~1u;

		for (uint32_t gx = 0; gx < 64; gx++) {
			uint32_t x = ((gx * 2 + 1) * f->width / 128) & ~1u;
			float Y = data[(size_t)y * f->stride + x];
			float cb = uv[(size_t)(y / 2) * f->stride + x] - 128.0f, cr = uv[(size_t)(y / 2) * f->stride + x + 1] - 128.0f;
			float R = Y + 1.402f * cr, G = Y - 0.344136f * cb - 0.714136f * cr, B = Y + 1.772f * cb;

			if (Y < 24 || Y > 235 || fabsf(cb) + fabsf(cr) > 80 || R < 4 || G < 4 || B < 4 || R > 250 || G > 250 || B > 250) {
				continue;
			}
			sr += R;
			sg += G;
			sb += B;
			n++;
		}
	}
	if (n < 64) {
		return;
	}
	float tr = (float)(sg / sr), tb = (float)(sg / sb);

	tr = tr < 0.4f ? 0.4f : tr > 3.0f ? 3.0f : tr;
	tb = tb < 0.4f ? 0.4f : tb > 3.0f ? 3.0f : tb;
	float k = 1.0f / (0.299f * tr + 0.587f + 0.114f * tb), t[3] = { tr * k, k, tb * k };

	for (int i = 0; i < 3; i++) {
		nv_gain[i] += (seen ? 0.08f : 1.0f) * (t[i] - nv_gain[i]);
	}
	if (seen++ % 30 == 0) {
		say("awb (the ISP's picture): gains R %.2f G %.2f B %.2f, grey world of %u samples\n", nv_gain[0], nv_gain[1],
		    nv_gain[2], n);
	}
}

/* a chroma pair (and the Y beside it) through nv_gain[]: its Cb Cr again, the brightness left as it was */
static inline void
nv12_wb(float Y, float *cb, float *cr)
{
	float u = *cb - 128, v = *cr - 128;
	float R = (Y + 1.402f * v) * nv_gain[0], G = (Y - 0.344136f * u - 0.714136f * v) * nv_gain[1], B = (Y + 1.772f * u) * nv_gain[2];
	float Y2 = 0.299f * R + 0.587f * G + 0.114f * B;

	*cb = (B - Y2) / 1.772f + 128;
	*cr = (R - Y2) / 1.402f + 128;
}

/*
 * (2026-12-28) Two neighbouring lines of the source at the picture's width, kept from row to row: a picture larger than its frame
 * (640x480 into 1654x1240, the preview's) has two or three rows in a row between the same two lines, and the next ones share one.
 * True: line `which` (0 the upper, 1 the lower) is another now and must be made.
 */
struct nv12_two {
	uint16_t        *line[2], *more[2];     /* (more: a chroma line's Cr) */
	uint32_t        from;                   /* the upper one's number; UINT32_MAX: none yet */
};

static unsigned
nv12_two_at(struct nv12_two *t, uint32_t from)
{
	uint32_t was = t->from;

	t->from = from;
	if (was == from) {
		return 0;
	}
	if (was != UINT32_MAX && (was + 1 == from || was == from + 1)) {
		uint16_t *line = t->line[0], *more = t->more[0];

		t->line[0] = t->line[1], t->line[1] = line;
		t->more[0] = t->more[1], t->more[1] = more;
		return was + 1 == from ? 2 : 1;
	}
	return 3;
}

/* nv12_render()'s rows of an NV12 picture; ya, yb, ca: its change of range */
static void
nv12_planes(const struct isp *isp, const struct nv12_src *s, uint8_t *yp, size_t ys, uint8_t *uvp, size_t uvs, uint32_t width,
    uint32_t height, uint32_t first_row, uint32_t end_row, float ya, float yb, float ca)
{
	const uint32_t pairs = (width + 1) / 2;
	const float sx = s->cw / width, sy = s->ch / height;
	/* (one piece of memory: where each column is, for Y, for the chroma and for the Y beside it; then lines) */
	struct nv12_at *at_y = malloc((size_t)(width + 2 * pairs) * sizeof(*at_y) + (size_t)(2 * width + 6 * pairs) * sizeof(uint16_t) +
	    3 * (size_t)pairs * sizeof(float));

	if (at_y == NULL) {
		return;
	}
	float *fy = (float *)(at_y + width + 2 * pairs), *fb = fy + pairs, *fr = fb + pairs;
	struct nv12_at *at_c = at_y + width, *at_l = at_c + pairs;
	uint16_t *a = (uint16_t *)(fr + pairs), *b = a + width, *ab = b + width, *bb = ab + pairs, *ar = bb + pairs, *br = ar + pairs,
	    *al = br + pairs, *bl = al + pairs;
	struct nv12_two ty = { { a, b }, { NULL, NULL }, UINT32_MAX }, tc = { { ab, bb }, { ar, br }, UINT32_MAX },
	    tl = { { al, bl }, { NULL, NULL }, UINT32_MAX };
	uint8_t range[256];
	bool as_it_is = ya == 1 && yb == 0;
	float to_cb[4], to_cr[4], b0 = 128, r0 = 128;

	for (int i = 0; i < 256; i++) {
		range[i] = nv12_clamp(i * ya + yb);
	}
	/* nv12_wb() is a matrix: what it makes of 0, and of one step of each */
	nv12_wb(0, &b0, &r0);
	for (int i = 0; i < 3; i++) {
		float cb = i == 1 ? 129 : 128, cr = i == 2 ? 129 : 128;

		nv12_wb(i == 0 ? 1 : 0, &cb, &cr);
		to_cb[i] = (cb - b0) * ca;
		to_cr[i] = (cr - r0) * ca;
	}
	to_cb[3] = (b0 - 128) * ca + 128 - 128 * (to_cb[1] + to_cb[2]);
	to_cr[3] = (r0 - 128) * ca + 128 - 128 * (to_cr[1] + to_cr[2]);

	for (uint32_t x = 0; x < width; x++) {
		uint32_t c = isp->turned ? width - 1 - x : x;

		at_y[x] = nv12_place(s->x0 + (c + 0.5f) * sx - 0.5f, s->w);
	}
	for (uint32_t x = 0; x < pairs; x++) {
		uint32_t c = isp->turned ? (width >= 2 * x + 2 ? width - 2 - 2 * x : 0) : 2 * x;
		float fx = s->x0 + (c + 1.0f) * sx - 0.5f;

		at_l[x] = nv12_place(fx, s->w);
		at_c[x] = nv12_place((fx + 0.5f) / 2 - 0.5f, s->w / 2);
	}
	for (uint32_t row = first_row & ~1u; row < end_row && row < height; row++) {
		uint32_t r = isp->turned ? height - 1 - row : row;
		struct nv12_at v = nv12_place(s->y0 + (r + 0.5f) * sy - 0.5f, s->h);
		const uint8_t *line = s->y + (size_t)v.from * s->stride;
		uint8_t *o = yp + (size_t)row * ys;

		unsigned anew = nv12_two_at(&ty, v.from);

		for (unsigned k = 0; k < 2; k++) {
			if (anew & (1u << k)) {
				nv12_line_y(ty.line[k], line + k * (size_t)s->stride, at_y, width);
			}
		}
		nv12_between(o, ty.line[0], ty.line[1], v.part, width);
		for (uint32_t x = 0; !as_it_is && x < width; x++) {
			o[x] = range[o[x]];
		}
		if (row % 2 == 0) {
			/* the 2x2's chroma, at the middle of its four pixels (a row of (width + 1) / 2 pairs: planes_drawable()) */
			uint32_t r2 = isp->turned ? (height >= row + 2 ? height - 2 - row : 0) : row;
			float cy = s->y0 + (r2 + 1.0f) * sy - 0.5f;
			struct nv12_at vc = nv12_place((cy + 0.5f) / 2 - 0.5f, s->h / 2), vl = nv12_place(cy, s->h);
			const uint8_t *chroma = s->uv + (size_t)vc.from * s->stride, *beside = s->y + (size_t)vl.from * s->stride;
			uint8_t *u = uvp + (size_t)(row / 2) * uvs;

			unsigned anew_c = nv12_two_at(&tc, vc.from), anew_l = nv12_two_at(&tl, vl.from);

			for (unsigned k = 0; k < 2; k++) {
				if (anew_c & (1u << k)) {
					nv12_line_c(tc.line[k], tc.more[k], chroma + k * (size_t)s->stride, at_c, pairs);
				}
				if (anew_l & (1u << k)) {
					nv12_line_y(tl.line[k], beside + k * (size_t)s->stride, at_l, pairs);
				}
			}
			nv12_between_f(fb, tc.line[0], tc.line[1], vc.part, pairs);
			nv12_between_f(fr, tc.more[0], tc.more[1], vc.part, pairs);
			nv12_between_f(fy, tl.line[0], tl.line[1], vl.part, pairs);
			nv12_colour(u, fy, fb, fr, to_cb, pairs);
			nv12_colour(u + 1, fy, fb, fr, to_cr, pairs);
		}
	}
	free(at_y);
}

/*
 * Rows first_row to end_row (even) of a width x height picture of an NV12 frame: NV12 (pf 420f / 420v) or BGRA, its range
 * changed where the frame's and the buffer's differ (BT.601's matrix for BGRA, as nv12_pair()).
 */
static void
nv12_render(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *data, CVPixelBufferRef pb, uint32_t pf,
    uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row)
{
	struct nv12_src s;
	bool in_video = f->black >= 16, out_video = pf == PF_420V;
	/* out = a * in + b: Y and C (C about 128) between the ranges; for BGRA the frame's own to full range */
	float ya = 1, yb = 0, ca = 1;
	float sx, sy;

	nv12_source(isp, f, data, width, height, &s);
	if (pf == PF_BGRA ? in_video : in_video != out_video) {
		ya = in_video ? 255.0f / 219 : 219.0f / 255;
		yb = in_video ? -16 * 255.0f / 219 : 16;
		ca = in_video ? 255.0f / 224 : 224.0f / 255;
	}
	sx = s.cw / width;
	sy = s.ch / height;
	if (pf == PF_BGRA) {
		uint8_t *base = CVPixelBufferGetBaseAddress(pb);
		size_t stride = CVPixelBufferGetBytesPerRow(pb);

		for (uint32_t row = first_row; row < end_row && row < height; row++) {
			uint32_t r = isp->turned ? height - 1 - row : row;
			float fy = s.y0 + (r + 0.5f) * sy - 0.5f;
			uint8_t *o = base + (size_t)row * stride;

			for (uint32_t x = 0; x < width; x++) {
				uint32_t c = isp->turned ? width - 1 - x : x;
				float fx = s.x0 + (c + 0.5f) * sx - 0.5f, cb, cr;
				float Y = nv12_y(&s, fx, fy) * ya + yb;

				nv12_c(&s, fx, fy, &cb, &cr);
				cb = (cb - 128) * ca;
				cr = (cr - 128) * ca;
				o[4 * x] = nv12_clamp((Y + 1.772f * cb) * nv_gain[2]);
				o[4 * x + 1] = nv12_clamp((Y - 0.344136f * cb - 0.714136f * cr) * nv_gain[1]);
				o[4 * x + 2] = nv12_clamp((Y + 1.402f * cr) * nv_gain[0]);
				o[4 * x + 3] = 255;
			}
		}
		return;
	}
	nv12_planes(isp, &s, CVPixelBufferGetBaseAddressOfPlane(pb, 0), CVPixelBufferGetBytesPerRowOfPlane(pb, 0),
	    CVPixelBufferGetBaseAddressOfPlane(pb, 1), CVPixelBufferGetBytesPerRowOfPlane(pb, 1), width, height, first_row, end_row,
	    ya, yb, ca);
}

/* an NV12 frame's levels for the metadata and the log: Y's mean (in 10-bit steps, as RAW's) on a 64 x 48 grid */
static void
nv12_measure(const struct hakios_camera_frame *f, const uint8_t *data, struct isp_stats *st)
{
	double sum = 0;

	memset(st, 0, sizeof(*st));
	for (uint32_t gy = 0; gy < 48; gy++) {
		const uint8_t *line = data + (size_t)((gy * 2 + 1) * f->height / 96) * f->stride;

		for (uint32_t gx = 0; gx < 64; gx++) {
			sum += line[(gx * 2 + 1) * f->width / 128];
		}
	}
	st->mean[0] = st->mean[1] = st->mean[2] = sum / (64 * 48) * 4;
	st->cells = 64 * 48;
}

/*
 * isp_sharpness() for an NV12 frame: the squares of Y's steps between neighbouring 8x8 blocks in the window (fractions
 * of the frame), over Y's level squared; level: Y's mean there in 10-bit steps
 */
static float
nv12_sharpness(const struct hakios_camera_frame *f, const uint8_t *data, float x0, float y0, float x1, float y1, float *level)
{
	enum { B = 8, MAX = 128 };
	float row[2][MAX], sum = 0, all = 0;
	uint32_t bx0 = (uint32_t)(fmaxf(0, fminf(1, x0)) * f->width) / B, bx1 = (uint32_t)(fmaxf(0, fminf(1, x1)) * f->width) / B;
	uint32_t by0 = (uint32_t)(fmaxf(0, fminf(1, y0)) * f->height) / B, by1 = (uint32_t)(fmaxf(0, fminf(1, y1)) * f->height) / B;
	unsigned n = 0, blocks = 0;

	bx1 = bx1 > f->width / B ? f->width / B : bx1;
	by1 = by1 > f->height / B ? f->height / B : by1;
	if (bx1 > bx0 + MAX) {
		bx1 = bx0 + MAX;
	}
	if (level != NULL) {
		*level = 0;
	}
	if (bx1 < bx0 + 2 || by1 < by0 + 2) {
		return 0;
	}
	for (uint32_t by = by0; by < by1; by++) {
		float *cur = row[by & 1], *up = row[(by & 1) ^ 1];

		for (uint32_t bx = bx0; bx < bx1; bx++) {
			uint32_t acc = 0;

			for (uint32_t y = 0; y < B; y++) {
				const uint8_t *p = data + (size_t)(by * B + y) * f->stride + bx * B;

				for (uint32_t x = 0; x < B; x++) {
					acc += p[x];
				}
			}
			cur[bx - bx0] = acc / (float)(B * B);
			all += cur[bx - bx0];
			blocks++;
			if (bx > bx0) {
				float d = cur[bx - bx0] - cur[bx - bx0 - 1];

				sum += d * d;
				n++;
			}
			if (by > by0) {
				float d = cur[bx - bx0] - up[bx - bx0];

				sum += d * d;
				n++;
			}
		}
	}
	all = blocks ? all / blocks : 0;
	if (level != NULL) {
		*level = all * 4;
	}
	return n && all > 0 ? sum / n / (all * all) : 0;
}

struct render_job {
	const struct isp *isp;
	const struct hakios_camera_frame *f;
	const uint8_t *raw;
	CVPixelBufferRef pb;
	uint32_t format, width, height, pieces;
	bool still;                     /* the photograph: every pixel of the sensor (isp_render_still_nv12) */
	volatile uint32_t done;         /* pieces finished (see the wait after dispatch_apply_f) */
	bool nv12;                      /* (ispcam1) the frame is the kernel ISP's NV12: nv12_render() */
};

static void
render_piece(void *context, size_t i)
{
	struct render_job *j = context;
	uint32_t rows = (j->height + j->pieces - 1) / j->pieces, first = (uint32_t)i * rows, end = first + rows;

	first &= ~1u;
	end = i + 1 == j->pieces ? j->height : end & ~1u;
	if (j->nv12) {
		nv12_render(j->isp, j->f, j->raw, j->pb, j->format, j->width, j->height, first, end);
	} else if (j->format == PF_BGRA) {
		isp_render_bgra(j->isp, j->f, j->raw, CVPixelBufferGetBaseAddress(j->pb), CVPixelBufferGetBytesPerRow(j->pb), j->width,
		    j->height, first, end);
	} else if (j->still) {
		isp_render_still_nv12(j->isp, j->f, j->raw, CVPixelBufferGetBaseAddressOfPlane(j->pb, 0),
		    CVPixelBufferGetBytesPerRowOfPlane(j->pb, 0), CVPixelBufferGetBaseAddressOfPlane(j->pb, 1),
		    CVPixelBufferGetBytesPerRowOfPlane(j->pb, 1), j->width, j->height, first, end, j->format == PF_420V);
	} else {
		isp_render_nv12(j->isp, j->f, j->raw, CVPixelBufferGetBaseAddressOfPlane(j->pb, 0), CVPixelBufferGetBytesPerRowOfPlane(j->pb, 0),
		    CVPixelBufferGetBaseAddressOfPlane(j->pb, 1), CVPixelBufferGetBytesPerRowOfPlane(j->pb, 1), j->width, j->height, first, end,
		    j->format == PF_420V);
	}
	__atomic_fetch_add(&j->done, 1, __ATOMIC_RELEASE);
}

static CVPixelBufferRef
output_buffer(struct output *out)
{
	CVPixelBufferPoolRef pool = NULL;
	CVPixelBufferRef pb = NULL;
	CFTypeRef value = out->config != NULL ? CFDictionaryGetValue(out->config, CFSTR("BufferPool")) : NULL;

	/*
	 * The graph makes the pool itself and hands it over in the output's configuration
	 * (kFigCaptureStreamVideoOutputConfigurationKey_BufferPool), sized and laid out as the node
	 * behind the output wants it (an IOSurface each, extra rows at the bottom where a scaler wants
	 * them, as few buffers as the node holds at once) -- there is nothing for this side to choose,
	 * and a buffer of our own making is not one the graph would take. The configuration carries no
	 * width or height: the pool's buffers have them.
	 */
	if (value != NULL && CFGetTypeID(value) == CVPixelBufferPoolGetTypeID()) {
		pool = (CVPixelBufferPoolRef)value;
	}
	if (pool == NULL) {
		if (!out->said_shape) {
			out->said_shape = true;
			say("%s: no pool of the graph's in the configuration: no pictures", out->name);
		}
		return NULL;
	}
	for (unsigned i = 0; CVPixelBufferPoolCreatePixelBuffer(NULL, pool, &pb) != kCVReturnSuccess && i < HELD; i++) {
		/* a pool that will not grow that far: the oldest picture kept is the one to have */
		unsigned oldest = (out->held_next + i) % HELD;

		if (out->held[oldest] != NULL) {
			CVPixelBufferRelease(out->held[oldest]);
			out->held[oldest] = NULL;
		}
		if (!out->said_pool) {
			out->said_pool = true;
			say("%s: the graph's pool will not grow by %u: fewer pictures kept", out->name, HELD);
		}
	}
	if (pb == NULL) {
		/*
		 * The preview pool holds one buffer (MinimumBufferCount 1): while the graph still has it,
		 * there is none to be had, and this frame is not given out. Said at most every 300th frame.
		 */
		if (out->refused++ % 300 == 0) {
			say("%s: the graph's pool has no buffer to spare (%llu frames so)", out->name,
			    (unsigned long long)out->refused);
		}
		return NULL;
	}
	return pb;
}

typedef void (^pixel_buffer_handler)(CVPixelBufferRef, CMTime);

static void
let_go(struct output *out)
{
	for (unsigned i = 0; i < HELD; i++) {
		if (out->held[i] != NULL) {
			CVPixelBufferRelease(out->held[i]);
			out->held[i] = NULL;
		}
	}
}

static void
md_put(CFMutableDictionaryRef m, int key, CFTypeRef value)
{
	if (md_key[key] != NULL && value != NULL) {
		CFDictionarySetValue(m, md_key[key], value);
	}
	if (value != NULL) {
		CFRelease(value);
	}
}

/* the frame's metadata, as H10ISP's stream gives them (see md_names) */
static CFDictionaryRef
frame_metadata(const struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *st, CFStringRef port,
	    int af_status, bool af_locked, bool af_stable, unsigned focus_pos, int64_t focus_cmdid)
{
	CFMutableDictionaryRef m;
	double exposure = f->exposure_lines * (double)f->line_ns / 1e9, analog = f->gain_unity ? (double)f->gain / f->gain_unity : 1;
	double total = analog * isp->digital, fps = f->frame_lines && f->line_ns ? 1e9 / ((double)f->frame_lines * f->line_ns) : 30;
	/* (green's level for a second at 1x, a quarter of it: a room's 70 or so, daylight's tens of thousands) */
	double lux = exposure > 0 && total > 0 ? st->mean[1] / (exposure * total) / 4 : 0;

	if (md_attachment == NULL) {
		return NULL;
	}
	m = (CFMutableDictionaryRef)new_dict();
	md_put(m, MD_PORT, CFRetain(port));
	md_put(m, MD_PTS, CMTimeCopyAsDictionary(CMClockMakeHostTimeFromSystemUnits(f->time), NULL));
	md_put(m, MD_EXPOSURE, number_f(exposure));
	md_put(m, MD_AGC, number_i((int64_t)(analog * 256 + 0.5)));
	md_put(m, MD_ISP_DGAIN, number_i((int64_t)(isp->digital * 256 + 0.5)));
	md_put(m, MD_SENSOR_DGAIN, number_i(256));
	md_put(m, MD_ISO_BASE, number_f(32));
	md_put(m, MD_FRAME_RATE, number_f(fps));
	md_put(m, MD_LUX, number_i((int64_t)(lux + 0.5)));
	md_put(m, MD_SNR, number_f(40 - 10 * log10(total < 1 ? 1 : total)));
	md_put(m, MD_FOCUSING, number_i(0));
	md_put(m, MD_AE_STABLE, CFRetain(kCFBooleanTrue));
	md_put(m, MD_AE_LOCKED, isp->ae_locked ? CFRetain(kCFBooleanTrue) : CFRetain(kCFBooleanFalse));
	md_put(m, MD_AWB_STABLE, CFRetain(kCFBooleanTrue));
	md_put(m, MD_AWB_LOCKED, isp->wb_locked ? CFRetain(kCFBooleanTrue) : CFRetain(kCFBooleanFalse));
	/*
	 * Focus state as CMCapture consumes it: 2 while the lens searches or settles,
	 * 4 while parked.  AFStable is a CFBoolean; FocusNowCommandID must be echoed
	 * for the autofocus processor to confirm a FocusNow command it received.
	 */
	if (af_status >= 0) {
		md_put(m, MD_AF_STATUS, number_i(af_status));
		md_put(m, MD_AF_LOCKED, af_locked ? CFRetain(kCFBooleanTrue) : CFRetain(kCFBooleanFalse));
		md_put(m, MD_AF_STABLE, af_stable ? CFRetain(kCFBooleanTrue) : CFRetain(kCFBooleanFalse));
		md_put(m, MD_CURRENT_FOCUS, number_i((int64_t)focus_pos));
		md_put(m, MD_FOCUS_CMDID, focus_cmdid != 0 ? number_i(focus_cmdid) : number_i32(FOCUS_CMDID_IDLE));
	}
	md_put(m, MD_FOCUS_PEAKS, md_focus_peaks != NULL ? CFRetain(md_focus_peaks) : NULL);
	/*
	 * The zoom the picture was made with: the source node takes it for what the ISP applied
	 * (-[BWMultiStreamCameraSourceNode _ispAppliedZoomFactorFromSampleBufferMetadataDictionary:outputIndex:])
	 * and would make up the rest of what was asked for itself; without it, a zoomed preview stood still.
	 */
	md_put(m, MD_ZOOM, number_f(isp->asked_zoom > 0 ? isp->asked_zoom : isp->zoom));
	return m;
}

/* a locked buffer's planes, as render_piece() writes them: each there, with the rows and the bytes of a row drawn */
static bool
planes_drawable(CVPixelBufferRef pb, uint32_t pf, uint32_t width, uint32_t height)
{
	if (pf == PF_BGRA) {
		return CVPixelBufferGetBaseAddress(pb) != NULL && CVPixelBufferGetBytesPerRow(pb) >= 4 * (size_t)width;
	}
	return CVPixelBufferGetPlaneCount(pb) >= 2 && CVPixelBufferGetBaseAddressOfPlane(pb, 0) != NULL &&
	    CVPixelBufferGetBaseAddressOfPlane(pb, 1) != NULL && CVPixelBufferGetBytesPerRowOfPlane(pb, 0) >= width &&
	    CVPixelBufferGetBytesPerRowOfPlane(pb, 1) >= ((size_t)width + 1) / 2 * 2 && CVPixelBufferGetHeightOfPlane(pb, 0) >= height &&
	    CVPixelBufferGetHeightOfPlane(pb, 1) >= ((size_t)height + 1) / 2;
}

/* the first picture of this size to this output */
static bool
new_size(struct output *out, uint32_t width, uint32_t height)
{
	bool fresh = out->told_width != width || out->told_height != height;

	out->told_width = width;
	out->told_height = height;
	return fresh;
}

/* True: a picture went to the output (no buffer free, or one of a shape this does not draw: false) */
static bool
deliver(struct stream *s, struct output *out, const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw,
    CFDictionaryRef metadata)
{
	CVPixelBufferRef pb = output_buffer(out);
	uint32_t pf, width, height;

	if (pb == NULL) {
		return false;
	}
	pf = CVPixelBufferGetPixelFormatType(pb);
	width = (uint32_t)CVPixelBufferGetWidth(pb);
	height = (uint32_t)CVPixelBufferGetHeight(pb);
	if (width == 0 || height == 0 || (pf != PF_420F && pf != PF_420V && pf != PF_BGRA)) {
		if (out->delivered == 0 && out->said_shape == false) {
			out->said_shape = true;
			say("%s: %ux%u %c%c%c%c buffers are not for this ISP", out->name, width, height, pf >> 24, pf >> 16 & 255,
			    pf >> 8 & 255, pf & 255);
		}
		CVPixelBufferRelease(pb);
		return false;
	}
	/*
	 * (the planes the pieces will write, there and as large as they are drawn: a buffer that cannot be locked,
	 * or whose planes are not, would have them write through a null or short plane -- it is let go, and the frame
	 * is not given to this output)
	 */
	bool locked = CVPixelBufferLockBaseAddress(pb, 0) == kCVReturnSuccess;

	if (!locked || !planes_drawable(pb, pf, width, height)) {
		if (!out->said_lock) {
			out->said_lock = true;
			say("%s: a %ux%u buffer %s: frames not given to it", out->name, width, height,
			    locked ? "with a plane missing or too small" : "that cannot be locked");
		}
		if (locked) {
			CVPixelBufferUnlockBaseAddress(pb, 0);
		}
		CVPixelBufferRelease(pb);
		return false;
	}

	if (new_size(out, width, height) || strcmp(out->name, "StillImage") == 0) {
		uint32_t x0, y0, cw, ch;

		isp_crop(isp, f, width, height, &x0, &y0, &cw, &ch);
		say("%s geometry: %s, %ux%u of the sensor's %ux%u at %u,%u (zoom %.2f, %s) -> %ux%u: a circle %.3f as wide as high",
		    out->name, s->camera->name, 2 * cw, 2 * ch, f->width, f->height, 2 * x0, 2 * y0, isp->zoom,
		    isp->turned ? "turned 180" : "not turned", width, height, (double)width / cw / ((double)height / ch));
	}

	struct render_job job = { isp, f, raw, pb, pf, width, height, 8, strcmp(out->name, "StillImage") == 0 && pf != PF_BGRA };
	uint64_t began = mach_absolute_time();

	job.nv12 = frame_is_nv12(f);    /* (ispcam1: the kernel ISP's picture, only scaled here: never the RAW GPU kernel) */
#ifdef HAKIOS_IOS27
	/* (2026-12-01) the moving picture on the GPU (src/gpu_isp.c); a photograph, BGRA, or a GPU that cannot: the processor's */
	if (!job.still && !job.nv12 && pf != PF_BGRA && gpu_isp_render(isp, f, (const uint8_t *)f, pb, width, height, pf == PF_420V)) {
		job.done = job.pieces;
	} else
#endif
	dispatch_apply_f(job.pieces, dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0), &job, render_piece);
	/*
	 * Under iOS 27 here the preview showed the picture in bands, the rest of each frame black, at 6.5 frames a second;
	 * with one piece the whole picture, at 0.9. The pieces now count themselves, each with a release as it ends and
	 * this thread with an acquire, and wait here if any is not done: with that the whole picture shows, at 8 a second
	 * (logs/085827-run.log in hakios-sm7325) -- and the wait was never needed, dispatch_apply_f came back with every
	 * piece done. What the bands were is then the order of the pieces' writes as the frame's next readers see them,
	 * the window server and the kernel's display reading the same pages; the release and acquire put them in order.
	 */
	for (unsigned waited = 0; __atomic_load_n(&job.done, __ATOMIC_ACQUIRE) < job.pieces && waited < 1000; waited++) {
		static int told;

		if (waited == 0 && !told) {
			told = 1;
			say("%s: dispatch_apply came back with %u of %u pieces done: the rest waited for", out->name,
			    __atomic_load_n(&job.done, __ATOMIC_ACQUIRE), job.pieces);
		}
		usleep(200);
	}
	if (job.still && job.isp->denoise > 0.0f) {
		uint8_t *py = CVPixelBufferGetBaseAddressOfPlane(pb, 0);
		uint8_t *puv = CVPixelBufferGetBaseAddressOfPlane(pb, 1);

		if (py != NULL && puv != NULL) {
			mach_timebase_info_data_t dtb;
			uint64_t dbegan = mach_absolute_time();

			isp_denoise_still(job.isp, py, CVPixelBufferGetBytesPerRowOfPlane(pb, 0), puv,
			    CVPixelBufferGetBytesPerRowOfPlane(pb, 1), width, height);
			mach_timebase_info(&dtb);
			say("StillImage: HyperOS %s denoise strength %.2f in %.0f ms",
			    job.f->sensor == SENSOR_ULTRA ? "UltraWide" : job.f->sensor == SENSOR_TELE ? "Tele" :
			    job.f->sensor == SENSOR_FRONT ? "Front" : "REAR_MAIN",
			    job.isp->denoise, (double)(mach_absolute_time() - dbegan) * dtb.numer / dtb.denom / 1e6);
		}
	}
	if (job.still) {
		static mach_timebase_info_data_t tb;

		if (tb.denom == 0) {
			mach_timebase_info(&tb);
		}
		say("%s: %ux%u made of every pixel in %.0f ms", out->name, width, height,
		    (double)(mach_absolute_time() - began) * tb.numer / tb.denom / 1e6);
	}
	CVPixelBufferUnlockBaseAddress(pb, 0);
	CVBufferSetAttachment(pb, kCVImageBufferYCbCrMatrixKey, kCVImageBufferYCbCrMatrix_ITU_R_601_4, kCVAttachmentMode_ShouldPropagate);
	CVBufferSetAttachment(pb, kCVImageBufferColorPrimariesKey, kCVImageBufferColorPrimaries_ITU_R_709_2, kCVAttachmentMode_ShouldPropagate);
	CVBufferSetAttachment(pb, kCVImageBufferTransferFunctionKey, kCVImageBufferTransferFunction_ITU_R_709_2,
	    kCVAttachmentMode_ShouldPropagate);

	if (metadata != NULL) {
		CFMutableDictionaryRef m = CFDictionaryCreateMutableCopy(NULL, 0, metadata);

		CVBufferSetAttachment(pb, md_attachment, m, kCVAttachmentMode_ShouldPropagate);
		CFRelease(m);
	}

	CMTime pts = CMClockMakeHostTimeFromSystemUnits(f->time);

	((pixel_buffer_handler)out->handler)(pb, pts);
	/*
	 * The moving picture's buffers are kept for HELD frames after they are given. The preview's pool
	 * would otherwise hand a buffer straight back -- the graph lets go of it as soon as it has passed
	 * it on -- while it is still on its way to the screen (the preview sink, Camera.app's image queue,
	 * the window server copying it), and the next frame drawn into it showed as bands of two frames,
	 * torn across. Kept, they make the pool take others. (One kept was not enough.)
	 */
	if (strcmp(out->name, "StillImage") != 0) {
		if (out->held[out->held_next] != NULL) {
			CVPixelBufferRelease(out->held[out->held_next]);
		}
		out->held[out->held_next] = pb;
		out->held_next = (out->held_next + 1) % HELD;
	} else {
		CVPixelBufferRelease(pb);
	}
	if (out->delivered++ == 0) {
		say("%s: the first picture given (%ux%u %c%c%c%c)", out->name, width, height, pf >> 24, pf >> 16 & 255,
		    pf >> 8 & 255, pf & 255);
	}
	return true;
}

/*
 * The scene's light as the cameras' tuning measures it (Qualcomm's lux index, higher is darker): about
 * 46 a doubling of exposure times gain, 197 at a 33 ms exposure and 1x -- the black level's ranges in
 * the tuning of the wide camera pair lux indexes with gains, 195-200 with 1-1.1x and 380-385 with
 * 15.9-16x, at the longest exposure a frame at 30 a second allows.
 */
static float
lux_index(const struct isp *isp, const struct hakios_camera_frame *f)
{
	double exposure = f->exposure_lines * (double)f->line_ns / 1e9 * f->gain / f->gain_unity * isp->digital;

	return (float)(197 + 46 * log2(exposure > 1e-6 ? exposure / 0.0333 : 1e-6 / 0.0333));
}

/*
 * (2027-01-01) HyperOS's REAR_MAIN ModelAlgo4K denoise strength as a function of sensor gain
 * (svq_config.json: sensor_gain_ranges 0..256 in 1/16x steps; 0.63 at low gain to 0.88 at 16x).
 * The table is the phone's own; the still ISP uses it as the blend strength of its spatial filter.
 */
static float
svq_denoise_strength(const struct hakios_camera_frame *f)
{
	static const struct { unsigned max_gain; float strength; } table[] = {
		{ 36, 0.63f }, { 80, 0.68f }, { 140, 0.73f }, { 180, 0.80f },
		{ 220, 0.83f }, { 240, 0.85f }, { 256, 0.88f },
	};
	double analog = f->gain_unity ? (double)f->gain / f->gain_unity : 1.0;
	unsigned gi = (unsigned)(analog * 16.0 + 0.5), i;

	if (gi > 256) {
		gi = 256;
	}
	for (i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
		if (gi <= table[i].max_gain) {
			return table[i].strength;
		}
	}
	return table[sizeof(table) / sizeof(table[0]) - 1].strength;
}

/*
 * (2027-01-01) The other rear lenses have no ModelAlgo4K gain-to-strength table of their own.
 * HyperOS's ainr_v1_params.json gives their AINR noise models (ISO lists, calib_k, calib_b;
 * K_norm is 8 like the wide sensor).  At a mid-grey linear signal of 0.18 the noise variance
 * is k * 0.18 + b.  The thresholds below are the analog gains at which each lens's variance
 * equals the wide sensor's at the gain-index thresholds of the REAR_MAIN table above
 * (36, 80, 140, 180, 220, 240, 256), found by linearly interpolating both calibration curves.
 * They therefore reuse the same 0.63..0.88 strengths for the same noise level.  The ultra-wide
 * uses its UltraWide (OV50M) curve and the telephoto its Tele2 (S5KGN8) curve.  HyperOS has
 * no separate front-camera AINR model; the front is also an OV50M, so it uses the UltraWide
 * OV50M curve as the available fallback (and is marked Front in the still log).
 */
static float
hyperos_denoise_strength(const struct hakios_camera_frame *f)
{
	static const struct { float max_gain, strength; } ultra[] = {
		{ 0.11733f, 0.63f }, { 0.99010f, 0.68f }, { 2.19639f, 0.73f }, { 2.50536f, 0.80f },
		{ 3.21019f, 0.83f }, { 3.59129f, 0.85f }, { 3.89618f, 0.88f },
	};
	static const struct { float max_gain, strength; } tele[] = {
		{ 1.37148f, 0.63f }, { 2.89727f, 0.68f }, { 5.02293f, 0.73f }, { 5.55938f, 0.80f },
		{ 6.80420f, 0.83f }, { 7.50530f, 0.85f }, { 8.06559f, 0.88f },
	};
	const struct { float max_gain, strength; } *table;
	size_t n, i;
	double analog;

	if (f->sensor == SENSOR_WIDE) {
		return svq_denoise_strength(f);
	}
	if (f->sensor == SENSOR_ULTRA || f->sensor == SENSOR_FRONT) {
		table = ultra;
		n = sizeof(ultra) / sizeof(ultra[0]);
	} else if (f->sensor == SENSOR_TELE) {
		table = tele;
		n = sizeof(tele) / sizeof(tele[0]);
	} else {
		return 0.0f;
	}
	analog = f->gain_unity ? (double)f->gain / f->gain_unity : 1.0;
	for (i = 0; i < n; i++) {
		if (analog <= table[i].max_gain) {
			return table[i].strength;
		}
	}
	return table[n - 1].strength;
}

/*
 * The light's colour temperature: where the white balance is on the line of the tuning's reference
 * lights; without them, guessed from how much more the blue is raised than the red, by what is typical of a phone's sensor --
 * blue's gain over red's about 0.8 in daylight (6500 K), 1.3 under a fluorescent tube (4000 K), 2 under
 * a filament lamp (2850 K) -- between those on the logarithm of the ratio, and no further.
 */
static float
colour_temperature(const struct isp *isp)
{
	static const float ratio[3] = { 0.8f, 1.3f, 2.0f }, kelvin[3] = { 6500, 4000, 2850 };
	float r = isp->wb[0] > 0 ? isp->wb[2] / isp->wb[0] : 1, cct = isp_cct(isp);

	if (cct > 0) {
		return cct;     /* (by the tuning's reference lights) */
	}

	if (r <= ratio[0]) {
		return kelvin[0];
	}
	for (int i = 1; i < 3; i++) {
		if (r <= ratio[i]) {
			float t = logf(r / ratio[i - 1]) / logf(ratio[i] / ratio[i - 1]);

			return kelvin[i - 1] + t * (kelvin[i] - kelvin[i - 1]);
		}
	}
	return kelvin[2];
}

/*
 * Focus, where the camera has a lens motor (the frames' focus is a position, not HAKIOS_CAMERA_NO_FOCUS:
 * all four lenses now): by contrast, as there is nothing else to go by -- the sensor's phase-detection
 * pixels are not read. A search climbs from where the lens is: one coarse step (the lens's HyperOS
 * step_size_table_large, selected by its step_index_table) one way, on that way while the middle of
 * the picture gets sharper, back the other way if the first step was not, until two steps in a row are
 * less sharp than the sharpest (or the travel, AF_NEAR to AF_FAR, ends); then around the sharpest in
 * steps of the lens's HyperOS step_size_table_small for number_of_fine_search_step steps each side, a
 * final pass in steps of that times fine_search_step_ratio over refine_center_range_gap each side,
 * and there it stays. Each place is measured two frames after the lens was told to go there (it
 * settles in less than one). The lens is only ever moved a step at a time: thrown across its travel it
 * knocked, audibly, against its stop at 0. In focus, it stays until the middle has been a good deal
 * less sharp or quite differently lit for a second, and then until the picture has kept still for a
 * third of one: no searching while the phone is being moved.
 * A focus asked for (a tap: AutoFocusNow, on the window AFWindowParams gave) sweeps instead: the
 * lens is walked to the nearer end of its travel, then measured towards the other in the lens's coarse
 * steps until it is past the sharpest (two steps in a row well under it), then around the sharpest --
 * it finds what was tapped however far out of focus it was, where the climb gave up on the flat of the
 * curve.
 */
enum { AF_WATCH, AF_STEADY, AF_TOF_MOVE, AF_CLIMB, AF_SWEEP, AF_FINE_SEARCH, AF_SETTLE };
#define AF_NEAR         16              /* (off the stop at 0) */
#define AF_FAR          768             /* (its module file's actuator region goes to 700; near 1023 the PM8008i's LDO5 said over-current) */
/* (12-30) ToF pre-position: below 100 mm is a desk/finger, not a telephoto subject; the exact GN8
 * ends come from its EEPROM (hw.sensors.tele_cal).  Within half a coarse step the image climb is used
 * straight away (no extra pre-move). */
#define TOF_POS_DEADBAND 24

/*
 * (2027-01-01) The HyperOS AF search tuning of every lens, from the phone's own
 * /odm/etc/camera/mi_tuning/popsicle_ofilm_<module>_i.bin (the MI_TUNING_AF
 * protobuf schema is embedded in libstats.afalgo.so):
 *
 *   AfArbiter.searching_cfg: step_index_table, step_size_table_large,
 *       step_size_table_small, number_of_fine_search_step,
 *       fine_search_step_ratio, refine_center_range_gap
 *   AfMiafCore.focus_distance_cfg: MaxStep, HyperIdx
 *
 * HyperOS counts lens positions in "steps" from 0 at the near end to MaxStep at
 * the far end.  Our positions run the other way, 0 (far) .. AF_FAR (near) over
 * the module's EEPROM DAC range, so a HyperOS step s becomes s * AF_FAR /
 * MaxStep positions (rounded) and a HyperOS table threshold p applies at our
 * position AF_FAR * (MaxStep - p) / MaxStep.  HyperOS's CAF/PDAF search uses
 * large/medium/small step tables and then a fine search of
 * number_of_fine_search_step steps at fine_search_step_ratio of the current
 * step.  This contrast search has one coarse and two finer stages, so the
 * tables map as: coarse = step_size_table_large selected by step_index_table,
 * fine = step_size_table_small, final = fine * fine_search_step_ratio.  The
 * fine pass sweeps number_of_fine_search_step fine steps each side; the final
 * pass sweeps the same number of final steps, capped by refine_center_range_gap.
 * The front
 * and ultra-wide actuators have only about 160-170 DAC counts over our 768
 * positions, so one DAC count is 5 positions there: their final step is kept
 * at >= 5 positions or a move would not always change the actuator.
 *
 * The telephoto is special: HyperOS drives it from a ToF prior and PDAF, and
 * its SearchingCfg carries tof_range_step_index_table / tof_range_gain_table,
 * tof_near_invalid_distance 200 mm, tof_target_margin_switch_to_center_pd
 * 600, and AfExtend near/far triggers at 400/10000 mm.  Our HAL does jump to
 * the ToF position and only refines locally when the ToF range is valid.  The
 * ToF stream has reported valid ranges (status 0/5/6); a no-measurement reply
 * (8191 mm / range status 255) falls back to the contrast search.  Its 60-step
 * large table (26 positions)
 * is too coarse for that lens's narrow depth of field; use HyperOS's
 * step_size_table_medium (14 -> 6 positions) as the telephoto's coarse step,
 * step_size_table_small (7 -> 3 positions) as its fine step, and
 * number_of_fine_search_step=5 final steps of 7*0.25 -> 1 position each side
 * (refine_center_range_gap=50 only caps the final radius).
 * Each lens's minimum accepted ToF distance comes from its
 * SearchingCfg.tof_near_invalid_distance (wide 100, ultra 55, tele 200 mm).
 *
 * The other HyperOS fields (target_step_table, hyper_same_gap_threshold,
 * pd_std_table, the ToF range tables and the PDAF/depth switches) drive PDAF or
 * depth logic this contrast search does not have; they are not applied here.
 */
struct af_lens_tune {
	uint16_t        max_step;
	uint16_t        step_index[4];
	uint8_t         step_large[4];
	uint8_t         step_medium[4];
	uint8_t         step_small[4];
	uint8_t         coarse_medium;  /* (telephoto contrast fallback: use the medium table) */
	uint8_t         fine_steps;
	uint8_t         fine_ratio_pct; /* (hundredths: 25 = 0.25) */
	uint8_t         refine_gap;
	uint8_t         dac_min_step;
	uint16_t        tof_min_mm;
};

static const struct af_lens_tune af_lens_tunes[] = {
	[SENSOR_WIDE] = {
		.max_step = 899, .step_index = { 0, 300, 500, 600 },
		.step_large = { 60, 60, 60, 60 }, .step_medium = { 30, 30, 30, 30 },
		.step_small = { 15, 15, 15, 15 }, .coarse_medium = 0,
		.fine_steps = 5, .fine_ratio_pct = 25, .refine_gap = 50, .dac_min_step = 1, .tof_min_mm = 100,
	},
	[SENSOR_FRONT] = {
		.max_step = 399, .step_index = { 0, 100, 200, 300 },
		.step_large = { 30, 20, 20, 30 }, .step_medium = { 15, 15, 15, 15 },
		.step_small = { 10, 10, 10, 10 }, .coarse_medium = 0,
		.fine_steps = 5, .fine_ratio_pct = 25, .refine_gap = 50, .dac_min_step = 5, .tof_min_mm = 200,
	},
	[SENSOR_ULTRA] = {
		.max_step = 399, .step_index = { 100, 270, 320, 350 },
		.step_large = { 30, 20, 10, 30 }, .step_medium = { 20, 20, 10, 20 },
		.step_small = { 4, 4, 4, 4 }, .coarse_medium = 0,
		.fine_steps = 5, .fine_ratio_pct = 25, .refine_gap = 20, .dac_min_step = 5, .tof_min_mm = 55,
	},
	[SENSOR_TELE] = {
		.max_step = 1799, .step_index = { 0, 600, 1000, 1200 },
		.step_large = { 60, 60, 60, 60 }, .step_medium = { 14, 14, 14, 14 },
		.step_small = { 7, 7, 7, 7 }, .coarse_medium = 1,
		.fine_steps = 5, .fine_ratio_pct = 25, .refine_gap = 50, .dac_min_step = 1, .tof_min_mm = 200,
	},
};

static const struct af_lens_tune *
af_tune_for(unsigned sensor)
{
	if (sensor >= SENSOR_WIDE && sensor <= SENSOR_TELE && af_lens_tunes[sensor].max_step != 0) {
		return &af_lens_tunes[sensor];
	}
	return &af_lens_tunes[SENSOR_WIDE];
}

/* one of HyperOS's four-entry, position-indexed step tables, in our 0..AF_FAR positions */
static unsigned
af_tune_step(const struct af_lens_tune *t, unsigned pos, const uint8_t value[4])
{
	uint32_t hpos;
	unsigned i = 0, j;

	if (pos > AF_FAR) {
		pos = AF_FAR;
	}
	hpos = (uint32_t)t->max_step * (AF_FAR - pos) / AF_FAR;
	for (j = 1; j < 4; j++) {
		if (hpos >= t->step_index[j]) {
			i = j;
		}
	}
	return ((unsigned)value[i] * AF_FAR + t->max_step / 2) / t->max_step;
}

static unsigned
af_coarse_step(const struct af_lens_tune *t, unsigned pos)
{
	unsigned s = af_tune_step(t, pos, t->coarse_medium ? t->step_medium : t->step_large);

	return s > 0 ? s : 1;
}

static unsigned
af_fine_step(const struct af_lens_tune *t, unsigned pos)
{
	unsigned s = af_tune_step(t, pos, t->step_small);

	return s > 0 ? s : 1;
}

/* the final pass's step: the small table's step times HyperOS's fine_search_step_ratio */
static unsigned
af_final_step(const struct af_lens_tune *t, unsigned pos)
{
	unsigned s = (af_fine_step(t, pos) * t->fine_ratio_pct + 50) / 100;

	if (s < t->dac_min_step) {
		s = t->dac_min_step;
	}
	return s > 0 ? s : 1;
}

/* number_of_fine_search_step fine steps each side of the coarse peak */
static unsigned
af_fine_radius(const struct af_lens_tune *t, unsigned pos)
{
	return af_fine_step(t, pos) * t->fine_steps;
}

/* number_of_fine_search_step final steps each side, capped by refine_center_range_gap */
static unsigned
af_final_radius(const struct af_lens_tune *t, unsigned pos)
{
	unsigned s = af_final_step(t, pos);
	unsigned r = s * t->fine_steps;
	unsigned cap = ((unsigned)t->refine_gap * AF_FAR + t->max_step / 2) / t->max_step;

	if (r > cap) {
		r = cap;
	}
	return r < s ? s : r;
}

struct af {
	int             state;
	uint32_t        at, target;     /* where the lens was told to go; where it is going a step at a time */
	unsigned        wait;           /* frames before the next measurement */
	unsigned        settle;         /* (extra frames after a move; the tele's kernel move polls the actuator ready, so 0) */
	int             way;            /* +1 nearer, -1 further */
	bool            turned;
	unsigned        worse;          /* steps in a row less sharp than the sharpest */
	uint32_t        start, best, fine_to;
	bool            fine_final;     /* tele: the final +-4 step-2 pass after the +-24 step-8 pass */
	float           best_sharpness;
	float           sharpness, level;       /* in focus: the middle's, to watch */
	float           last_sharpness, last_level;
	unsigned        unlike, steady, steps;
	bool            now;            /* asked for: no waiting for the picture to keep still */
	bool            sweep;          /* ... and the whole travel measured */
	int             wait_override;  /* frames to skip per AF move: 0 the fastest (default), 1 the old one-frame guard */
	bool            skip_fine;      /* stress test: stop after the coarse climb */
	bool            skip_final;     /* stress test: stop after the +-24 step-8 scan */
	bool            skip_tof;       /* cam_af_tune tof=0: no ToF pre-position (A/B) */
	uint32_t        tof_override_mm; /* cam_af_tune tof_mm=N: test the HAL with a fixed range */
	bool            tof_full;       /* cam_af_tune tof_full=1: old full image climb after ToF (A/B) */
	bool            tof_ref_valid;  /* the ToF range the lens was last focused at */
	uint32_t        tof_ref_mm;
	uint32_t        tof_cand_mm;    /* a different range being confirmed */
	unsigned        tof_changed;    /* frames it has held */
	unsigned        tof_sensor;     /* the sensor tof_ref_mm belongs to */
	unsigned        watch_skip;     /* frames skipped between AF_WATCH measurements */
	unsigned        tof_watch_skip; /* AF_WATCH measurements skipped between ToF readings */
	float           sum_sharpness, sum_level;
	unsigned        measured;
	uint64_t        moved_at;       /* when the last focus command was written */
	unsigned        coarse;         /* this lens's current coarse step, from its HyperOS tables */
};

struct focus_cmdid_echo {
	int64_t         id;             /* the command being answered; 0 once its search is done */
	bool            search_seen;    /* its search has run: a pre-search frame is not its end */
};

static int64_t
focus_cmdid_echo_frame(struct focus_cmdid_echo *echo, int64_t arrived, bool searching)
{
	if (arrived != 0) {
		echo->id = arrived;
		echo->search_seen = false;
	}
	if (searching) {
		echo->search_seen = true;
	} else if (echo->search_seen) {
		echo->id = 0;
		echo->search_seen = false;
	}
	return echo->id;
}

static int64_t
ms_between(uint64_t then, uint64_t now)
{
	static mach_timebase_info_data_t tb;

	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return ((int64_t)now - (int64_t)then) * (int64_t)tb.numer / (int64_t)tb.denom / 1000000;
}

/*
 * (2026-12-30) A stress-test switch for the AF frame schedule, read when a search begins.  The file
 * is /private/var/tmp/cam_af_tune and is optional; without it a move waits no extra frame (the
 * fastest schedule), and the file can restore the old guard for comparison:
 *   wait=1    let one frame go by before measuring after a move
 *   fine=0    stop after the coarse climb (no fine passes at all)
 *   final=0   stop after the +-24 step-8 scan (no step-2 refinement)
 *   tof=0     no ToF pre-position: the old contrast climb from the lens's present position
 *   tof_mm=N  test injection: behave as if the ToF range were N mm (100..5000 is usable; 0 off)
 *   tof_full=1 after the ToF position use the old full image climb, not the local fine scans
 * The camera process reads it once when a camera starts and again when the lens changes, not on every AF frame.
 */
static void
af_read_tune(struct af *af)
{
	char text[160];
	const char *p;
	ssize_t n;
	int fd;

	af->wait_override = 0;
	af->skip_fine = false;
	af->skip_final = false;
	af->skip_tof = false;
	af->tof_override_mm = 0;
	af->tof_full = false;
	fd = open("/private/var/tmp/cam_af_tune", O_RDONLY);
	if (fd < 0) {
		return;
	}
	n = read(fd, text, sizeof(text) - 1);
	close(fd);
	if (n <= 0) {
		return;
	}
	text[n] = '\0';
	p = strstr(text, "wait=");
	if (p != NULL) {
		af->wait_override = atoi(p + 5);
		if (af->wait_override < 0) {
			af->wait_override = 0;
		} else if (af->wait_override > 5) {
			af->wait_override = 5;
		}
	}
	if (strstr(text, "fine=0") != NULL) {
		af->skip_fine = true;
	}
	if (strstr(text, "final=0") != NULL) {
		af->skip_final = true;
	}
	if (strstr(text, "tof=0") != NULL) {
		af->skip_tof = true;
	}
	if (strstr(text, "tof_full=1") != NULL) {
		af->tof_full = true;
	}
	if ((p = strstr(text, "tof_mm=")) != NULL) {
		unsigned long forced = strtoul(p + 7, NULL, 0);
		if (forced > 0 && forced <= 10000) {
			af->tof_override_mm = (uint32_t)forced;
		}
	}
}


/*
 * (2027-01-01) Every rear camera's starting position from the VL53L1 ToF's single-point range.  The
 * EEPROM stores each module's focus points as a chart distance (cm) with the DAC that focuses
 * there; the kernel's hw.sensors.focus_cal gives the streaming lens's points in mm, farthest first.
 * A lens focuses by dioptres (1/distance), so interpolate the target DAC in 1/distance between the
 * two calibration points that surround the ToF range, then map the DAC onto the userland position
 * 0 (far) .. AF_FAR (near) linearly (camera_sm8850.c's lens_code_at/pd9302ab_dac/tele_lens_dac do
 * the reverse).  The front camera has no ToF; its module's hw.sensors.focus_cal is never used here.
 * The single-point ToF has its own FOV, so this is only a starting point: the image climb (or the
 * local fine scan when it is close) refines it.  A missing sysctl or an uncalibrated lens leaves
 * the old contrast search to do the whole job.
 */
static int
tof_position(unsigned sensor, uint32_t *tof_mm, unsigned *tof_range_status, unsigned *tof_seq, uint32_t force_mm,
    unsigned min_mm)
{
	char text[384], cal[256], *p, *e;
	size_t n = sizeof(text), cn = sizeof(cal);
	int mm = -1, pos;
	unsigned range_status = 0xff, seq = 0;
	unsigned long vals[2 + 12];
	unsigned nv = 0, count, i;
	uint32_t dist_mm[6], dac[6];
	float dioptre, d0, dn, t;
	bool injected = force_mm != 0;

	if (tof_mm != NULL) {
		*tof_mm = 0;
	}
	if (tof_range_status != NULL) {
		*tof_range_status = 0xff;
	}
	if (tof_seq != NULL) {
		*tof_seq = 0;
	}
	if (injected) {
		mm = (int)force_mm;
		range_status = 0;
		say("focus: ToF test injection %u mm", force_mm);
	} else if (sysctlbyname("hw.sensors.tof", text, &n, NULL, 0) != 0) {
		say("focus: hw.sensors.tof read failed: %s", strerror(errno));
		return -1;
	} else if (sscanf(text, "%d %u %*u %u %*u", &mm, &range_status, &seq) < 3) {
		say("focus: hw.sensors.tof malformed: %.120s", text);
		return -1;
	}
	if (tof_mm != NULL && mm > 0) {
		*tof_mm = (uint32_t)mm;
	}
	if (tof_range_status != NULL) {
		*tof_range_status = range_status;
	}
	if (tof_seq != NULL) {
		*tof_seq = seq;
	}
	if (mm < (int)min_mm || mm > 5000 ||
	    !(range_status == 0 || range_status == 5 || range_status == 6)) {
		if (!injected) {
			say("focus: ToF %d mm, range status %u rejected (need %u..5000 mm, status 0/5/6)",
			    mm, range_status, min_mm);
		}
		return -1;
	}
	if (sysctlbyname("hw.sensors.focus_cal", cal, &cn, NULL, 0) != 0) {
		say("focus: hw.sensors.focus_cal read failed: %s", strerror(errno));
		return -1;
	}
	if (cn == 0 || cn >= sizeof(cal)) {
		say("focus: hw.sensors.focus_cal has an unexpected length %zu", cn);
		return -1;
	}
	cal[cn] = '\0';
	p = cal;
	while (*p != '\0' && nv < sizeof(vals) / sizeof(vals[0])) {
		unsigned long v;

		while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
			p++;
		}
		if (*p == '\0') {
			break;
		}
		errno = 0;
		v = strtoul(p, &e, 10);
		if (e == p || errno != 0) {
			break;
		}
		vals[nv++] = v;
		p = e;
	}
	if (nv < 4) {
		say("focus: hw.sensors.focus_cal malformed: %.120s", cal);
		return -1;
	}
	if (vals[0] != sensor) {
		say("focus: hw.sensors.focus_cal is for sensor %lu, the frame's is %u", vals[0], sensor);
		return -1;
	}
	count = (unsigned)vals[1];
	if (count < 2 || count > 6 || nv < 2 + 2 * count) {
		say("focus: hw.sensors.focus_cal malformed: %.120s", cal);
		return -1;
	}
	for (i = 0; i < count; i++) {
		dist_mm[i] = (uint32_t)vals[2 + 2 * i];
		dac[i] = (uint32_t)vals[3 + 2 * i];
		if (dist_mm[i] == 0 || (i > 0 && (dist_mm[i] >= dist_mm[i - 1] || dac[i] <= dac[i - 1]))) {
			say("focus: hw.sensors.focus_cal is not far..near: %.120s", cal);
			return -1;
		}
	}
	dioptre = 1000.0f / (float)mm;
	d0 = 1000.0f / (float)dist_mm[0];
	dn = 1000.0f / (float)dist_mm[count - 1];
	if (dioptre <= d0) {
		t = 0.0f;
	} else if (dioptre >= dn) {
		t = 1.0f;
	} else {
		float da, db, dac_at;
		unsigned seg = 0;

		while (seg + 2 < count && dioptre > 1000.0f / (float)dist_mm[seg + 1]) {
			seg++;
		}
		da = 1000.0f / (float)dist_mm[seg];
		db = 1000.0f / (float)dist_mm[seg + 1];
		dac_at = (float)dac[seg] + ((float)dac[seg + 1] - (float)dac[seg]) * (dioptre - da) / (db - da);
		t = (dac_at - (float)dac[0]) / ((float)dac[count - 1] - (float)dac[0]);
	}
	if (t < 0.0f) {
		t = 0.0f;
	} else if (t > 1.0f) {
		t = 1.0f;
	}
	pos = (int)(t * (float)AF_FAR + 0.5f);
	if (pos < AF_NEAR) {
		pos = AF_NEAR;
	} else if (pos > AF_FAR) {
		pos = AF_FAR;
	}
	return pos;
}

/*
 * (2027-01-01) A quiet ToF reading for the in-focus watch: it accepts the same range statuses
 * (0, 5, 6) and per-lens minimum as tof_position(), honours the cam_af_tune tof_mm=N injection, and
 * does not log rejected ranges (the watch calls it for every processed frame).
 */
static bool
tof_range_now(const struct af *af, unsigned min_mm, uint32_t *mm)
{
	char text[128];
	size_t n = sizeof(text);
	int v = -1;
	unsigned status = 0xff;

	if (af->tof_override_mm != 0) {
		if (af->tof_override_mm < min_mm || af->tof_override_mm > 5000) {
			return false;
		}
		*mm = af->tof_override_mm;
		return true;
	}
	if (sysctlbyname("hw.sensors.tof", text, &n, NULL, 0) != 0 || sscanf(text, "%d %u %*u", &v, &status) < 2) {
		return false;
	}
	if (v < (int)min_mm || v > 5000 || !(status == 0 || status == 5 || status == 6)) {
		return false;
	}
	*mm = (uint32_t)v;
	return true;
}

static void
af_go(int device, struct af *af, uint32_t target)
{
	struct hakios_camera_command c = { .command = HAKIOS_CAMERA_FOCUS };
	const uint32_t step = af->coarse > 0 ? af->coarse : 1u;

	af->target = target < AF_NEAR ? AF_NEAR : target > AF_FAR ? AF_FAR : target;
	c.a = af->at < af->target ? (af->target - af->at > step ? af->at + step : af->target) :
	    (af->at - af->target > step ? af->at - step : af->target);
	af->at = c.a;
	/*
	 * The lens settles in a few milliseconds; what is spoilt is the frame being exposed while it moved
	 * (written at a frame's end, the next one's exposure has begun).  The old schedule let one frame go
	 * by before a measurement; the stress-tested default takes even that away (wait=0), with the file
	 * switch able to restore the one-frame guard.
	 */
	af->wait = af->wait_override >= 0 ? (unsigned)af->wait_override :
	    (af->at == af->target ? 1 : 0) + af->settle;
	af->steps++;
	af->sum_sharpness = af->sum_level = 0;
	af->measured = 0;
	(void)write(device, &c, sizeof(c));
	af->moved_at = mach_absolute_time();
}

static void
af_frame(int device, struct af *af, const struct hakios_camera_frame *f, const uint8_t *raw, const float window[4], bool locked)
{
	float level, sharpness;
	const bool tele = f->sensor == SENSOR_TELE;
	const struct af_lens_tune *tune = af_tune_for(f->sensor);
	unsigned needed = f->gain >= 16 * f->gain_unity ? 2 : 1;      /* (in the dark, two frames to a measurement) */

	if (f->focus == HAKIOS_CAMERA_NO_FOCUS) {
		return;
	}
	if (af->at == 0 && af->target == 0) {
		af->at = af->target = f->focus;         /* (where the kernel put it) */
	}
	af->coarse = af_coarse_step(tune, af->at);
	if (af->wait > 0) {
		af->wait--;
		return;
	}
	if (af->at != af->target) {
		af_go(device, af, af->target);          /* (the next step of a longer way) */
		return;
	}
	/*
	 * Watching for a scene change does not need a measurement every processed frame: at 60 fps the
	 * contrast watch runs every other frame (30 Hz), and the ToF watch only every other watch frame
	 * (about 15 Hz, close to the ToF stream's own 10 Hz).  Three confirmations still take about 0.2-0.3 s.
	 */
	if (af->state == AF_WATCH) {
		if (af->watch_skip > 0) {
			af->watch_skip--;
			return;
		}
		af->watch_skip = 1;
	} else {
		af->watch_skip = 0;
	}
	sharpness = frame_is_nv12(f) ? nv12_sharpness(f, raw, window[0], window[1], window[2], window[3], &level) :
	    isp_sharpness(f, raw, window[0], window[1], window[2], window[3], &level);
	af->sum_sharpness += sharpness;
	af->sum_level += level;
	if (++af->measured < needed) {
		return;
	}
	sharpness = af->sum_sharpness / af->measured;
	level = af->sum_level / af->measured;
	af->sum_sharpness = af->sum_level = 0;
	af->measured = 0;
	switch (af->state) {
	case AF_WATCH:
	{
		bool tof = false;

		/*
		 * (2027-01-01) ToF also watches an in-focus scene: a subject that moves a good deal closer or
		 * further while the contrast stays put (a flat wall) must not leave the lens where it was.
		 * Three processed frames and a range within 10 % (at least 50 mm) of the first confirm a change;
		 * a tap-locked lens is not moved.
		 */
		if (af->tof_watch_skip > 0) {
			af->tof_watch_skip--;
		} else if (!locked && f->sensor != SENSOR_FRONT && !af->skip_tof) {
			uint32_t tmm;

			af->tof_watch_skip = 1;
			if (af->tof_sensor != f->sensor) {
				af->tof_sensor = f->sensor;
				af->tof_ref_valid = false;
				af->tof_changed = 0;
			}
			if (tof_range_now(af, tune->tof_min_mm, &tmm)) {
				if (!af->tof_ref_valid) {
					af->tof_ref_mm = tmm;
					af->tof_ref_valid = true;
					af->tof_changed = 0;
				} else {
					uint32_t diff = tmm > af->tof_ref_mm ? tmm - af->tof_ref_mm : af->tof_ref_mm - tmm;
					uint32_t cand = tmm > af->tof_cand_mm ? tmm - af->tof_cand_mm : af->tof_cand_mm - tmm;
					uint32_t near = af->tof_cand_mm / 10 > 50 ? af->tof_cand_mm / 10 : 50;

					if (diff > 100 && diff * 8 > af->tof_ref_mm) {
						if (af->tof_changed > 0 && cand <= near) {
							af->tof_changed++;
						} else {
							af->tof_cand_mm = tmm;
							af->tof_changed = 1;
						}
						if (af->tof_changed >= 3) {
							say("focus: ToF moved %u -> %u mm while in focus; a new search", af->tof_ref_mm, tmm);
							af->tof_changed = 0;
							af->tof_ref_valid = false;
							tof = true;
						}
					} else {
						af->tof_changed = 0;
					}
				}
			} else {
				af->tof_changed = 0;
			}
		}
		if (tof) {
			af->unlike = 12;
		} else if (locked || (af->sharpness > 0 && sharpness > af->sharpness * 0.6f && level > af->level * 0.7f &&
		    level < af->level * 1.4f)) {
			af->unlike = 0;
			return;
		}
		if (af->sharpness > 0 && ++af->unlike < 12) {
			return;
		}
		af->state = AF_STEADY;
		af->steady = 0;
		af->last_sharpness = sharpness;
		af->last_level = level;
		return;
	}
	case AF_STEADY:
		if (fabsf(sharpness - af->last_sharpness) < 0.15f * af->last_sharpness && fabsf(level - af->last_level) < 0.1f * af->last_level) {
			af->steady++;
		} else {
			af->steady = 0;
		}
		af->last_sharpness = sharpness;
		af->last_level = level;
		/*
		 * (2026-12-30) The first search after a lens switch starts at once; later automatic ones
		 * wait for four still frames (the old ten held every scene-change focus back another third
		 * of a second).  A tap (now) never waits here.
		 */
		if (af->steady < (af->steps == 0 ? 0u : 4u) && !af->now) {
			return;
		}
		af->now = false;
		af->fine_final = false;
		say("focus: schedule wait=%d fine=%d final=%d tof=%d tof_force=%u", af->wait_override, !af->skip_fine,
		    !af->skip_final, !af->skip_tof, af->tof_override_mm);
		say("focus: sensor %u HyperOS AF: max_step %u coarse %u fine %u x %u (radius %u) final %u (radius %u) ratio %u%% gap %u",
		    f->sensor, tune->max_step, af_coarse_step(tune, af->at), af_fine_step(tune, af->at), tune->fine_steps,
		    af_fine_radius(tune, af->at), af_final_step(tune, af->at), af_final_radius(tune, af->at),
		    tune->fine_ratio_pct, tune->refine_gap);
		/*
		 * (2026-12-30) No extra settle frames on the tele photo's moves.  Its kernel move polls the
		 * actuator's 0x6024 status until ready before the next frame (camera_sm8850.c, tele_lens_move);
		 * a full settle-0 focus sweep here matched the settle-4 curve (correlation 0.97, median
		 * difference 1.4 %).  The old 1-2 frame waits just made the search take 2-3 times as long.
		 */
		if (tele) {
			af->settle = 0;
		}
		if (af->sweep) {
			af->sweep = false;
			af->state = AF_SWEEP;
			af->best_sharpness = -1;
			af->worse = 0;
			af->steps = 0;
			af->way = af->at - AF_NEAR < AF_FAR - af->at ? 1 : -1;
			say("focus: start sweep from %u (sensor %u)", af->at, f->sensor);
			af_go(device, af, af->way > 0 ? AF_NEAR : AF_FAR);     /* (walked there a step at a time) */
			return;
		}
		if (!af->skip_tof && f->sensor != SENSOR_FRONT) {
			uint32_t tof_mm = 0;
			unsigned tof_rs = 0xff, tof_seq = 0;
			int tof_pos = tof_position(f->sensor, &tof_mm, &tof_rs, &tof_seq, af->tof_override_mm,
			    tune->tof_min_mm);

			if (tof_pos >= 0) {
				int delta = tof_pos - (int)af->at;

				if (delta > TOF_POS_DEADBAND || delta < -TOF_POS_DEADBAND) {
					say("focus: ToF %u mm (range status %u, seq %u) -> position %d from %u",
					    tof_mm, tof_rs, tof_seq, tof_pos, af->at);
					af->state = AF_TOF_MOVE;
					af->best = af->start = (uint32_t)tof_pos;
					af->best_sharpness = -1;
					af->fine_final = false;
					af->turned = false;
					af->worse = 0;
					af->steps = 0;
					af->way = delta > 0 ? 1 : -1;
					af_go(device, af, (uint32_t)tof_pos);
					return;
				}
				if (!af->tof_full) {
					const unsigned local = af_fine_radius(tune, af->at);

					say("focus: ToF %u mm -> position %d, current %u (within %d); local fine refine +/-%u",
					    tof_mm, tof_pos, af->at, TOF_POS_DEADBAND, local);
					af->state = AF_FINE_SEARCH;
					af->best = af->start = af->at;
					af->best_sharpness = sharpness;
					af->fine_final = false;
					af->fine_to = af->at + local > AF_FAR ? AF_FAR : af->at + local;
					af_go(device, af, af->at > local + AF_NEAR ? af->at - local : AF_NEAR);
					return;
				}
				say("focus: ToF %u mm -> position %d, current %u (within %d); full image AF refine (tof_full)",
				    tof_mm, tof_pos, af->at, TOF_POS_DEADBAND);
			} else if (tof_mm != 0) {
				say("focus: ToF %u mm (range status %u) not used; climb as before", tof_mm, tof_rs);
			} else {
				say("focus: no valid ToF range; climb as before");
			}
		}
		af->state = AF_CLIMB;
		af->best = af->start = af->at;
		af->best_sharpness = sharpness;
		af->way = af->at + af->coarse > AF_FAR ? -1 : 1;
		af->turned = false;
		af->worse = 0;
		af->steps = 0;
		say("focus: start climb from %u (sensor %u, step %u)", af->at, f->sensor, af->coarse);
		af_go(device, af, (uint32_t)((int)af->at + af->way * (int)af->coarse));
		return;
	case AF_TOF_MOVE:
		/*
		 * The ToF position is reached.  The distance is a strong prior for the GN8, so the image
		 * only refines locally: this lens's HyperOS fine radius around the prediction, in its
		 * fine steps, then the final pass over refine_center_range_gap.  The full coarse climb
		 * let noise on a flat wall carry a 1 m lens from 222 to 310; tof_full=1 restores that
		 * climb for A/B, or when the subject may not fill the ToF FOV.
		 */
		if (af->tof_full) {
			af->state = AF_CLIMB;
			af->best = af->start = af->at;
			af->best_sharpness = sharpness;
			af->way = af->at + af->coarse > AF_FAR ? -1 : 1;
			af->turned = false;
			af->worse = 0;
			say("focus: ToF position %u reached; full image AF refine", af->at);
			af_go(device, af, (uint32_t)((int)af->at + af->way * (int)af->coarse));
			return;
		}
		{
			const unsigned local = af_fine_radius(tune, af->at);

			af->state = AF_FINE_SEARCH;
			af->best = af->start = af->at;
			af->best_sharpness = sharpness;
			af->fine_final = false;
			af->fine_to = af->at + local > AF_FAR ? AF_FAR : af->at + local;
			say("focus: ToF position %u reached; local image AF refine +/-%u", af->at, local);
			af_go(device, af, af->at > local + AF_NEAR ? af->at - local : AF_NEAR);
		}
		return;
	case AF_CLIMB: {
		int next = (int)af->at + af->way * (int)af->coarse;
		bool end = next < AF_NEAR || next > AF_FAR;

		if (sharpness > af->best_sharpness * 1.02f) {
			af->best = af->at;
			af->best_sharpness = sharpness;
			af->worse = 0;
		} else {
			af->worse++;
		}
		if (af->worse < 2 && !end) {
			af_go(device, af, (uint32_t)next);
			return;
		}
		next = (int)af->best - af->way * (int)af->coarse;
		if (!af->turned && af->best == af->start && next >= AF_NEAR && next <= AF_FAR) {
			/* not sharper that way at all: the other way, from where it started */
			af->turned = true;
			af->way = -af->way;
			af->worse = 0;
			af_go(device, af, (uint32_t)next);
			return;
		}
		if (af->skip_fine) {
			af->state = AF_SETTLE;
			say("focus: schedule stops after the climb (best %u %.4f)", af->best, af->best_sharpness);
			af_go(device, af, af->best);
			return;
		}
		{
			const unsigned fine_radius = af_fine_radius(tune, af->best);

			af->state = AF_FINE_SEARCH;
			af->best_sharpness = -1;       /* (select afresh among the fine measurements) */
			af->fine_to = af->best + fine_radius > AF_FAR ? AF_FAR : af->best + fine_radius;
			af_go(device, af, af->best > fine_radius + AF_NEAR ? af->best - fine_radius : AF_NEAR);
		}
		return;
	}
	case AF_SWEEP:
		if (tele) {
			say("focus: sweep: %u %.4f (+%lld ms after move, exp %llu ms)", af->at, sharpness,
			    (long long)ms_between(af->moved_at, f->time),
			    (unsigned long long)((uint64_t)f->exposure_lines * f->line_ns / 1000000));
		} else {
			say("focus: sweep: %u %.4f", af->at, sharpness);
		}
		if (sharpness > af->best_sharpness) {
			af->best = af->at;
			af->best_sharpness = sharpness;
			af->worse = 0;
		} else if (sharpness < af->best_sharpness * 0.85f) {
			af->worse++;
		}
		if (af->worse < 2 && (int)af->at + af->way * (int)af->coarse >= AF_NEAR &&
		    (int)af->at + af->way * (int)af->coarse <= AF_FAR) {
			af_go(device, af, (uint32_t)((int)af->at + af->way * (int)af->coarse));
			return;
		}
		{
			const unsigned fine_radius = af_fine_radius(tune, af->best);

			af->state = AF_FINE_SEARCH;
			af->best_sharpness = -1;
			af->fine_to = af->best + fine_radius > AF_FAR ? AF_FAR : af->best + fine_radius;
			af_go(device, af, af->best > fine_radius + AF_NEAR ? af->best - fine_radius : AF_NEAR);
		}
		return;
	case AF_FINE_SEARCH: {
		const unsigned fine = af->fine_final ? af_final_step(tune, af->at) : af_fine_step(tune, af->at);

		if (tele) {
			say("focus: fine: %u %.4f (+%lld ms after move, exp %llu ms)", af->at, sharpness,
			    (long long)ms_between(af->moved_at, f->time),
			    (unsigned long long)((uint64_t)f->exposure_lines * f->line_ns / 1000000));
		}
		if (sharpness > af->best_sharpness) {
			af->best = af->at;
			af->best_sharpness = sharpness;
		}
		if (af->at + fine <= af->fine_to) {
			af_go(device, af, af->at + fine);
			return;
		}
		if (!af->fine_final) {
			if (af->skip_final) {
				af->state = AF_SETTLE;
				say("focus: schedule stops after the fine scan (best %u %.4f)", af->best, af->best_sharpness);
				af_go(device, af, af->best);
				return;
			}
			/*
			 * (2027-01-01) Every module finishes with a finer pass around the best:
			 * number_of_fine_search_step steps of the small table's step times
			 * fine_search_step_ratio each side, capped by refine_center_range_gap and
			 * at least one actuator DAC count.
			 */
			{
				const unsigned final_radius = af_final_radius(tune, af->best);

				af->fine_final = true;
				af->fine_to = af->best + final_radius > AF_FAR ? AF_FAR : af->best + final_radius;
				say("focus: fine: coarse best %u %.4f; final pass +-%u step %u", af->best, af->best_sharpness,
				    final_radius, af_final_step(tune, af->best));
				af_go(device, af, af->best > final_radius + AF_NEAR ? af->best - final_radius : AF_NEAR);
			}
			return;
		}
		af->state = AF_SETTLE;
		af_go(device, af, af->best);
		return;
	}
	case AF_SETTLE:
	{
		uint32_t tmm;

		af->state = AF_WATCH;
		af->sharpness = sharpness;
		af->level = level;
		af->unlike = 0;
		af->tof_changed = 0;
		af->tof_sensor = f->sensor;
		af->tof_ref_valid = false;
		if (!af->skip_tof && f->sensor != SENSOR_FRONT && tof_range_now(af, tune->tof_min_mm, &tmm)) {
			af->tof_ref_mm = tmm;
			af->tof_ref_valid = true;
		}
		if (tele) {
			say("focus: the lens at %u after %u moves (sharpness %.3f, +%lld ms after move, exp %llu ms)",
			    af->at, af->steps, sharpness, (long long)ms_between(af->moved_at, f->time),
			    (unsigned long long)((uint64_t)f->exposure_lines * f->line_ns / 1000000));
		} else {
			say("focus: the lens at %u after %u moves (sharpness %.3f)", af->at, af->steps, sharpness);
		}
		return;
	}
	}
}

/*
 * The sensor's colour tuning, when the image has one: camera-<name>.isp, made by components/camera/tools/
 * camtuning.py (V3) or camtuning_v6.py (this phone's Parameter Parser V6.0.7 files), from the HyperOS tuned
 * blobs the build pulls off the phone. The two OV50M sensors have the same chip name, so front and ultra are
 * told apart by the kernel's sensor number. A tuning file hot-deployed in the persistent directory is read
 * first; the build's generated copy is the /hakios/fw fallback.
 */
static int
hex_value(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'a' && c <= 'f') {
		return c - 'a' + 10;
	}
	if (c >= 'A' && c <= 'F') {
		return c - 'A' + 10;
	}
	return -1;
}

/*
 * (2027-01-01) The lens's own shading, out of its EEPROM (drivers/board/camera_sm8850.c: hw.sensors.lsc_cal, the
 * streaming lens and its 1772-byte block as hex).  The kernel read the block before this sensor's stream began,
 * so its first frame has it; a changed sensor number or an unreadable block leaves the tuning's shading.
 */
static void
load_unit_lsc(struct isp *isp, const struct hakios_camera_frame *f)
{
	uint8_t block[1772];
	char text[4096], *end;
	size_t len = sizeof(text) - 1;
	unsigned long sensor;
	int error;

	isp_set_unit_lsc(isp, NULL, 0);
	error = sysctlbyname("hw.sensors.lsc_cal", text, &len, NULL, 0);
	if (error != 0) {
		say("the %s's lens shading: hw.sensors.lsc_cal read failed: %s", f->chip, strerror(error));
		return;
	}
	if (len >= sizeof(text)) {
		len = sizeof(text) - 1;
	}
	text[len] = '\0';
	sensor = strtoul(text, &end, 10);
	if (end == text || *end != ' ') {
		say("the %s's lens shading: hw.sensors.lsc_cal malformed: %.60s", f->chip, text);
		return;
	}
	if (sensor != f->sensor) {
		say("the %s's lens shading: hw.sensors.lsc_cal is for sensor %lu, the frame's is %u", f->chip, sensor,
		    f->sensor);
		return;
	}
	{
		const char *h = end + 1;
		size_t n = strcspn(h, "\r\n");

		if (n < 2 * sizeof(block)) {
			say("the %s's lens shading: hw.sensors.lsc_cal has %zu hex digits, expected %zu", f->chip, n,
			    2 * sizeof(block));
			return;
		}
		for (size_t i = 0; i < sizeof(block); i++) {
			int hi = hex_value(h[2 * i]), lo = hex_value(h[2 * i + 1]);

			if (hi < 0 || lo < 0) {
				say("the %s's lens shading: hw.sensors.lsc_cal has a non-hex byte at %zu", f->chip, i);
				return;
			}
			block[i] = (uint8_t)(hi << 4 | lo);
		}
	}
	isp_set_unit_lsc(isp, block, sizeof(block));
	if (isp->unit_lsc_ok) {
		const int at = 4 * ((LSC_H / 2) * LSC_W + LSC_W / 2);

		say("the %s's lens shading from its EEPROM: 884 values; R gain centre %.2f, corner %.2f; B centre %.2f, corner %.2f",
		    f->chip, 1023.0f / isp->unit_lsc[at], 1023.0f / isp->unit_lsc[0], 1023.0f / isp->unit_lsc[at + 3],
		    1023.0f / isp->unit_lsc[3]);
	} else {
		say("the %s's lens shading: its EEPROM block was not valid; the tuning's shading stays", f->chip);
	}
}

/*
 * (2027-01-01) The module's WBInfo calibration, out of its EEPROM (drivers/board/camera_sm8850.c:
 * hw.sensors.wb_cal, the streaming lens, three Q10 values and their Q scale).  HyperOS reads the same block
 * with the module's wbInfoOffset (0x4b) and wbqValue (0x400) and divides each value by wbqValue.  Its AWB also
 * compares this against the tuning project's golden-module WB data, so keep these as the module's calibration
 * rather than treating the three values as a complete white-balance gain from the EEPROM alone.
 */
static void
load_unit_wb(struct isp *isp, const struct hakios_camera_frame *f)
{
	char text[128];
	size_t len = sizeof(text) - 1;
	unsigned long sensor, r, g, b, q;
	int error;

	isp_set_unit_wb(isp, 0, 0, 0, 0);
	error = sysctlbyname("hw.sensors.wb_cal", text, &len, NULL, 0);
	if (error != 0) {
		say("the %s's WBInfo: hw.sensors.wb_cal read failed: %s", f->chip, strerror(error));
		return;
	}
	if (len >= sizeof(text)) {
		len = sizeof(text) - 1;
	}
	text[len] = '\0';
	if (sscanf(text, "%lu %lu %lu %lu %lu", &sensor, &r, &g, &b, &q) != 5) {
		say("the %s's WBInfo: hw.sensors.wb_cal malformed: %.80s", f->chip, text);
		return;
	}
	if (sensor != f->sensor) {
		say("the %s's WBInfo: hw.sensors.wb_cal is for sensor %lu, the frame's is %u", f->chip, sensor,
		    f->sensor);
		return;
	}
	if (r == 0 || g == 0 || b == 0 || q == 0 || r > 65535 || g > 65535 || b > 65535 || q > 65535) {
		say("the %s's WBInfo: hw.sensors.wb_cal is out of range: %lu %lu %lu %lu", f->chip, r, g, b, q);
		return;
	}
	isp_set_unit_wb(isp, (uint16_t)r, (uint16_t)g, (uint16_t)b, (uint16_t)q);
	if (isp->unit_wb_ok) {
		say("the %s's WBInfo from its EEPROM: R %lu G %lu B %lu Q %lu (R/G %.4f, B/G %.4f)", f->chip, r, g, b,
		    q, (double)r / (double)g, (double)b / (double)g);
	} else {
		say("the %s's WBInfo: hw.sensors.wb_cal was not usable", f->chip);
	}
}

static void
load_tuning(struct isp *isp, const struct hakios_camera_frame *f)
{
	char chip[sizeof(f->chip) + 1] = "", name[40], path[160];
	const char *found = NULL;

	for (size_t i = 0; i < sizeof(f->chip) && f->chip[i] != '\0'; i++) {
		chip[i] = (char)tolower((unsigned char)f->chip[i]);
	}
	if (strncasecmp(chip, "ov50m", 5) == 0) {
		snprintf(name, sizeof(name), "ov50m-%s", f->sensor == SENSOR_FRONT ? "front" : "ultra");
	} else {
		snprintf(name, sizeof(name), "%s", chip);
	}
	snprintf(path, sizeof(path), "/private/var/hakios_sapd/camera-%s.isp", name);
	if (isp_load_tuning(isp, path)) {
		found = path;
	} else {
		snprintf(path, sizeof(path), "/hakios/fw/camera-%s.isp", name);
		if (isp_load_tuning(isp, path) || (strcmp(name, chip) != 0 &&
		    (snprintf(path, sizeof(path), "/hakios/fw/camera-%s.isp", chip), isp_load_tuning(isp, path)))) {
			found = path;
		}
	}
	if (found != NULL) {
		say("the %s's colour tuning from %s: %u colour matrices' lights, %u lens shadings'", f->chip, found,
		    isp->tuning->ccm.lights, isp->tuning->lsc.lights);
	} else {
		say("no colour tuning for the %s (%s): a typical colour matrix, no lens shading", chip, path);
		isp_set_ccm(isp, (const float[9]){ 1.70f, -0.55f, -0.15f, -0.25f, 1.55f, -0.30f, 0.00f, -0.60f, 1.60f });
		isp->lsc.on = false;
	}
	load_unit_lsc(isp, f);
	load_unit_wb(isp, f);
}

/* a frame's header as the one its buffer was sized by: whatever the buffer's size and the ISP's reading follow from */
static bool
same_shape(const struct hakios_camera_frame *f, const struct hakios_camera_frame *head)
{
	return f->header_bytes == head->header_bytes && f->sensor == head->sensor && f->format == head->format &&
	    f->width == head->width && f->height == head->height && f->stride == head->stride;
}

/*
 * The kernel's camera has had a fault (EIO): it stays off for the rest of the run (sys/board/camera.h), so no worker is
 * made again -- each would fail at once, at every RequestStreams -- and the graph's start is told so.
 */
static bool kernel_fault;

/* a frame's memory let go: the GPU's (gpu_isp_frame()) is kept for the next frames */
static void
frame_free(uint8_t *buffer)
{
#ifdef HAKIOS_IOS27
	if (gpu_isp_owns(buffer)) {
		return;
	}
#endif
	free(buffer);
}

/* milliseconds since a mach_absolute_time() */
static uint64_t
ms_since(uint64_t then)
{
	static mach_timebase_info_data_t tb;

	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return (mach_absolute_time() - then) * tb.numer / tb.denom / 1000000;
}

/*
 * (12-03) A fault of the kernel's (EIO: a run that ended by itself -- the ultra wide's start that sends nothing, now and
 * then) cleared by a close and an open, the stream's own sensor asked for again: three times a stream. Until now the
 * first fault ended the frames for the rest of the process: the preview black at every open until a reboot (all119).
 * A sensor other than the wide that failed is given up (the wide again).
 */
static bool
reopen_after_fault(struct stream *s, int *device, unsigned *reopens)
{
	struct hakios_camera_command c = { .command = HAKIOS_CAMERA_SENSOR, .b = ~0u };

	if (*reopens >= 3) {
		return false;
	}
	(*reopens)++;
#ifdef HAKIOS_IOS27
	/* (the wide again for now; the zoom asks for the other one again at the next frame -- the 5 s rule gives it up) */
	s->alt = 0;
	s->alt_asked = 0;
#endif
	close(*device);
	usleep(500000);
	*device = open(HAKIOS_CAMERA_DEVICE, O_RDWR);
	if (*device < 0) {
		say("a fault of the kernel's camera, and %s cannot be opened again (%s)", HAKIOS_CAMERA_DEVICE, strerror(errno));
		return false;
	}
	c.a = s->camera->front ? 2 : 1;
	(void)write(*device, &c, sizeof(c));
	say("a fault of the kernel's camera: closed and opened again (%u of 3), the %s asked for", *reopens, s->camera->name);
	return true;
}


/*
 * A lens switch stops the old sensor and waits 0.7-1.6 s for the new sensor to start.  Keep the
 * cached last live frame and render it in this worker thread with a gentle zoom while polling the
 * kernel non-blocking.  The first four frames of the new sensor are processed for AE/AWB but not
 * delivered; the zoom then eases from its current factor back to 1.0 on live frames.
 */
struct zoom_transition {
	bool active;
	uint8_t *data;
	struct isp isp;
	CFDictionaryRef metadata;
	uint64_t started, sequence;
	unsigned frames;
};

static float
zoom_transition_factor(uint64_t elapsed_ms)
{
	return 1.0f + 0.10f * (1.0f - expf(-(float)elapsed_ms / 450.0f));
}

static bool
zoom_transition_render(struct stream *s, struct zoom_transition *tr)
{
	/*
	 * deliver()'s GPU path reads the frame from the address of its header: header and pixels must
	 * be one block.  The cached frame is that block, so write the new time and sequence into its
	 * header in place and hand deliver() the block's own pointer, never a copy on the stack.
	 */
	struct hakios_camera_frame *f;
	struct isp isp;
	const uint8_t *raw;
	uint64_t now;
	bool gave = false;

	if (!tr->active || tr->data == NULL) {
		return false;
	}
	f = (struct hakios_camera_frame *)tr->data;
	now = mach_absolute_time();
	f->time = now;
	f->sequence = tr->sequence++;
	raw = tr->data + f->header_bytes;
	isp = tr->isp;
	isp.zoom *= zoom_transition_factor(ms_since(tr->started));
	pthread_mutex_lock(&s->lock);
	if (s->graph_running) {
		for (int i = 0; i < OUTPUTS; i++) {
			struct output *out = &s->out[i];

			if (out->handler == NULL || out->config == NULL || !(out->enabled || i == 0) ||
			    strcmp(out->name, "StillImage") == 0) {
				continue;
			}
			if (deliver(s, out, &isp, f, raw, tr->metadata)) {
				gave = true;
			}
		}
	}
	pthread_mutex_unlock(&s->lock);
	if (gave) {
		if (tr->frames == 0) {
			say("zoom transition: first cached frame delivered");
		}
		tr->frames++;
	}
	return gave;
}

static bool
zoom_transition_begin(struct stream *s, struct zoom_transition *tr, const struct isp *isp,
    const struct hakios_camera_frame *f, const uint8_t *buffer, size_t bytes, uint32_t target)
{
	if (tr->active || buffer == NULL || bytes < sizeof(*f) || f->header_bytes > bytes) {
		return false;
	}
	tr->data = malloc(bytes);
	if (tr->data == NULL) {
		say("zoom transition: no memory for the cached frame; switching without the animation");
		return false;
	}
	memcpy(tr->data, buffer, bytes);
	tr->isp = *isp;
	tr->started = mach_absolute_time();
	tr->sequence = f->sequence + 1;
	tr->frames = 0;
	tr->metadata = NULL;
	pthread_mutex_lock(&s->metadata_lock);
	if (s->metadata != NULL) {
		tr->metadata = (CFDictionaryRef)CFRetain(s->metadata);
	}
	pthread_mutex_unlock(&s->metadata_lock);
	tr->active = true;
	say("zoom transition: cached frame from sensor %u for sensor %u, zoom %.2f", f->sensor, target, isp->zoom);
	return true;
}

static float
zoom_transition_end(struct zoom_transition *tr)
{
	uint64_t elapsed;
	float factor;

	if (!tr->active) {
		return 1.0f;
	}
	elapsed = ms_since(tr->started);
	factor = zoom_transition_factor(elapsed);
	say("zoom transition: %u frames over %llu ms, returning to live at zoom factor %.3f", tr->frames,
	    (unsigned long long)elapsed, factor);
	free(tr->data);
	tr->data = NULL;
	if (tr->metadata != NULL) {
		CFRelease(tr->metadata);
		tr->metadata = NULL;
	}
	tr->active = false;
	return factor;
}

static void *
worker(void *context)
{
	CMBaseObjectRef o = context;
	struct stream *s = stream_of(o);
	struct hakios_camera_frame head;
	struct isp isp;
	struct isp_stats st;
	uint8_t *buffer = NULL;
	size_t bytes = 0;
	uint32_t tuned_for = ~0u;
	bool switched = false;
	unsigned stale = 0;     /* (another camera's frames since the switch asked at the open) */
	unsigned reopens = 0;   /* (12-03) the device closed and opened again after a fault of the kernel's (see reopen_after_fault) */
	float lux = -1, cct = -1;
	uint64_t taken = 0, work = 0, work_frames = 0;
	uint64_t last_frame_time = 0, frame_interval_sum = 0;
	unsigned frame_interval_count = 0;
	uint64_t head_read_ticks = 0, data_read_ticks = 0;
	unsigned head_read_count = 0, data_read_count = 0;
	double last_ae_ns = 0.0;
	unsigned sensor_frames = 0;
	struct zoom_transition transition = { 0 };
	uint32_t zoom_switch_target = 0, zoom_warmup_left = 0;
	float zoom_settle_from = 1.0f;
	uint64_t zoom_settle_at = 0;
	int dev_flags = -1;
	struct af af = { .wait_override = 0 };
	struct focus_cmdid_echo cmd_echo = { 0 };
	int device = open(HAKIOS_CAMERA_DEVICE, O_RDWR), failures = 0;

	pthread_setname_np("hakios-camera");
	/*
	 * The frame read is a 12 MB copy on this CPU, and the HAL's per-frame work runs on this thread.
	 * At the default QoS it took 29-30 ms a frame on the wide sensor's 60 fps mode (33-34 fps out);
	 * keep the camera worker at the UI's QoS so it runs on the performance cores.
	 */
	(void)pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
	if (device < 0) {
		if (errno == EIO) {
			__atomic_store_n(&kernel_fault, true, __ATOMIC_RELEASE);
		}
		say("no %s (%s): no frames", HAKIOS_CAMERA_DEVICE, strerror(errno));
		/* (the next start takes this one back and makes a worker anew: not taken for one still running) */
		__atomic_store_n(&s->worker_done, true, __ATOMIC_RELEASE);
		return NULL;
	}
	dev_flags = fcntl(device, F_GETFL, 0);
	s->video_recording = false;
	if (s->awb_locked_by_video) {
		s->awb_locked = false;
		s->awb_locked_by_video = false;
	}
	isp_init(&isp);
	af_read_tune(&af);
#ifdef HAKIOS_IOS27
	/*
	 * (2026-12-01) The camera this stream is, told before the first frame: the kernel otherwise starts its LAST sensor
	 * (the front one, after Face ID) at the open, and the switch below came only after ~58 of its frames (2+ s of the
	 * wrong sensor powered up, streamed and powered down before the right one began). The board's numbers: back 1,
	 * front 2 (camera_sm8850.c DARWIN_BACK / DARWIN_FRONT). A board without one answers ENODEV: the switch below stays.
	 */
	{
		struct hakios_camera_command c = { .command = HAKIOS_CAMERA_SENSOR, .a = s->camera->front ? 2 : s->alt ? s->alt : 1,
			.b = ~0u };

		if (write(device, &c, sizeof(c)) == (ssize_t)sizeof(c)) {
			say("the %s asked for at the open (before the kernel's last sensor starts)", s->camera->name);
			/*
			 * (all63 12-01: asked again at the first frame of the other camera -- the frames already on their way --
			 * the kernel was switched twice in a row and the front camera gave no frame at all. The switch below
			 * now only if the other camera's frames go on: ~2 s of them)
			 */
			switched = true;
		}
	}
#endif
#ifdef HAKIOS_IOS27

#endif
	while (__atomic_load_n(&s->running, __ATOMIC_ACQUIRE) && failures < 5) {
		ssize_t n;
		bool hold_live = false;

#ifdef HAKIOS_IOS27
		/* (12-03) another back sensor asked for and no frame of it in 5 s: given up, the wide again (see alt_failed) */
		if (s->alt != 0 && s->alt_asked != 0 && ms_since(s->alt_asked) > 5000) {
			struct hakios_camera_command sw = { .command = HAKIOS_CAMERA_SENSOR, .a = 1, .b = ~0u };

			alt_failed |= 1u << s->alt;
			say("the %s gave no frame in 5 s: given up, the wide again (kernel sensor 1)", alt_name(s->alt));
			s->alt = 0;
			s->alt_asked = 0;
			switched = true;
			stale = 0;
			(void)write(device, &sw, sizeof(sw));
		}
#endif
		if (transition.active && ms_since(transition.started) >= 2500) {
			(void)zoom_transition_end(&transition);
			if (dev_flags >= 0) {
				(void)fcntl(device, F_SETFL, dev_flags);
			}
			say("zoom transition: sensor %u did not arrive in 2.5 s; live frames continue", zoom_switch_target);
			zoom_switch_target = 0;
			zoom_warmup_left = 0;
		}

		if (buffer == NULL) {
			uint64_t read_began = mach_absolute_time();

			n = read(device, &head, sizeof(head));
			head_read_ticks += mach_absolute_time() - read_began;
			head_read_count++;
			if (n != (ssize_t)sizeof(head)) {
				failures += n < 0 && errno == EAGAIN ? 0 : 1;
				if (n < 0 && errno == EIO) {
					if (reopen_after_fault(s, &device, &reopens)) {
						switched = true;
						stale = 0;
						failures = 0;
						continue;
					}
					say("the kernel's camera has had a fault: no frames");
					__atomic_store_n(&kernel_fault, true, __ATOMIC_RELEASE);
					break;
				}
				continue;
			}
			if (head.sensor != stream_sensor(s, &head)) {
				/* another camera's frames (the kernel's last sensor): changed, and the next ones are this one's */
				if (!switched || ++stale == 60) {
					struct hakios_camera_command c = { .command = HAKIOS_CAMERA_SENSOR, .a = stream_sensor(s, &head), .b = ~0u };

					switched = true;
					say("the kernel's frames are camera %u's: to %u, the %s", head.sensor, c.a, s->camera->name);
					(void)write(device, &c, sizeof(c));
				}
				continue;
			}
			/*
			 * (a header that no buffer is to be sized from, or whose frame the ISP would read past the end of: anything
			 * but RAW10, too small, or lines too short for their pixels -- any stride of at least the width was taken
			 * here, where RAW10 takes five bytes for four pixels)
			 */
			/* (ispcam1) or the kernel ISP's NV12 (format 2: frame_is_nv12), its CbCr lines after its Y lines */
			if (head.header_bytes < sizeof(head) || head.header_bytes > 4096 || !(isp_frame_readable(&head) || frame_is_nv12(&head)) ||
			    (uint64_t)head.stride * head.height > (64u << 20)) {
				failures++;
				continue;
			}
			bytes = head.header_bytes + frame_bytes(&head);
#ifdef HAKIOS_IOS27
			/*
			 * (2026-12-01) the processor's own memory, not the GPU's: all64 read the frame into a Metal buffer's memory,
			 * which is uncached for the processor, and the exposure, white balance and focus reading it made the preview
			 * ~3 frames a second. gpu_isp_render() copies the frame over (writes to it are quick).
			 */
			buffer = malloc(bytes);
#else
			buffer = malloc(bytes);
#endif
			if (buffer == NULL) {
				say("no memory for a frame of %zu bytes", bytes);
				break;
			}
			say("frames of %ux%u %s from the kernel (the %s)", head.width, head.height,
			    frame_is_nv12(&head) ? (head.black >= 16 ? "NV12 video range, the kernel ISP's" : "NV12 full range, the kernel ISP's") :
			    "RAW10", s->camera->name);
			continue;
		}
		{
			uint64_t read_began = mach_absolute_time();

			n = read(device, buffer, bytes);
			data_read_ticks += mach_absolute_time() - read_began;
			data_read_count++;
		}

		const struct hakios_camera_frame *f = (const void *)buffer;

		/*
		 * (each frame the shape the buffer was sized for: a sensor or mode changed meanwhile -- another opener's
		 * HAKIOS_CAMERA_SENSOR -- would have the ISP read past the buffer's end. Back to the header, sized anew.
		 * A smaller frame comes as a short read, its header whole: that is a change of shape too, not a failure --
		 * five of them in a row ended the frames for good)
		 */
		if (n >= (ssize_t)sizeof(head) && !same_shape(f, &head)) {
			say("the kernel's frames changed shape (%ux%u, camera %u): sized again", f->width, f->height, f->sensor);
			frame_free(buffer);
			buffer = NULL;
			continue;
		}
		if (n != (ssize_t)bytes) {
			if (n < 0 && errno == EAGAIN && transition.active) {
				(void)zoom_transition_render(s, &transition);
				usleep(16000);
				continue;
			}
			if (n < 0 && errno == EIO && reopen_after_fault(s, &device, &reopens)) {
				frame_free(buffer);
				buffer = NULL;
				switched = true;
				stale = 0;
				failures = 0;
				continue;
			}
			if (n < 0 && errno == EIO) {
				say("the kernel's camera has had a fault: no more frames");
				__atomic_store_n(&kernel_fault, true, __ATOMIC_RELEASE);
				break;
			}
			failures += n < 0 && errno == EAGAIN ? 0 : 1;
			continue;
		}
		failures = 0;
		if (zoom_switch_target != 0) {
			if (f->sensor != zoom_switch_target) {
				/* old sensor still finishing: keep the cached picture zooming while it is drained */
				(void)zoom_transition_render(s, &transition);
				usleep(16000);
				continue;
			}
			if (zoom_warmup_left > 0) {
				/* warm-up frames from the new sensor: AE/AWB learn from them, but they are not shown */
				zoom_warmup_left--;
				hold_live = true;
				if (zoom_warmup_left == 0) {
					say("zoom switch: sensor %u warm-up done, its next frame is live", f->sensor);
				}
			} else {
				float factor = zoom_transition_end(&transition);

				if (dev_flags >= 0) {
					(void)fcntl(device, F_SETFL, dev_flags);
				}
				if (factor > 1.001f) {
					zoom_settle_from = factor;
					zoom_settle_at = mach_absolute_time();
				}
				zoom_switch_target = 0;
			}
		}

#ifdef HAKIOS_IOS27
		/*
		 * (12-03) the back camera's sensor by the zoom: the ultra wide below the wide's whole frame. The switch is asked at
		 * once; this sensor's frames go on being shown (cropped as well as they can be) until the other's come, and the
		 * header path above lets the old one's be (stale counts from here, as after the switch at the open).
		 */
		if (!s->camera->front) {
			uint32_t want = alt_for_zoom(s->alt, s->zoom);

			/*
			 * (2026-12-30) Camera.app asks for ZoomFactor 1.0 (the ultra wide) at the open and for 2.0 (the wide
			 * it actually starts on) once the first picture arrives.  Switching on the first started the ultra
			 * wide and then the wide again: two extra sensor starts, ~2 s.  The gap between those two requests
			 * was 23 ms on one open and 321 ms on another after the faster sensor start, so the first request
			 * gets 1000 ms to be superseded; once that startup request is settled, real 0.5x taps only wait
			 * 150 ms.  The app's own ZoomFactor is left alone, so its zoom label stays in step with the lens.
			 */
			if (want == SENSOR_ULTRA && s->alt == 0) {
				unsigned wait = s->alt_ultra_settled ? 150 : 1000;

				if (s->alt_ultra_since == 0) {
					s->alt_ultra_since = mach_absolute_time();
				}
				if (ms_since(s->alt_ultra_since) < wait) {
					want = 0;
				} else {
					s->alt_ultra_settled = true;
				}
			} else {
				s->alt_ultra_since = 0;
			}
			if (s->alt != 0 && f->sensor == s->alt && s->alt_asked != 0) {
				say("the %s's first frame, %llu ms after it was asked for", alt_name(s->alt),
				    (unsigned long long)ms_since(s->alt_asked));
				s->alt_asked = 0;
			}
			if (want != s->alt) {
				struct hakios_camera_command sw = { .command = HAKIOS_CAMERA_SENSOR, .a = want ? want : f->darwin_back, .b = ~0u };

				s->alt = want;
				s->alt_asked = want ? mach_absolute_time() : 0;
				switched = true;
				stale = 0;
				say("zoom %.2fx: to the %s (kernel sensor %u)", s->zoom, alt_name(want), sw.a);
				(void)write(device, &sw, sizeof(sw));
				if (sw.a != f->sensor) {
					zoom_switch_target = sw.a;
					zoom_warmup_left = 4;
				}
			}
		}
#endif

		const uint8_t *raw = buffer + f->header_bytes;
		struct hakios_camera_command c;

		uint64_t work_began = mach_absolute_time();

		/* (ispcam1) an NV12 frame is the kernel ISP's finished picture: no measuring, white balance or exposure of ours */
		const bool nv12 = frame_is_nv12(f);

		if (f->sensor != tuned_for) {
			uint32_t previous_sensor = tuned_for;

			tuned_for = f->sensor;
			load_tuning(&isp, f);
			/*
			 * (12-03: another sensor -- the ultra wide and back -- its lens where the kernel puts it, the search anew)
			 * AWB and AE state are per sensor too: carrying the last lens's gains, reference light, digital gain or
			 * AE wait count across a switch gave the new lens the old lens's colour and exposure for the first second.
			 * The equivalent exposure is still handed to the new lens as the seed of its first AE command so its
			 * dark-scene kernel defaults do not flash; the adaptive AE starts afresh from there.
			 */
			isp.wb[0] = isp.wb[1] = isp.wb[2] = 1;
			isp.wb_started = false;
			isp.wb_sequence = 0;
			isp.wb_to[0] = isp.wb_to[1] = 0;
			isp.wb_neutral = 0;
			if (s->awb_locked) {
				s->awb_locked = false;
				say("awb: unlocked for a sensor change");
			}
			s->awb_locked_by_video = false;
			isp.wb_locked = false;
			isp.digital = 1;
			isp.asked = false;
			isp.asked_wait = 0;
			isp.ae_frames = 0;
			lux = -1;
			cct = -1;
			memset(&af, 0, sizeof(af));
			af.wait_override = 0;
			af_read_tune(&af);
			last_frame_time = 0;
			frame_interval_sum = 0;
			frame_interval_count = 0;
			isp.ae_handoff_ns = last_ae_ns * ae_sensor_sensitivity(f->sensor) /
			    ae_sensor_sensitivity(previous_sensor);
			if (last_ae_ns > 0.0) {
				say("ae: lens handoff %.2f ms from sensor %u to %u, equivalent %.2f ms",
				    last_ae_ns / 1e6, previous_sensor, f->sensor, isp.ae_handoff_ns / 1e6);
			}
			last_ae_ns = 0.0;
			sensor_frames = 0;
		}
		/*
		 * The tuning is loaded before measuring now.  Otherwise the first frame's AWB used the
		 * fallback tint/colour temperature (2.22 / 2.11 here, 5643 K) and only later walked to
		 * the tuning's reference line (1.91 / 2.22, 4233 K), a visible colour shift while opening.
		 * Enable LSC before the cell statistics too so the first AWB sees the same corners as the
		 * rendered frame.  The CCT is refined immediately after AWB and the final CCM applied below.
		 */
		lux = lux < 0 ? lux_index(&isp, f) : lux * 0.9f + lux_index(&isp, f) * 0.1f;
		if (!nv12 && isp.tuning != NULL) {
			isp_tune(&isp, lux, cct < 0 ? 5000.0f : cct);
		}
		isp.wb_locked = s->awb_locked;
		if (nv12) {
			nv12_measure(f, raw, &st);
			if (!s->awb_locked) {
				nv12_awb(f, raw);
			}
		} else {
			isp_measure(&isp, f, raw, &st);
			isp_awb(&isp, f, &st);
		}
		/*
		 * Slowly, a second or so: the colour temperature is guessed from the white balance, the tuning it
		 * picks changes what the white balance sees, and the colour matrix makes every swing of it plain.
		 */
		cct = cct < 0 ? colour_temperature(&isp) : cct * 0.97f + colour_temperature(&isp) * 0.03f;
		isp_tune(&isp, lux, cct);
		isp.asked_zoom = s->zoom;
#ifdef HAKIOS_IOS27
		isp.zoom = s->camera->front ? s->zoom : f->sensor == SENSOR_ULTRA ? fmaxf(1.0f, s->zoom * ULTRA_TO_WIDE / BACK_BASE_ZOOM) :
		    f->sensor == SENSOR_TELE ? fmaxf(1.0f, s->zoom / (BACK_BASE_ZOOM * WIDE_TO_TELE)) : fmaxf(1.0f, s->zoom / BACK_BASE_ZOOM);
#else
		isp.zoom = s->camera->front ? s->zoom : fmaxf(1.0f, s->zoom / BACK_BASE_ZOOM);
#endif
		if (zoom_settle_from > 1.001f) {
			uint64_t elapsed = ms_since(zoom_settle_at);

			if (elapsed >= 220) {
				zoom_settle_from = 1.0f;
			} else {
				float t = (float)elapsed / 220.0f, ease = t * t * (3.0f - 2.0f * t);

				isp.zoom *= zoom_settle_from + (1.0f - zoom_settle_from) * ease;
			}
		}
		isp.turned = f->upside_down;
		isp.exposure_bias = s->exposure_bias;
		isp.ae_locked = s->ae_locked;
		isp.ae_max_gain = s->ae_max_gain;
		/*
		 * (2027-01-01) HyperOS's telephoto AEC arrangement (mode 1, the base photo mode) allows a
		 * total exposure gain of 360x; the sensor's analog ceiling here is 16x, so the telephoto may
		 * ask AE for up to 22.5x digital gain after that.  The other three sensors already reach
		 * about 256x with their 62-64x analog ceiling and the existing 4x digital cap.
		 */
		isp.digital_max = f->sensor == SENSOR_TELE ? 22.5f : 4.0f;
		if (f->sensor == SENSOR_TELE) {
			static bool said_tele_digital;

			if (!said_tele_digital) {
				said_tele_digital = true;
				say("ae: the telephoto's digital gain may reach 22.5x (16x analog x 22.5 = HyperOS's 360x)");
			}
		}
		isp.chroma_nr = s->chroma_nr;
		isp.temporal_nr = s->temporal_nr;
		isp.meter_center = s->meter_center;
		/*
		 * The wide sensor runs 60 fps for the back Video-FES-60 format (index 3, 1080p/720p60).
		 * The 4K formats need two full GPU renders a frame, which do not fit a 60 fps budget, so
		 * they stay at 30 fps as before; only the FES format releases the kernel's 3300-line floor.
		 */
		isp.fps_max = s->max_fps > 0 ? (uint32_t)(s->max_fps + 0.5) : 0;
		if (isp.fps_max > 30 && s->format_index != 3) {
			isp.fps_max = 30;
		}
		isp.denoise = !nv12 && s->chroma_nr ? hyperos_denoise_strength(f) : 0.0f;
		if (!nv12 && isp_ae(&isp, f, &st, &c)) {
			(void)write(device, &c, sizeof(c));
		}
		if (f->line_ns > 0 && f->gain_unity > 0) {
			last_ae_ns = (double)f->exposure_lines * f->line_ns * f->gain / f->gain_unity * isp.digital;
		}
		sensor_frames++;
		if (sensor_frames <= 6) {
			say("ae: sensor %u frame %u: exposure %.2f ms, gain %.2fx, levels %.0f %.0f %.0f", f->sensor, sensor_frames,
			    f->exposure_lines * (double)f->line_ns / 1e6, (double)f->gain / f->gain_unity,
			    st.mean[0], st.mean[1], st.mean[2]);
		}
		if (s->af_now) {
			s->af_now = false;
			/*
			 * (2026-12-30) At once, from the next frame, but by the climb: a tap's full-travel sweep took 3.3 s
			 * plus 0.7 s of fine search on the tele, where the climb around the lens's present position took
			 * 1.6-2.1 s.  The AF window has already been updated, so the climb measures the tapped subject.
			 */
			af.state = AF_STEADY;
			af.now = true;
			af.sweep = false;
		}
		int64_t focus_cmdid = s->focus_cmdid;
		s->focus_cmdid = 0;
		if (s->af_locked && s->af_lock_timeout_ms != 0 &&
		    ms_between(s->af_locked_at, mach_absolute_time()) >= (int64_t)s->af_lock_timeout_ms) {
			s->af_locked = false;
			s->af_lock_timeout_ms = 0;
			say("focus: LockTimeout expired; automatic focus resumes");
		}
		af_frame(device, &af, f, raw, s->af_window, s->af_locked);
		s->frames++;
		if (s->frames == 1) {
			s->first_frame_at = mach_absolute_time();
		}
		if (!s->alt_ultra_settled && s->first_frame_at != 0 && ms_since(s->first_frame_at) >= 2000) {
			/*
			 * (12-31) The app's opening 1.0 -> 2.0 ZoomFactor sequence is over once the preview has
			 * run for two seconds.  Camera.app's injection suppresses that first 1.0, so before this
			 * the first real 0.5x tap paid the 1000 ms startup debounce even though the preview was
			 * already up.  After this mark, a 0.5x request waits only the short sensor-switch debounce.
			 */
			s->alt_ultra_settled = true;
		}
		taken++;
		if (last_frame_time != 0 && f->time > last_frame_time) {
			frame_interval_sum += f->time - last_frame_time;
			frame_interval_count++;
		}
		last_frame_time = f->time;

		const bool af_searching = af.state == AF_TOF_MOVE || af.state == AF_CLIMB || af.state == AF_SWEEP ||
		    af.state == AF_FINE_SEARCH || af.state == AF_SETTLE;
		int af_status = f->focus == HAKIOS_CAMERA_NO_FOCUS ? -1 : (af_searching ? 2 : 4);
		bool af_stable = af.state == AF_WATCH && af.unlike == 0;
		focus_cmdid = focus_cmdid_echo_frame(&cmd_echo, focus_cmdid, af_searching);
		CFDictionaryRef metadata = frame_metadata(&isp, f, &st, s->port, af_status, s->af_locked && af_stable, af_stable,
		    af.at, focus_cmdid);

		/*
		 * Only once the graph has started the stream. Its PixelBufferHandler blocks hand the buffer
		 * to multiStreamCameraSourceNode_sendBufferToBufferServicingThread, which reaches into the
		 * source node's innards: called before the graph is started (or after it has been torn down)
		 * it walks a pointer that is not there yet and mediaserverd dies of SIGSEGV. The frames
		 * before that are read and thrown away, which is also what settles the exposure.
		 */
		if (metadata != NULL) {
			pthread_mutex_lock(&s->metadata_lock);
			if (s->metadata != NULL) {
				CFRelease(s->metadata);
			}
			s->metadata = CFRetain(metadata);
			pthread_mutex_unlock(&s->metadata_lock);
		}
		if (!hold_live) {
		pthread_mutex_lock(&s->lock);
		if (s->flash_on && s->stills_wanted == 0) {
			flash_level_set(s, 0.0f);
			s->flash_on = false;
		}
		for (int i = 0; s->graph_running && i < OUTPUTS; i++) {
			struct output *out = &s->out[i];

			/*
			 * The scalers' outputs are the moving picture and are given every frame. The still image
			 * output is the whole sensor (4032x3024) and is the photograph: a frame goes to it only
			 * when the graph has asked for one, which is not something to make thirty times a second.
			 */
			bool still = strcmp(out->name, "StillImage") == 0;

			if (out->handler == NULL || out->config == NULL || !(out->enabled || i == 0)) {
				continue;
			}
			if (still && s->stills_wanted == 0) {
				continue;
			}
			if (still && s->flash_on) {
				if (s->flash_wait > 0) {
					s->flash_wait--;
					continue;
				}
				flash_level_set(s, 0.0f);
				s->flash_on = false;
				say("stream: still flash off, this is the exposure");
			}
			/* (a photograph is given only when it went: one asked for and dropped -- no buffer free -- is asked for still) */
			if (!deliver(s, out, &isp, f, raw, metadata)) {
				still = false;
			}
			if (still) {
				s->stills_wanted--;
				say("the photograph is given (%llu so far)", (unsigned long long)++s->stills_given);
			}
		}
		pthread_mutex_unlock(&s->lock);
		}
		if (metadata != NULL) {
			CFRelease(metadata);
		}
		/* (popsicle, 2026-11-25) the white balance's way and the time a frame takes here, for the first frames and every 30th */
		work += mach_absolute_time() - work_began;
		work_frames++;
		if (taken <= 5 || taken == 10 || taken == 20 || taken % 30 == 0) {
			static mach_timebase_info_data_t tb;

			if (tb.denom == 0) {
				mach_timebase_info(&tb);
			}
			{
				uint64_t avg_ticks = frame_interval_count ? frame_interval_sum / frame_interval_count : 0;
				double between_frame_ms = (double)avg_ticks * tb.numer / tb.denom / 1e6;
				double sensor_fps = f->frame_lines && f->line_ns ? 1e9 / ((double)f->frame_lines * f->line_ns) : 0;
				double head_read_ms = (double)head_read_ticks / (head_read_count ? head_read_count : 1) * tb.numer / tb.denom / 1e6;
				double data_read_ms = (double)data_read_ticks / (data_read_count ? data_read_count : 1) * tb.numer / tb.denom / 1e6;

				say("awb: the %s's frame %llu (%llu taken): gains R %.2f B %.2f%s on their way to %.2f %.2f (grey world %.2f %.2f of %u %%, nearly "
				    "grey %.2f %.2f of %u %%, weight %.2f); levels %.0f %.0f %.0f; %.0f ms of work a frame; sensor %.1f fps (%u lines x %u ns), "
				    "%.2f ms between frames; read %.1f ms head (%u), %.1f ms data (%u)", s->camera->name, f->sequence, taken, isp.wb[0], isp.wb[2],
				    s->awb_locked ? " (AWB locked)" : "", isp.wb_to[0], isp.wb_to[1], st.grey[0] > 0 ? 1 / st.grey[0] : 0,
				    st.grey[1] > 0 ? 1 / st.grey[1] : 0, st.cells ? (unsigned)(st.grey_cells * 100ull / st.cells) : 0,
				    st.neutral[0] > 0 ? 1 / st.neutral[0] : 0, st.neutral[1] > 0 ? 1 / st.neutral[1] : 0,
				    st.cells ? (unsigned)(st.neutral_cells * 100ull / st.cells) : 0, isp.wb_neutral, st.mean[0], st.mean[1], st.mean[2],
				    (double)(work / work_frames) * tb.numer / tb.denom / 1e6, sensor_fps, f->frame_lines, f->line_ns, between_frame_ms,
				    head_read_ms, head_read_count, data_read_ms, data_read_count);
			}
			work = work_frames = 0;
			frame_interval_sum = 0;
			frame_interval_count = 0;
			head_read_ticks = data_read_ticks = 0;
			head_read_count = data_read_count = 0;
		}
		if (s->frames == 1 || s->frames % 300 == 0) {
			say("frame %llu: exposure %.1f ms, gain %.1fx, digital %.2fx, green %.0f above black; bias %+.2f EV%s; "
			    "white balance R %.2f B %.2f%s, lux index %.0f, about %.0f K", f->sequence,
			    f->exposure_lines * (double)f->line_ns / 1e6, (double)f->gain / f->gain_unity, isp.digital, st.mean[1],
			    s->exposure_bias, s->ae_locked ? " (AE locked)" : "", isp.wb[0], isp.wb[2],
			    s->awb_locked ? " (AWB locked)" : "", lux, cct);
		}
		if (zoom_switch_target != 0 && !transition.active && f->sensor != zoom_switch_target) {
			if (!s->graph_running || !zoom_transition_begin(s, &transition, &isp, f, buffer, bytes, zoom_switch_target)) {
				zoom_switch_target = 0;
				zoom_warmup_left = 0;
			} else if (dev_flags >= 0) {
				(void)fcntl(device, F_SETFL, dev_flags | O_NONBLOCK);
			}
		} else if (transition.active && hold_live) {
			(void)zoom_transition_render(s, &transition);
			usleep(16000);
		}
	}
	if (transition.active) {
		(void)zoom_transition_end(&transition);
		if (dev_flags >= 0) {
			(void)fcntl(device, F_SETFL, dev_flags);
		}
	}
	frame_free(buffer);
	close(device);
	if (isp.tuning != NULL) {
		/* (isp_load_tuning()'s: else a start of the camera's -- a turn to the other one -- leaves a tuning behind each time) */
		free(isp.tuning->file);
		free(isp.tuning);
	}
	say("the frames stopped (%llu)", s->frames);
	/* (ended by itself -- faults, reads that kept failing -- or asked to: either way ended, so a start starts it again) */
	__atomic_store_n(&s->worker_done, true, __ATOMIC_RELEASE);
	return NULL;
}

/*
 * Reading frames from the kernel and giving them to the graph are two things: the first begins when
 * the capture graph reserves the stream (`graph` false, from the device's RequestStreams: the sensor
 * takes a moment to settle and the exposure longer), the second only when the graph starts the
 * stream itself (`graph` true, the FigCaptureStream start method).
 */
static CMBaseObjectRef all_streams[2];  /* the device's, back and front */
/*
 * The starts and stops of both streams, one at a time, each whole: they come from the capture graph's threads,
 * the device's RequestStreams and the streams' finalizing, and a start stops the other stream's frames. Two at
 * once, each reading "running" before the other had written it, could make two workers of a stream (one of them
 * never joined, reading frames into a stream freed under it) or join one twice. The workers never take it: a stop
 * waits for its worker with it held. Also all_streams[] is changed only under it.
 */
static pthread_mutex_t run_lock = PTHREAD_MUTEX_INITIALIZER;
static void stream_stop_locked(CMBaseObjectRef o);

static OSStatus
stream_begin(CMBaseObjectRef o, bool graph)
{
	struct stream *s = stream_of(o);
	OSStatus status = 0;

	pthread_mutex_lock(&run_lock);
	if (graph) {
		pthread_mutex_lock(&s->lock);
		s->graph_running = true;
		pthread_mutex_unlock(&s->lock);
		say("stream: the graph starts the stream (format %d)", s->format_index);
	}
	if (s->worker_started && !__atomic_load_n(&s->worker_done, __ATOMIC_ACQUIRE)) {
		pthread_mutex_unlock(&run_lock);
		return 0;               /* (its frames are coming) */
	}
	if (__atomic_load_n(&kernel_fault, __ATOMIC_ACQUIRE)) {
		static bool said;

		if (s->worker_started) {
			pthread_join(s->worker, NULL);
			s->worker_started = false;
		}
		if (!said) {
			said = true;
			say("stream: the kernel's camera has had a fault: no frames for the rest of the run");
		}
		pthread_mutex_unlock(&run_lock);
		return ERR_NOT_AVAILABLE;
	}
	/* one camera at a time: the kernel gives one sensor's frames (the other stream's worker stopped first) */
	for (int i = 0; i < 2; i++) {
		struct stream *other = all_streams[i] != NULL && all_streams[i] != o ? stream_of(all_streams[i]) : NULL;

		if (other != NULL && other->worker_started && !__atomic_load_n(&other->worker_done, __ATOMIC_ACQUIRE)) {
			say("stream: the %s's frames stop for the %s's", other->camera->name, s->camera->name);
			stream_stop_locked(all_streams[i]);
		}
	}
	if (s->worker_started) {
		/* (a worker that ended by itself: taken back before the next is made) */
		pthread_join(s->worker, NULL);
		s->worker_started = false;
	}
	__atomic_store_n(&s->running, true, __ATOMIC_RELEASE);
	__atomic_store_n(&s->worker_done, false, __ATOMIC_RELEASE);
	s->frames = 0;
	s->first_frame_at = 0;
	say("stream: frames begin (format %d)", s->format_index);
	if (pthread_create(&s->worker, NULL, worker, o) != 0) {
		__atomic_store_n(&s->running, false, __ATOMIC_RELEASE);
		status = ERR_UNSUPPORTED;
	} else {
		s->worker_started = true;
	}
	pthread_mutex_unlock(&run_lock);
	return status;
}

static OSStatus
stream_start(CMBaseObjectRef o)
{
	struct stream *s = stream_of(o);

	/* (2026-12-30) each time the capture graph starts, an ultra-wide request is user intent only
	 * after the app's opening ZoomFactor 1.0 -> 2.0 sequence has had time to finish. */
	s->alt_ultra_since = 0;
	s->alt_ultra_settled = false;
	s->first_frame_at = 0;
	return stream_begin(o, true);
}

/* a stop, with run_lock held (by a stop, or by a start stopping the other stream's frames) */
static void
stream_stop_locked(CMBaseObjectRef o)
{
	struct stream *s = stream_of(o);

	say("stream: stop (%llu frames, %llu pictures given)", (unsigned long long)s->frames,
	    (unsigned long long)s->out[0].delivered);
	/* (2026-12-30) the next opening gets the long first ultra-wide de-bounce again */
	s->alt_ultra_since = 0;
	s->alt_ultra_settled = false;
	s->first_frame_at = 0;
	pthread_mutex_lock(&s->lock);
	s->graph_running = false;
	for (int i = 0; i < OUTPUTS; i++) {
		let_go(&s->out[i]);
	}
	pthread_mutex_unlock(&s->lock);
	__atomic_store_n(&s->running, false, __ATOMIC_RELEASE);
	if (s->worker_started) {
		pthread_join(s->worker, NULL);
		s->worker_started = false;
	}
}

static OSStatus
stream_stop(CMBaseObjectRef o)
{
	pthread_mutex_lock(&run_lock);
	stream_stop_locked(o);
	pthread_mutex_unlock(&run_lock);
	return 0;
}

static void
add_absent(const void *key, const void *value, void *context)
{
	if (!CFDictionaryContainsKey(context, key)) {
		CFDictionarySetValue(context, key, value);
	}
}

/*
 * The frame's metadata into the sample buffer the graph made of our pixel buffer: the pixel buffer's
 * own dictionary (deliver()), the same object, else the last frame's; whatever the graph has put in a
 * dictionary of the sample buffer's already stays as it is.
 */
static OSStatus
stream_add_attachments(CMBaseObjectRef o, CMSampleBufferRef sbuf, CFDictionaryRef options)
{
	struct stream *s = stream_of(o);
	static bool said;
	CVImageBufferRef image = sbuf != NULL ? CMSampleBufferGetImageBuffer(sbuf) : NULL;
	CFTypeRef ours = image != NULL && md_attachment != NULL ? CVBufferGetAttachment(image, md_attachment, NULL) : NULL, theirs;
	CFMutableDictionaryRef m;

	if (!said) {
		said = true;
		say("stream: AddAttachmentsToSampleBuffer (options %s): the frames' metadata %s", options ? "given" : "none",
		    md_attachment != NULL ? "attached" : "NOT THERE");
	}
	if (md_attachment == NULL || sbuf == NULL) {
		return 0;
	}
	if (ours != NULL && CFGetTypeID(ours) == CFDictionaryGetTypeID()) {
		CFRetain(ours);
	} else {
		pthread_mutex_lock(&s->metadata_lock);
		ours = s->metadata != NULL ? CFDictionaryCreateMutableCopy(NULL, 0, s->metadata) : NULL;
		pthread_mutex_unlock(&s->metadata_lock);
	}
	if (ours == NULL) {
		return 0;
	}
	theirs = CMGetAttachment(sbuf, md_attachment, NULL);
	if (theirs == ours) {
		CFRelease(ours);
		return 0;
	}
	if (theirs != NULL && CFGetTypeID(theirs) == CFDictionaryGetTypeID()) {
		m = CFDictionaryCreateMutableCopy(NULL, 0, theirs);
		CFDictionaryApplyFunction(ours, add_absent, m);
	} else {
		m = (CFMutableDictionaryRef)CFRetain(ours);
	}
	CMSetAttachment(sbuf, md_attachment, m, kCMAttachmentMode_ShouldPropagate);
	CFRelease(m);
	CFRelease(ours);
	return 0;
}

static OSStatus
stream_invalidate(CMBaseObjectRef o)
{
	(void)stream_stop(o);
	return 0;
}

static void
stream_finalize(CMBaseObjectRef o)
{
	struct stream *s = stream_of(o);

	/* (stopped and out of the streams' list in one go: the other stream's next start would look at it after it is freed) */
	pthread_mutex_lock(&run_lock);
	stream_stop_locked(o);
	for (int i = 0; i < 2; i++) {
		if (all_streams[i] == o) {
			all_streams[i] = NULL;
		}
	}
	pthread_mutex_unlock(&run_lock);
	for (int i = 0; i < OUTPUTS; i++) {
		if (s->out[i].config) {
			CFRelease(s->out[i].config);
		}
		if (s->out[i].handler) {
			CFRelease(s->out[i].handler);
		}
	}
	if (s->formats) {
		CFRelease(s->formats);
	}
	if (s->supported) {
		CFRelease(s->supported);
	}
	if (s->colour_info) {
		CFRelease(s->colour_info);
	}
	if (s->metadata) {
		CFRelease(s->metadata);
	}
	if (s->torch >= 0) {
		close(s->torch);
	}
	if (s->flash >= 0) {
		if (s->flash_on) {
			flash_level_set(s, 0.0f);
			s->flash_on = false;
		}
		close(s->flash);
	}
}

static CFStringRef
stream_description(CMBaseObjectRef o)
{
	(void)o;
	return CFRetain(CFSTR("<HakiosCaptureStream: the wide camera>"));
}

static const struct base_class stream_base = {
	1, sizeof(struct stream), NULL, stream_invalidate, stream_finalize, stream_description, stream_copy_property, stream_set_property,
	NULL, NULL, NULL
};
static const struct stream_class stream_derived = { 2, stream_start, stream_stop, stream_add_attachments };
static const struct vtable stream_vtable = { NULL, &stream_base, &stream_derived };

static CMBaseObjectRef
stream_create(CFAllocatorRef allocator, const struct camera *camera, CFStringRef port)
{
	CMBaseObjectRef o = NULL;
	struct stream *s;

	if (derived_create(allocator, &stream_vtable, stream_class_id(), &o) != 0 || o == NULL) {
		say("the stream cannot be made");
		return NULL;
	}
	s = stream_of(o);
	memset(s, 0, sizeof(*s));
	pthread_mutex_init(&s->lock, NULL);
	pthread_mutex_init(&s->metadata_lock, NULL);
	s->torch = -1;
	s->flash = -1;
	s->min_fps = 2;
	s->zoom = camera->front ? 1.0f : BACK_BASE_ZOOM;      /* (the back opens at its 1x wide frame) */
	s->af_window[0] = s->af_window[1] = 0.3f;
	s->af_window[2] = s->af_window[3] = 0.7f;
	s->max_fps = 30;
	s->camera = camera;
	s->port = port;
	for (int i = 0; i < OUTPUTS; i++) {
		s->out[i].name = output_names[i];
	}

	CFDictionaryRef f[FORMATS];
	int n = 0;

	for (; n < FORMATS && camera->formats[n].width != 0; n++) {
		f[n] = format(&camera->formats[n], false, camera->fov);
	}
	s->formats = CFArrayCreate(NULL, (const void **)f, n, &kCFTypeArrayCallBacks);
	s->supported = supported(stream_props, sizeof(stream_props) / sizeof(stream_props[0]));
	for (int i = 0; i < n; i++) {
		CFRelease(f[i]);
	}
	return o;
}

/* ---- the device ------------------------------------------------------------------------------------- */

struct device {
	CFArrayRef      streams;
	CFDictionaryRef supported;
};

static OSStatus
device_copy_property(CMBaseObjectRef o, CFStringRef key, CFAllocatorRef allocator, void *out)
{
	struct device *d = derived_storage(o);
	CFTypeRef value = NULL;

	(void)allocator;
	if (key_is(key, "StreamArray")) {
		value = CFRetain(d->streams);
	} else if (key_is(key, "Clock")) {
		value = CFRetain(CMClockGetHostTimeClock());
	} else if (key_is(key, "SupportedPropertiesDictionary")) {
		value = CFRetain(d->supported);
	} else if (key_is(key, "SupportedSynchronizedStreamsGroups")) {
		value = CFArrayCreate(NULL, NULL, 0, &kCFTypeArrayCallBacks);
	} else if (key_is(key, "HasFlash") || key_is(key, "HasTorch") || key_is(key, "TorchAvailable")) {
		value = CFRetain(kCFBooleanTrue);
	} else if (key_is(key, "TorchActive")) {
		value = CFRetain(kCFBooleanFalse);
	} else if (key_is(key, "TorchBeamWidth")) {
		value = number_f(0);
	} else if (key_is(key, "SupportedISPProcessionSessionTypes")) {
		/*
		 * (Apple's spelling.) iOS 26/27's -[BWFigCaptureDevice supportsISPProcessingSessionType:error:] asks,
		 * and an error but "not supported" fails the camera pipeline's configuration: there are none.
		 */
		value = CFArrayCreate(NULL, NULL, 0, &kCFTypeArrayCallBacks);
	} else {
		say_once("device: no answer for", key, NULL);
		return ERR_NOT_AVAILABLE;
	}
	*(CFTypeRef *)out = value;
	return 0;
}

static OSStatus
device_set_property(CMBaseObjectRef o, CFStringRef key, CFTypeRef value)
{
	(void)o;
	say_once("device: set (not used)", key, value);
	return 0;
}

static unsigned requests, relinquishes;

static OSStatus
device_request_streams(CMBaseObjectRef o, CFArrayRef streams, CFDictionaryRef options)
{
	(void)o;
	if (requests++ < 3) {
		say("device: streams asked for (%ld)%s", streams ? (long)CFArrayGetCount(streams) : 0L, options ? ", with options" : "");
		if (options != NULL) {
			say_once("device: the request's options", CFSTR("RequestStreams"), options);
		}
	}
	/*
	 * Requesting a stream is this device's cue to begin producing: mediaserverd's capture graph
	 * configures the stream (it installs the PrimaryScaler PixelBufferHandler) and then reserves the
	 * streams through here, but it never calls the FigCaptureStream start method, so start the stream's
	 * frame worker from the reservation. stream_start is idempotent (it no-ops when already running),
	 * and relinquish does not stop the worker, so the reservation thrash does not tear it down.
	 */
	if (streams != NULL) {
		CFIndex n = CFArrayGetCount(streams);

		for (CFIndex i = 0; i < n; i++) {
			CMBaseObjectRef st = (CMBaseObjectRef)CFArrayGetValueAtIndex(streams, i);

			if (st != NULL) {
				(void)stream_begin(st, false);
			}
		}
	}
	return 0;
}

static OSStatus
device_relinquish_streams(CMBaseObjectRef o, CFArrayRef streams, CFDictionaryRef options)
{
	(void)o;
	(void)options;
	if (relinquishes++ < 3) {
		say("device: streams given back (%ld)", streams ? (long)CFArrayGetCount(streams) : 0L);
	} else if (relinquishes % 1000 == 0) {
		say("device: streams given back %u times", relinquishes);
	}
	return 0;
}

static OSStatus
device_invalidate(CMBaseObjectRef o)
{
	(void)o;
	return 0;
}

static void
device_finalize(CMBaseObjectRef o)
{
	struct device *d = derived_storage(o);

	if (d->streams) {
		CFRelease(d->streams);
	}
	if (d->supported) {
		CFRelease(d->supported);
	}
}

static CFStringRef
device_description(CMBaseObjectRef o)
{
	(void)o;
	return CFRetain(CFSTR("<HakiosCaptureDevice: the back camera>"));
}

static const struct base_class device_base = {
	1, sizeof(struct device), NULL, device_invalidate, device_finalize, device_description, device_copy_property, device_set_property,
	NULL, NULL, NULL
};
static const struct device_class device_derived = { 3, NULL, device_request_streams, device_relinquish_streams, NULL };
static const struct vtable device_vtable = { NULL, &device_base, &device_derived };

/* The vendor's device create function (as H10ISPCaptureDeviceCreate is called). */
OSStatus hakios_camera_device_create(CFAllocatorRef allocator, CFDictionaryRef options, CMBaseObjectRef *out);

OSStatus
hakios_camera_device_create(CFAllocatorRef allocator, CFDictionaryRef options, CMBaseObjectRef *out)
{
	static bool found, usable;
	CMBaseObjectRef device = NULL, stream[2];
	struct device *d;

	(void)options;
	if (!found) {
		found = true;
		usable = find_functions();
	}
	if (!usable || out == NULL) {
		return ERR_UNSUPPORTED;
	}
	if ((stream[0] = stream_create(allocator, &cameras[0], port_back)) == NULL) {
		return ERR_UNSUPPORTED;
	}
	if ((stream[1] = stream_create(allocator, &cameras[1], port_front)) == NULL) {
		CFRelease(stream[0]);
		return ERR_UNSUPPORTED;
	}
	if (derived_create(allocator, &device_vtable, device_class_id(), &device) != 0 || device == NULL) {
		CFRelease(stream[0]);
		CFRelease(stream[1]);
		say("the device cannot be made");
		return ERR_UNSUPPORTED;
	}
	d = derived_storage(device);
	memset(d, 0, sizeof(*d));
	d->streams = CFArrayCreate(NULL, (const void **)stream, 2, &kCFTypeArrayCallBacks);
	pthread_mutex_lock(&run_lock);
	all_streams[0] = stream[0];             /* (kept by the device's array) */
	all_streams[1] = stream[1];
	pthread_mutex_unlock(&run_lock);
	d->supported = supported(device_props, sizeof(device_props) / sizeof(device_props[0]));
	/*
	 * Do not start the back camera here.  It used to start with the device, so a front-camera
	 * request paid for the back sensor's cold start first.  The capture graph asks for the
	 * stream it wants; device_request_streams() starts that one (and only that one).
	 */
	CFRelease(stream[0]);
	CFRelease(stream[1]);
	*out = device;
	say("the device made: two streams, the back camera and the front one");
	return 0;
}
