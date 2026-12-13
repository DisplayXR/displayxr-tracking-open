// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  DisplayXR-OpenTracking's hands role: the open input provider
 *         `open-tracking-hands`. Both hands' XR_EXT_hand_tracking joints from
 *         the display's own shared stereo camera when the runtime offers it,
 *         else a plain webcam, through the MediaPipe palm detector + hand
 *         landmarks on ONNX Runtime — the same binary, and in one process the
 *         same webcam stream, as the viewer role (`open-tracking`).
 *
 * Contract: the runtime's `xrt/xrt_input_plugin.h` (ABI 1) and
 * `docs/specs/runtime/input-provider-discovery.md`. Shape:
 *  - probe: cheap, opens nothing (settings, the pack's hand models by size,
 *    ONNX Runtime loads; then a source: the runtime's shared-camera slots, or
 *    a webcam that enumerates and whose OS permission is not denied);
 *  - create_devices: two hand-tracker devices (left, right) — or, with
 *    CONTROLLERS=1, two khr/simple_controller devices carrying the same joints
 *    (select = pinch, grip / aim = the palm). Cheap: the devices are per
 *    instance, the machinery below is per process;
 *  - on demand: the first joint locate (or controller poll) starts the
 *    provider's thread, which verifies the models, creates the sessions, opens
 *    the camera and publishes both hands per analysed frame; IDLE_S seconds
 *    after the last locate it closes the camera and ends;
 *  - sources (SOURCE): the display's shared stereo camera first (the input
 *    host's open_shared_camera, input-provider spec §4d: RECTIFIED GRAY8 side
 *    by side, consent and indicator the runtime's), the models run on the LEFT
 *    eye's grey replicated to RGB, and the pair measures the hand-size factor
 *    (ot_stereo.h); a webcam when that camera cannot be opened;
 *  - get_presence: PRESENT while a usable camera exists (hands out of view are
 *    inactive joints, never ABSENT); on the shared camera it follows the
 *    stream (ABSENT while it waits for a 3D session, is suspended or ended).
 *    While ABSENT and an app holds hand devices the thread keeps looking for a
 *    source (it does not idle out: nobody locates an absent provider's joints)
 *    and presence turns PRESENT when frames flow; an in-process runtime's
 *    "not supported" answer is final for the instance (spec §4d.4). After the
 *    app's devices are gone, ABSENT for a reason that may pass turns PRESENT
 *    again 30 s later, so the next app's locate retries;
 *  - get_engaged_ns (CONTROLLERS=1 only): the last time each hand pinched, so
 *    the controller role goes to the hands when one pinches and back to the
 *    keyboard and mouse when they are used (ADR-034 Amendment 6). The runtime
 *    calls it while it resolves roles for a live app, also when the hands do
 *    not hold the role, so each call is demand: the camera stays open to see
 *    the pinch that takes the role back. Compiled only against a runtime header
 *    that carries the slot (XRT_INPUT_PLUGIN_IFACE_HAS_GET_ENGAGED_NS): no
 *    runtime release has it yet.
 * Poses are display-plane relative (`XRT_TRACKING_TYPE_RIG_LOCAL`, spec
 * §4b.4): the runtime anchors them to the rig, so they follow voluntary rig
 * motion and not head parallax (ADR-034 Amendment 2). Settings only through
 * `host->get_setting`; never the environment. Frames stay in this process.
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_input_plugin.h"
#include "xrt/xrt_results.h"
#include "xrt/xrt_tracking.h"

#include "ot_capture.h"
#include "ot_hand_tracker.h"
#include "ot_hands.h"
#include "ot_ort.h"
#include "ot_pack.h"
#include "ot_platform.h"
#include "ot_shared_camera.h"
#include "ot_stereo.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define OTH_ID "open-tracking-hands"
#ifndef OPENTRACK_VERSION
#define OPENTRACK_VERSION "0.0.0"
#endif
#define OTH_VERSION OPENTRACK_VERSION

/*
 * Hands default to Core ML on macOS: live, a palm held still jitters no more than on the CPU (1.6 / 0.3 /
 * 2.3 mm against 7.7 / 1.5 / 6.7 mm, x / y / z), at half the cost per frame. The viewer role stays on the
 * CPU, where the Neural Engine's half precision costs the eye depth 5-6 mm.
 */
#ifdef __APPLE__
#define OTH_EP_DEFAULT "coreml"
#else
#define OTH_EP_DEFAULT "cpu"
#endif


/*
 *
 * Settings.
 *
 */

static const struct xrt_component_setting_desc g_descs[] = {
    {"ENABLE", XRT_COMPONENT_SETTING_TYPE_BOOL, "1",
     "0: probe declines. On by default: installing the provider is the opt-in; the camera opens only while an "
     "app locates hand joints"},
    {"SOURCE", XRT_COMPONENT_SETTING_TYPE_ENUM, "auto",
     "auto | shared | webcam. auto: the display's shared stereo camera when the runtime offers it, else a webcam; "
     "shared: only the display's camera; webcam: never the display's camera"},
    {"STEREO", XRT_COMPONENT_SETTING_TYPE_BOOL, "1",
     "shared camera: 1 = the pair measures the hand-size factor (HAND_SCALE becomes the starting value); 0 = one eye "
     "only"},
    {"SHARED_FPS", XRT_COMPONENT_SETTING_TYPE_FLOAT, "30", "shared camera: delivery cap in Hz; 0 = the camera's rate"},
    {"SHARED_DETECT_MIN", XRT_COMPONENT_SETTING_TYPE_FLOAT, "0.3",
     "shared camera: palm detector threshold on its grey frames (lower than DETECT_MIN; landmark presence confirms)"},
    {"DEVICE", XRT_COMPONENT_SETTING_TYPE_STRING, "",
     "camera: empty = automatic (the built-in camera, else the first webcam; a stereo camera is skipped), an index, or "
     "a substring of the name. Use the viewer role's value: one device, one stream for both roles"},
    {"WIDTH", XRT_COMPONENT_SETTING_TYPE_INT, "1280", "capture width (when this role opens the camera first)"},
    {"HEIGHT", XRT_COMPONENT_SETTING_TYPE_INT, "720", "capture height (when this role opens the camera first)"},
    {"FPS", XRT_COMPONENT_SETTING_TYPE_INT, "30", "capture rate (when this role opens the camera first)"},
    {"HFOV_DEG", XRT_COMPONENT_SETTING_TYPE_FLOAT, "70",
     "the camera's horizontal field of view in degrees (10..170); the hands' depth scales with it"},
    {"MIRROR", XRT_COMPONENT_SETTING_TYPE_BOOL, "0", "1: the camera delivers a mirrored image"},
    {"CONTROLLERS", XRT_COMPONENT_SETTING_TYPE_BOOL, "0",
     "1: also act as left / right khr/simple_controller (select = pinch, grip / aim = the palm), taking the "
     "controller roles from the keyboard / mouse ones while a camera is present. 0: hand joints only"},
    {"MAX_HANDS", XRT_COMPONENT_SETTING_TYPE_INT, "2", "1 or 2"},
    {"HAND_SCALE", XRT_COMPONENT_SETTING_TYPE_FLOAT, "1.0",
     "the user's hand size relative to the model's average: the monocular depth scales with it"},
    {"PINCH_ON_MM", XRT_COMPONENT_SETTING_TYPE_FLOAT, "25", "thumb tip to index tip below this = pinching"},
    {"PINCH_OFF_MM", XRT_COMPONENT_SETTING_TYPE_FLOAT, "35", "a pinch ends above this"},
    {"DETECT_MIN", XRT_COMPONENT_SETTING_TYPE_FLOAT, "0.5", "palm detector score threshold"},
    {"MAX_DISTANCE_MM", XRT_COMPONENT_SETTING_TYPE_INT, "800",
     "a hand farther than this from the camera is not the user's (someone behind them); 0 = any distance"},
    {"PRESENCE_MIN", XRT_COMPONENT_SETTING_TYPE_FLOAT, "0.5", "hand presence below this = the hand is lost"},
    {"DETECT_EVERY", XRT_COMPONENT_SETTING_TYPE_INT, "5",
     "while one hand is followed, look for the other every N frames (with none, every frame)"},
    {"PREDICT_MAX_MS", XRT_COMPONENT_SETTING_TYPE_INT, "50",
     "how far ahead of the newest frame a locate may extrapolate (the palm's velocity), ms"},
    {"IDLE_S", XRT_COMPONENT_SETTING_TYPE_INT, "5",
     "close the camera this long after the last joint locate; 0 = keep it open once started"},
    {"EP", XRT_COMPONENT_SETTING_TYPE_ENUM, OTH_EP_DEFAULT, "cpu | coreml (macOS; the default there)"},
    {"COREML_UNITS", XRT_COMPONENT_SETTING_TYPE_ENUM, "ane", "ane | gpu | all | cpu (EP=coreml)"},
    {"COREML_CACHE", XRT_COMPONENT_SETTING_TYPE_BOOL, "1", "1: keep Core ML's compiled models in the user cache"},
    {"CACHE_DIR", XRT_COMPONENT_SETTING_TYPE_STRING, "", "cache root (default: the per-user cache directory)"},
    {"MODEL_DIR", XRT_COMPONENT_SETTING_TYPE_STRING, "", "model blobs + pack manifest (default: next to the binary)"},
    {"ONNXRUNTIME", XRT_COMPONENT_SETTING_TYPE_STRING, "", "ONNX Runtime library (default: next to the binary)"},
    {"THREADS", XRT_COMPONENT_SETTING_TYPE_INT, "2", "CPU intra-op threads per session (0 = ONNX Runtime's default)"},
    {"ORT_LOG", XRT_COMPONENT_SETTING_TYPE_ENUM, "warning", "warning | info | verbose"},
    {"FILTER_MIN_CUTOFF", XRT_COMPONENT_SETTING_TYPE_FLOAT, "1.0", "One Euro filter: cutoff at rest, Hz"},
    {"FILTER_BETA", XRT_COMPONENT_SETTING_TYPE_FLOAT, "3.0", "One Euro filter: cutoff increase per m/s"},
    {"FILTER_D_CUTOFF", XRT_COMPONENT_SETTING_TYPE_FLOAT, "1.0", "One Euro filter: speed cutoff, Hz"},
    {"PERMISSION_TIMEOUT_S", XRT_COMPONENT_SETTING_TYPE_INT, "120",
     "how long the thread waits for the user to answer the OS camera prompt"},
    {"STATS_S", XRT_COMPONENT_SETTING_TYPE_INT, "0", "> 0: log rate and per-stage timings every N seconds"},
    {"LOG_FRAMES", XRT_COMPONENT_SETTING_TYPE_BOOL, "0",
     "1: one log line per analysed frame (hands found, where they are in the image, the published palms)"},
    {"LOG_FILE", XRT_COMPONENT_SETTING_TYPE_STRING, "",
     "also append the log lines to this file (a provider in a service has no console); never frames"},
};

static const struct xrt_input_plugin_host_iface *g_host = NULL;
static FILE *g_log_fp = NULL; //!< LOG_FILE, opened once by probe

static void
log_line(const char *fmt, ...)
{
	char buf[1024];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	fprintf(stderr, "[" OTH_ID "] %s\n", buf);
	fflush(stderr);
	if (g_log_fp != NULL) {
		fprintf(g_log_fp, "%.3f [" OTH_ID "] %s\n", (double)ot_monotonic_ns() * 1e-9, buf);
		fflush(g_log_fp);
	}
}

#define HOST_HAS(FIELD)                                                                                                \
	(g_host != NULL &&                                                                                             \
	 g_host->struct_size >= offsetof(struct xrt_input_plugin_host_iface, FIELD) + sizeof(g_host->FIELD) &&         \
	 g_host->FIELD != NULL)

static bool
setting(const char *key, char *buf, uint32_t cap)
{
	buf[0] = '\0';
	if (!HOST_HAS(get_setting)) {
		return false;
	}
	return g_host->get_setting(OTH_ID, key, buf, cap) && buf[0] != '\0';
}

static bool
setting_bool(const char *key, bool def)
{
	char v[16];
	if (!setting(key, v, sizeof(v))) {
		return def;
	}
	return !(strcmp(v, "0") == 0 || strcmp(v, "false") == 0 || strcmp(v, "no") == 0 || strcmp(v, "off") == 0);
}

static float
setting_float(const char *key, float def)
{
	char v[32];
	if (!setting(key, v, sizeof(v))) {
		return def;
	}
	char *end = NULL;
	const double d = strtod(v, &end);
	return end != v && isfinite(d) ? (float)d : def;
}

static long
setting_int(const char *key, long def, long lo, long hi)
{
	char v[32];
	if (!setting(key, v, sizeof(v))) {
		return def;
	}
	char *end = NULL;
	const long n = strtol(v, &end, 10);
	return (end != v && n >= lo && n <= hi) ? n : def;
}

static uint32_t
describe_settings(const struct xrt_component_setting_desc **out_descs)
{
	if (out_descs != NULL) {
		*out_descs = g_descs;
	}
	return (uint32_t)(sizeof(g_descs) / sizeof(g_descs[0]));
}

enum oth_source_pref
{
	OTH_SOURCE_AUTO = 0,
	OTH_SOURCE_SHARED,
	OTH_SOURCE_WEBCAM,
};

struct oth_config
{
	enum oth_source_pref source;
	bool stereo;
	float shared_fps;
	float shared_detect_min;
	char device[256];
	struct ot_capture_request req;
	float hfov_deg;
	bool mirror;
	bool controllers;
	char ep[16];
	enum ot_coreml_units units;
	bool coreml_cache;
	char cache_dir[2048];
	char model_dir[2048];
	char ort_path[2048];
	int threads;
	enum ot_ort_log ort_log;
	struct ot_hand_tracker_config tracker;
	struct ot_hands_params hands;
	int64_t predict_max_ns;
	uint32_t idle_s;
	uint32_t permission_timeout_ms;
	uint32_t stats_s;
	bool log_frames;
	char log_file[2048];
};

static void
read_config(struct oth_config *c)
{
	memset(c, 0, sizeof(*c));
	char src[16];
	c->source = OTH_SOURCE_AUTO;
	if (setting("SOURCE", src, sizeof(src))) {
		if (strcmp(src, "shared") == 0) {
			c->source = OTH_SOURCE_SHARED;
		} else if (strcmp(src, "webcam") == 0) {
			c->source = OTH_SOURCE_WEBCAM;
		} else if (strcmp(src, "auto") != 0 && src[0] != '\0') {
			log_line("SOURCE '%s' is not auto | shared | webcam: using auto", src);
		}
	}
	c->stereo = setting_bool("STEREO", true);
	c->shared_fps = setting_float("SHARED_FPS", 30.0f);
	c->shared_detect_min = setting_float("SHARED_DETECT_MIN", 0.3f);
	if (!(c->shared_fps >= 0.0f && c->shared_fps <= 240.0f)) {
		c->shared_fps = 30.0f;
	}
	setting("DEVICE", c->device, sizeof(c->device));
	c->req.width = (uint32_t)setting_int("WIDTH", 1280, 64, 7680);
	c->req.height = (uint32_t)setting_int("HEIGHT", 720, 48, 4320);
	c->req.fps = (uint32_t)setting_int("FPS", 30, 1, 240);
	c->hfov_deg = setting_float("HFOV_DEG", 70.0f);
	if (!(c->hfov_deg >= 10.0f && c->hfov_deg <= 170.0f)) {
		log_line("HFOV_DEG %.1f is outside 10..170: using 70", (double)c->hfov_deg);
		c->hfov_deg = 70.0f;
	}
	c->mirror = setting_bool("MIRROR", false);
	c->controllers = setting_bool("CONTROLLERS", false);
	if (!setting("EP", c->ep, sizeof(c->ep))) {
		ot_copy_str(c->ep, sizeof(c->ep), OTH_EP_DEFAULT);
	}
	char v[32];
	c->units = OT_COREML_ANE;
	if (setting("COREML_UNITS", v, sizeof(v))) {
		c->units = strcmp(v, "gpu") == 0   ? OT_COREML_GPU
		           : strcmp(v, "all") == 0 ? OT_COREML_ALL
		           : strcmp(v, "cpu") == 0 ? OT_COREML_CPU
		                                   : OT_COREML_ANE;
	}
	c->coreml_cache = setting_bool("COREML_CACHE", true);
	if (!setting("CACHE_DIR", c->cache_dir, sizeof(c->cache_dir)) &&
	    !ot_user_cache_dir(c->cache_dir, sizeof(c->cache_dir))) {
		c->cache_dir[0] = '\0';
	}
	char here[2048] = "";
	(void)ot_module_dir(here, sizeof(here));
	if (!setting("MODEL_DIR", c->model_dir, sizeof(c->model_dir))) {
		ot_copy_str(c->model_dir, sizeof(c->model_dir), here);
	}
	if (!setting("ONNXRUNTIME", c->ort_path, sizeof(c->ort_path))) {
		snprintf(c->ort_path, sizeof(c->ort_path), "%s%c%s", here, OT_PATH_SEP, ot_ort_library_name());
	}
	c->threads = (int)setting_int("THREADS", 2, 0, 64);
	c->ort_log = OT_ORT_LOG_WARNING;
	if (setting("ORT_LOG", v, sizeof(v))) {
		c->ort_log = strcmp(v, "verbose") == 0 ? OT_ORT_LOG_VERBOSE
		             : strcmp(v, "info") == 0  ? OT_ORT_LOG_INFO
		                                       : OT_ORT_LOG_WARNING;
	}
	ot_hand_tracker_config_defaults(&c->tracker);
	c->tracker.detect_min_score = setting_float("DETECT_MIN", 0.5f);
	c->tracker.presence_min = setting_float("PRESENCE_MIN", 0.5f);
	c->tracker.detect_every = (uint32_t)setting_int("DETECT_EVERY", 5, 1, 100000);
	c->tracker.max_hands = (uint32_t)setting_int("MAX_HANDS", 2, 1, OT_HAND_MAX);
	ot_hands_params_defaults(&c->hands);
	c->hands.hand_scale = setting_float("HAND_SCALE", 1.0f);
	if (!(c->hands.hand_scale >= 0.5f && c->hands.hand_scale <= 2.0f)) {
		log_line("HAND_SCALE %.2f is outside 0.5..2: using 1", (double)c->hands.hand_scale);
		c->hands.hand_scale = 1.0f;
	}
	c->hands.pinch_on_m = setting_float("PINCH_ON_MM", 25.0f) / 1000.0f;
	c->hands.pinch_off_m = setting_float("PINCH_OFF_MM", 35.0f) / 1000.0f;
	if (c->hands.pinch_off_m < c->hands.pinch_on_m) {
		c->hands.pinch_off_m = c->hands.pinch_on_m;
	}
	c->hands.min_cutoff_hz = setting_float("FILTER_MIN_CUTOFF", 1.0f);
	c->hands.beta = setting_float("FILTER_BETA", 3.0f);
	c->hands.d_cutoff_hz = setting_float("FILTER_D_CUTOFF", 1.0f);
	c->hands.max_distance_m = (float)setting_int("MAX_DISTANCE_MM", 800, 0, 10000) / 1000.0f;
	c->predict_max_ns = (int64_t)setting_int("PREDICT_MAX_MS", 50, 0, 500) * 1000000LL;
	c->idle_s = (uint32_t)setting_int("IDLE_S", 5, 0, 86400);
	c->permission_timeout_ms = (uint32_t)setting_int("PERMISSION_TIMEOUT_S", 120, 1, 3600) * 1000u;
	c->stats_s = (uint32_t)setting_int("STATS_S", 0, 0, 3600);
	c->log_frames = setting_bool("LOG_FRAMES", false);
	setting("LOG_FILE", c->log_file, sizeof(c->log_file));
}


/*
 *
 * The process-wide hub: one thread, one camera, the newest hands.
 *
 */

enum oth_state
{
	OTH_STATE_IDLE = 0,       //!< no app locates joints: no thread, no camera
	OTH_STATE_STARTING,       //!< verifying models, creating sessions, waiting for the permission prompt
	OTH_STATE_RUNNING,        //!< camera open, frames flowing
	OTH_STATE_NO_CAMERA,      //!< no camera (or it went away): retrying
	OTH_STATE_CAMERA_WAITING, //!< the shared camera is open but its display sends frames only during a 3D session
	OTH_STATE_PERMISSION_DENIED, //!< the OS refused camera access
	OTH_STATE_MODELS_MISSING,    //!< a model blob is missing or does not match the pack
	OTH_STATE_FAILED,            //!< inference could not start on any execution provider
};

static const char *
state_name(enum oth_state s)
{
	switch (s) {
	case OTH_STATE_IDLE: return "idle";
	case OTH_STATE_STARTING: return "starting";
	case OTH_STATE_RUNNING: return "running";
	case OTH_STATE_NO_CAMERA: return "no camera";
	case OTH_STATE_CAMERA_WAITING: return "camera waiting";
	case OTH_STATE_PERMISSION_DENIED: return "camera permission denied";
	case OTH_STATE_MODELS_MISSING: return "models missing";
	case OTH_STATE_FAILED: return "inference failed";
	}
	return "?";
}

//! A worker that failed for good is not restarted by every locate: once per this long.
#define OTH_RETRY_NS (10LL * 1000000000LL)
//! Joints older than this (relative to the locate's clock) are reported inactive.
#define OTH_STALE_NS (300LL * 1000000LL)

//! A state's detail may list every connected camera with a reason.
#define OTH_DETAIL_MAX 900

struct oth_hub
{
	ot_mutex lock; //!< guards everything below
	struct oth_config cfg;
	bool probed;
	enum xrt_input_provider_presence presence;
	ot_thread thread;
	bool thread_running; //!< started and not yet joined; whoever clears it under the lock owns the join
	bool thread_done;    //!< the worker returned; join before the next start
	uint32_t stoppers;   //!< hub_stop calls in progress: no new worker meanwhile
	volatile bool stop;
	int64_t last_demand_ns;
	int64_t retry_after_ns;
	enum oth_state state;
	char detail[OTH_DETAIL_MAX];
	char camera_name[OT_CAMERA_NAME_MAX];
	char camera_key[OT_CAMERA_KEY_MAX];
	char ep_used[64];
	struct ot_hand_state hands[2];
	int64_t engaged_ns[2]; //!< ot_monotonic_ns of each side's last deliberate pinch; 0 = never
	bool seen_open[2];     //!< the side was tracked open since it was last lost
	bool pinch_held[2];    //!< the side is inside a deliberate pinch (one that started on an open hand)
	uint64_t frames;       //!< analysed frames since the process started (diagnostics)
	// Sources.
	bool shared_refused;      //!< the runtime refused the shared camera for good (consent / not authorized)
	int64_t shared_retry_ns;  //!< do not try the shared camera again before this
	int32_t shared_last_code; //!< the last shared-camera failure logged (one line per new reason)
	int64_t absent_retry_ns;  //!< ABSENT for a reason that may pass: offer PRESENT again from this time (0 = never)
	bool webcam_at_probe;     //!< probe found a webcam
};

static ot_mutex g_hub_init_lock = OT_MUTEX_INITIALIZER;
static bool g_hub_ready = false;
static struct oth_hub g_h;
static struct ot_ort *g_ort = NULL;
static uint32_t g_live_devices = 0; //!< hand devices handed out and not yet destroyed (under g_h.lock)

static void
hub_stop(void);

/*!
 * Process exit with the worker still running: stop it before the static destructors of Core ML and
 * ONNX Runtime tear down the sessions it is using (they were registered at load, before this, so
 * this runs first). The runtime keeps a loaded provider for the process lifetime and never calls
 * destroy, so without this the thread outlives the app's clean shutdown and crashes at exit.
 */
static void
hub_stop_at_exit(void)
{
	if (!g_hub_ready) {
		return;
	}
#ifdef _WIN32
	// A DLL's exit handlers run under the loader lock, after ExitProcess has already ended every other
	// thread, possibly while one held g_h.lock: never lock or join here. Signal, and give a worker that
	// is still alive (the DLL unloaded by FreeLibrary) a bounded moment to leave.
	g_h.stop = true;
	if (g_h.thread_running) {
		WaitForSingleObject(g_h.thread, 2000);
	}
#else
	hub_stop();
#endif
}

static void
hub_init(void)
{
	ot_lock(&g_hub_init_lock);
	if (!g_hub_ready) {
		memset(&g_h, 0, sizeof(g_h));
		ot_mutex_init(&g_h.lock);
		g_h.presence = XRT_INPUT_PROVIDER_PRESENCE_UNKNOWN;
		g_hub_ready = true;
		(void)atexit(hub_stop_at_exit);
	}
	ot_unlock(&g_hub_init_lock);
}

static void
set_state(enum oth_state s, const char *fmt, ...)
{
	char d[OTH_DETAIL_MAX] = "";
	if (fmt != NULL) {
		va_list ap;
		va_start(ap, fmt);
		vsnprintf(d, sizeof(d), fmt, ap);
		va_end(ap);
	}
	ot_lock(&g_h.lock);
	const bool changed = g_h.state != s || strcmp(g_h.detail, d) != 0;
	g_h.state = s;
	ot_copy_str(g_h.detail, sizeof(g_h.detail), d);
	// Presence is "is there a camera to track with", never "is a hand in view". On the shared camera it follows
	// the stream (input-provider spec §4d.2): frames flowing = PRESENT, waiting / suspended / ended = ABSENT.
	if (s == OTH_STATE_RUNNING) {
		g_h.presence = XRT_INPUT_PROVIDER_PRESENCE_PRESENT;
	} else if (s == OTH_STATE_NO_CAMERA || s == OTH_STATE_CAMERA_WAITING || s == OTH_STATE_PERMISSION_DENIED ||
	           s == OTH_STATE_MODELS_MISSING || s == OTH_STATE_FAILED) {
		g_h.presence = XRT_INPUT_PROVIDER_PRESENCE_ABSENT;
	}
	ot_unlock(&g_h.lock);
	if (changed) {
		log_line("%s%s%s", state_name(s), d[0] != '\0' ? ": " : "", d);
	}
}

static void
publish(const struct ot_hand_state hands[2])
{
	const int64_t now = ot_monotonic_ns();
	ot_lock(&g_h.lock);
	for (int i = 0; i < 2; i++) {
		g_h.hands[i] = hands[i];
		// Engagement is a pinch that starts on a hand already seen open: a relaxed hand rests with the
		// thumb near the index and enters the view "pinching", and must not take a controller role.
		if (!hands[i].active) {
			g_h.seen_open[i] = false;
			g_h.pinch_held[i] = false;
		} else if (!hands[i].pinching) {
			g_h.seen_open[i] = true;
			g_h.pinch_held[i] = false;
		} else {
			g_h.pinch_held[i] = g_h.pinch_held[i] || g_h.seen_open[i];
			if (g_h.pinch_held[i]) {
				g_h.engaged_ns[i] = now;
			}
		}
	}
	g_h.frames++;
	ot_unlock(&g_h.lock);
}

static bool
ensure_ort(const struct oth_config *c, char *err, size_t err_size)
{
	if (g_ort != NULL) {
		return true;
	}
	char detail[256];
	if (ot_ort_load(c->ort_path, c->ort_log, &g_ort, detail, sizeof(detail)) != OT_ORT_OK) {
		snprintf(err, err_size, "%s", detail);
		return false;
	}
	log_line("%s", detail);
	return true;
}

static bool
load_pack(const struct oth_config *c, struct ot_pack *pack, bool hash, char *err, size_t err_size)
{
	char path[4096];
	snprintf(path, sizeof(path), "%s%c%s", c->model_dir, OT_PATH_SEP, OT_PACK_DEFAULT_FILE);
	return ot_pack_load(path, pack, err, err_size) &&
	       ot_pack_check_files(pack, OT_ROLES_HANDS, c->model_dir, hash, err, err_size);
}

//! The camera's pose from the runtime (spec §6); without the slot, the same top-centre prior it uses.
static void
read_pose(const char *camera_key, struct ot_cam_pose *pose, bool log_it)
{
	struct xrt_camera_pose a;
	memset(&a, 0, sizeof(a));
	a.struct_size = (uint32_t)sizeof(a);
	if (HOST_HAS(get_camera_pose) && g_host->get_camera_pose(g_host, camera_key, NULL, &a) == XRT_SUCCESS &&
	    a.source != XRT_CAMERA_POSE_SOURCE_NONE) {
		const bool changed = a.generation != pose->generation || pose->source == 0;
		memcpy(pose->t, a.position_m, sizeof(pose->t));
		memcpy(pose->q, a.orientation, sizeof(pose->q));
		pose->focal_scale = a.focal_scale > 0.0f ? a.focal_scale : 1.0f;
		pose->source = a.source;
		pose->generation = a.generation;
		if (changed && log_it) {
			log_line(
			    "camera pose from the runtime (%s): t (%.4f, %.4f, %.4f) m, q (%.4f, %.4f, %.4f, %.4f), "
			    "focal scale %.4f",
			    a.source == XRT_CAMERA_POSE_SOURCE_DISPLAY_DECLARED   ? "display-declared"
			    : a.source == XRT_CAMERA_POSE_SOURCE_USER_CALIBRATION ? "user calibration"
			    : a.source == XRT_CAMERA_POSE_SOURCE_PLACEMENT_HINT   ? "placement hint"
			                                                          : "default prior",
			    (double)pose->t[0], (double)pose->t[1], (double)pose->t[2], (double)pose->q[0],
			    (double)pose->q[1], (double)pose->q[2], (double)pose->q[3], (double)pose->focal_scale);
		}
		return;
	}
	if (pose->source != 0 || pose->generation != 0) {
		return; // keep what we had
	}
	memset(pose, 0, sizeof(*pose));
	pose->q[3] = 1.0f;
	pose->focal_scale = 1.0f;
	struct xrt_input_host_display_geometry geo;
	memset(&geo, 0, sizeof(geo));
	geo.struct_size = (uint32_t)sizeof(geo);
	if (HOST_HAS(get_display_geometry) && g_host->get_display_geometry(&geo) == XRT_SUCCESS &&
	    geo.display_height_m > 0.0f) {
		pose->t[1] = 0.5f * geo.display_height_m + (float)XRT_CAMERA_POSE_BEZEL_MARGIN_M;
		if (log_it) {
			log_line("no camera pose from the runtime: assuming the top centre of the bezel (%.3f m up)",
			         (double)pose->t[1]);
		}
	} else if (log_it) {
		log_line(
		    "no camera pose and no display geometry from the runtime: hands reported relative to the camera");
	}
}

static bool
stop_or_idle(const struct oth_config *c)
{
	if (g_h.stop) {
		return true;
	}
	if (c->idle_s == 0) {
		return false;
	}
	ot_lock(&g_h.lock);
	const int64_t last = g_h.last_demand_ns;
	// ABSENT while an app holds hand devices: nobody locates an absent provider's joints, so idling out here
	// would only come back by offering PRESENT on a timer, and the roles would flap. Keep looking for a source
	// instead (spec §4d.2: PRESENT when frames flow); the last device's destroy stops the worker.
	const bool watch = g_h.presence == XRT_INPUT_PROVIDER_PRESENCE_ABSENT && g_live_devices > 0;
	ot_unlock(&g_h.lock);
	return !watch && ot_monotonic_ns() - last > (int64_t)c->idle_s * 1000000000LL;
}

static bool
wait_or_stop(const struct oth_config *c, uint32_t ms)
{
	for (uint32_t t = 0; t < ms; t += 50) {
		if (stop_or_idle(c)) {
			return true;
		}
		ot_sleep_ms(50);
	}
	return stop_or_idle(c);
}

static bool
create_tracker(const struct oth_config *c, const struct ot_pack *pack, bool force_cpu, struct ot_hand_tracker **out)
{
	char err[512];
	bool want_coreml = false;
#ifdef __APPLE__
	want_coreml = !force_cpu && strcmp(c->ep, "coreml") == 0 && ot_ort_has_coreml(g_ort);
#else
	(void)force_cpu;
#endif
	if (want_coreml) {
		char cache[2048] = "";
		if (c->coreml_cache && c->cache_dir[0] != '\0') {
			snprintf(cache, sizeof(cache), "%s%ccoreml-ort-%s", c->cache_dir, OT_PATH_SEP,
			         ot_ort_version(g_ort));
			if (!ot_make_dirs(cache)) {
				cache[0] = '\0';
			}
		}
		struct ot_ep_config epc = {c->units, cache[0] != '\0' ? cache : NULL};
		const int64_t t0 = ot_monotonic_ns();
		if (ot_hand_tracker_create(g_ort, pack, c->model_dir, OT_EP_COREML, &epc, c->threads, &c->tracker, out,
		                           err, sizeof(err))) {
			char rep[256];
			ot_hand_tracker_ep_report(*out, rep, sizeof(rep));
			log_line("Core ML sessions ready in %.0f ms%s%s", (double)(ot_monotonic_ns() - t0) * 1e-6,
			         rep[0] != '\0' ? "; " : "", rep);
			ot_lock(&g_h.lock);
			ot_copy_str(g_h.ep_used, sizeof(g_h.ep_used), "Core ML");
			ot_unlock(&g_h.lock);
			return true;
		}
		log_line("Core ML failed (%s): falling back to the CPU", err);
	}
	struct ot_ep_config epc = {OT_COREML_ALL, NULL};
	if (!ot_hand_tracker_create(g_ort, pack, c->model_dir, OT_EP_CPU, &epc, c->threads, &c->tracker, out, err,
	                            sizeof(err))) {
		log_line("CPU sessions failed: %s", err);
		return false;
	}
	ot_lock(&g_h.lock);
	ot_copy_str(g_h.ep_used, sizeof(g_h.ep_used), "CPU");
	ot_unlock(&g_h.lock);
	return true;
}

struct oth_stats
{
	int64_t since_ns;
	uint32_t frames, hands, detects, rejected;
	float rejected_m;
	// Per side: the published palm's spread over the window (a hand held still = the jitter).
	uint32_t palm_n[2];
	double palm_sum[2][3], palm_sq[2][3];
	double det_ms, lm_ms, proc_ms, lat_ms;
};

static void
stats_flush(struct oth_stats *st)
{
	const double secs = (double)(ot_monotonic_ns() - st->since_ns) * 1e-9;
	if (st->frames > 0 && secs > 0) {
		char ep[64];
		ot_lock(&g_h.lock);
		ot_copy_str(ep, sizeof(ep), g_h.ep_used);
		ot_unlock(&g_h.lock);
		log_line(
		    "stats %s: %.1f fps analysed, %.2f hands/frame, palm detector %u x %.2f ms, landmarks %.2f "
		    "ms/frame "
		    "(all hands, crops included), frame %.2f ms, capture->publish %.1f ms",
		    ep, st->frames / secs, (double)st->hands / st->frames, st->detects,
		    st->detects > 0 ? st->det_ms / st->detects : 0.0, st->lm_ms / st->frames, st->proc_ms / st->frames,
		    st->lat_ms / st->frames);
		for (int s = 0; s < 2; s++) {
			if (st->palm_n[s] < 10) {
				continue;
			}
			double sd[3];
			for (int c = 0; c < 3; c++) {
				const double m = st->palm_sum[s][c] / st->palm_n[s];
				const double v = st->palm_sq[s][c] / st->palm_n[s] - m * m;
				sd[c] = v > 0.0 ? sqrt(v) * 1000.0 : 0.0;
			}
			log_line("stats %s palm: %u frames, std x %.1f y %.1f z %.1f mm (held still = the jitter)",
			         s == 0 ? "left" : "right", st->palm_n[s], sd[0], sd[1], sd[2]);
		}
		if (st->rejected > 0) {
			log_line("stats: %u hand observations turned away as too far (newest %.0f mm)", st->rejected,
			         (double)st->rejected_m * 1000.0);
		}
	}
	memset(st, 0, sizeof(*st));
	st->since_ns = ot_monotonic_ns();
}

/*
 *
 * Sources: the display's shared stereo camera, else a webcam.
 *
 */

enum oth_src_kind
{
	OTH_SRC_NONE = 0,
	OTH_SRC_WEBCAM,
	OTH_SRC_SHARED,
};

struct oth_source
{
	enum oth_src_kind kind;
	// Webcam.
	struct ot_capture *cap;
	struct ot_camera_info cam;
	bool permission_checked;
	int64_t first_frame_ns;             //!< 0 = opened, no frame yet
	char choice[OTH_DETAIL_MAX];        //!< which camera was chosen, which were not and why
	char logged_choice[OTH_DETAIL_MAX]; //!< the last one logged: one line per change
	// Shared stereo camera.
	struct ot_shcam *sh;
	struct ot_shcam_info sh_info;
	bool stereo;                 //!< the pair has a baseline and STEREO=1
	bool have_generation;        //!< calibration_generation below is the one opened with
	uint32_t generation;         //!< calibration generation of the stream
	int64_t opened_ns;           //!< when the stream opened (the "no frames yet" clock)
	int64_t last_frame_ns;       //!< newest shared frame (arrival)
	float eye_offset[3];         //!< camera frame: the left eye relative to the pair's centre (the pose's origin)
	char key[OT_CAMERA_KEY_MAX]; //!< what get_camera_pose is asked about
	char name[OT_CAMERA_NAME_MAX];
};

//! Retry pace for the shared camera while a webcam serves (switch back to the display's own camera).
#define OTH_SHARED_RETRY_WITH_WEBCAM_NS (30LL * 1000000000LL)
//! ...and while nothing serves (the provider's loop already waits 2 s between attempts).
#define OTH_SHARED_RETRY_NS (2LL * 1000000000LL)
//! ABSENT for a reason that may pass (no camera, a waiting / suspended stream): offer PRESENT again after this.
#define OTH_ABSENT_RETRY_NS (30LL * 1000000000LL)
//! No shared frame for this long: the stream's state decides presence.
#define OTH_SHARED_STALE_NS (500LL * 1000000LL)

static bool
want_shared(const struct oth_config *c)
{
	return c->source != OTH_SOURCE_WEBCAM && ot_shcam_host_supports(g_host);
}

static void
close_source(struct oth_source *s)
{
	if (s->kind == OTH_SRC_WEBCAM) {
		ot_capture_close(s->cap);
		s->cap = NULL;
	} else if (s->kind == OTH_SRC_SHARED) {
		ot_shcam_close(s->sh);
		s->sh = NULL;
	}
	s->kind = OTH_SRC_NONE;
}

//! Note a failed shared open: when to try again, and one log line per new reason.
static void
shared_failed(xrt_result_t r, bool webcam_fallback)
{
	const int64_t now = ot_monotonic_ns();
	ot_lock(&g_h.lock);
	const bool new_reason = g_h.shared_last_code != (int32_t)r;
	g_h.shared_last_code = (int32_t)r;
	// Consent refused / not authorized: asking again would prompt again. Not supported: an in-process
	// runtime, which has no camera manager, for the life of the instance (spec §4d.4). Everything else may
	// pass.
	if (r == XRT_ERROR_STEREO_CAMERA_CONSENT_REFUSED || r == XRT_ERROR_NOT_AUTHORIZED ||
	    r == XRT_ERROR_FEATURE_NOT_SUPPORTED) {
		g_h.shared_refused = true;
	}
	g_h.shared_retry_ns = now + (webcam_fallback ? OTH_SHARED_RETRY_WITH_WEBCAM_NS : OTH_SHARED_RETRY_NS);
	ot_unlock(&g_h.lock);
	if (new_reason) {
		log_line("shared stereo camera not opened: %s (%d)%s", ot_shcam_result_str(r), (int)r,
		         webcam_fallback ? "; using a webcam" : "");
	}
}

//! Try the display's shared camera. True when it opened.
static bool
open_shared(const struct oth_config *c, struct oth_source *s)
{
	const int64_t now = ot_monotonic_ns();
	ot_lock(&g_h.lock);
	const bool skip = g_h.shared_refused || now < g_h.shared_retry_ns;
	ot_unlock(&g_h.lock);
	if (skip || !want_shared(c)) {
		return false;
	}
	struct ot_shcam *sh = NULL;
	struct ot_shcam_info info;
	const xrt_result_t r = ot_shcam_open(g_host, OTH_ID, c->shared_fps, &sh, &info);
	if (r != XRT_SUCCESS) {
		shared_failed(r, c->source == OTH_SOURCE_AUTO);
		return false;
	}
	if (info.frame_orientation_deg != 0 && info.frame_orientation_deg != 0xFFFFFFFFu) {
		// Rotated frames: the camera frame's axes would need the same rotation, which this provider does not
		// apply. Publishing would put the hands rotated in display space; decline the shared camera instead.
		ot_shcam_close(sh);
		ot_lock(&g_h.lock);
		g_h.shared_refused = true;
		ot_unlock(&g_h.lock);
		log_line("shared stereo camera '%s': its frames are rotated by %u deg, which this provider does not "
		         "support: not used",
		         info.name, info.frame_orientation_deg);
		return false;
	}
	ot_lock(&g_h.lock);
	g_h.shared_last_code = 0;
	ot_unlock(&g_h.lock);
	s->kind = OTH_SRC_SHARED;
	s->sh = sh;
	s->sh_info = info;
	s->have_generation = false;
	s->opened_ns = ot_monotonic_ns();
	s->last_frame_ns = 0;
	s->stereo = c->stereo && info.baseline_m > 0.0f && info.k.f > 0.0f;
	// The camera pose names the pair (its centre); the frames are the LEFT eye's, which sits half a baseline
	// toward the camera frame's +X (the image's left: the right eye is the image-right one, ADR-043).
	s->eye_offset[0] = 0.5f * info.baseline_m;
	s->eye_offset[1] = 0.0f;
	s->eye_offset[2] = 0.0f;
	ot_copy_str(s->key, sizeof(s->key), info.key);
	ot_copy_str(s->name, sizeof(s->name), info.name);
	log_line("shared stereo camera '%s' (%s): %ux%u per eye, %.0f Hz cap, f %.1f px, baseline %.1f mm%s",
	         info.name, info.key, info.eye_width, info.eye_height, (double)info.max_frame_rate, (double)info.k.f,
	         (double)info.baseline_m * 1000.0, s->stereo ? ", stereo hand scale on" : ", one eye only");
	return true;
}

/*!
 * Try a webcam. True when it opened. @p fatal: the OS camera permission is refused (and no other source can
 * serve), so the worker gives up instead of retrying.
 */
static bool
open_webcam(const struct oth_config *c, struct oth_source *s, char *err, size_t err_size, bool *fatal)
{
	*fatal = false;
	if (c->source == OTH_SOURCE_SHARED) {
		snprintf(err, err_size, "SOURCE=shared: waiting for the display's shared camera");
		return false;
	}
	if (strncmp(c->device, "file:", 5) != 0 && !s->permission_checked) {
		if (!ot_capture_resolve(c->device, &s->cam, err, err_size)) {
			return false; // do not ask for a permission that nothing needs
		}
		enum ot_camera_auth auth = ot_capture_authorization();
		if (auth == OT_CAMERA_NOT_DETERMINED) {
			set_state(OTH_STATE_STARTING, "waiting for the camera permission prompt");
			auth = ot_capture_request_access(c->permission_timeout_ms, &g_h.stop);
		}
		if (auth != OT_CAMERA_AUTHORIZED) {
			snprintf(
			    err, err_size, "%s",
			    auth == OT_CAMERA_RESTRICTED
			        ? "a policy restricts camera access"
			        : "allow it in " OT_CAMERA_PERMISSION_WHERE ", then restart the app");
			*fatal = !want_shared(c);
			return false;
		}
		s->permission_checked = true;
	}
	if (!ot_capture_open_selected(c->device, &c->req, &g_h.stop, &s->cam, &s->cap, s->choice, sizeof(s->choice))) {
		ot_copy_str(err, err_size, s->choice);
		return false;
	}
	s->kind = OTH_SRC_WEBCAM;
	s->opened_ns = ot_monotonic_ns();
	s->first_frame_ns = 0;
	s->stereo = false;
	memset(s->eye_offset, 0, sizeof(s->eye_offset));
	ot_copy_str(s->key, sizeof(s->key), s->cam.key);
	ot_copy_str(s->name, sizeof(s->name), s->cam.name);
	return true;
}

//! The pose the hands are mapped with: the runtime's answer, moved to the eye the frames come from.
static void
effective_pose(const struct oth_source *s, const struct ot_cam_pose *pose, struct ot_cam_pose *out)
{
	*out = *pose;
	if (s->kind == OTH_SRC_SHARED) {
		float d[3];
		ot_quat_rotate(pose->q, s->eye_offset, d);
		out->t[0] += d[0];
		out->t[1] += d[1];
		out->t[2] += d[2];
		// The display's rectified calibration is the focal length; a webcam calibration's scale does not apply.
		out->focal_scale = 1.0f;
	}
}

/*!
 * A source just opened: its pinhole, its pose, a fresh tracker state. The webcam's pinhole comes from HFOV_DEG;
 * the shared camera's from its rectified calibration (HFOV_DEG only when it carries none).
 */
static void
adopt_source(const struct oth_config *c,
             struct oth_source *src,
             struct ot_intrinsics *k,
             struct ot_cam_pose *pose_raw,
             struct ot_cam_pose *pose,
             struct ot_hand_tracker *tracker,
             struct ot_hands *hands)
{
	if (src->kind == OTH_SRC_WEBCAM) {
		uint32_t w, h;
		float fps;
		ot_capture_mode(src->cap, &w, &h, &fps);
		(void)ot_intrinsics_from_hfov(w, h, c->hfov_deg, k); // RUNNING with its first frame
	} else {
		*k = src->sh_info.k;
		if (!(k->f > 0.0f)) {
			(void)ot_intrinsics_from_hfov(src->sh_info.eye_width, src->sh_info.eye_height, c->hfov_deg, k);
			log_line("the shared camera carries no calibration: HFOV_DEG %.0f, one eye only",
			         (double)c->hfov_deg);
		}
		set_state(OTH_STATE_STARTING, "shared camera open, waiting for its first frame");
	}
	ot_lock(&g_h.lock);
	ot_copy_str(g_h.camera_name, sizeof(g_h.camera_name), src->name);
	ot_copy_str(g_h.camera_key, sizeof(g_h.camera_key), src->key);
	ot_unlock(&g_h.lock);
	memset(pose_raw, 0, sizeof(*pose_raw));
	read_pose(src->key, pose_raw, true);
	effective_pose(src, pose_raw, pose);
	// The palm detector loses hands on grey frames that the landmark model then holds: detect lower there, and
	// let the landmark presence (PRESENCE_MIN) confirm.
	ot_hand_tracker_set_detect_min(tracker, src->kind == OTH_SRC_SHARED ? c->shared_detect_min
	                                                                    : c->tracker.detect_min_score);
	ot_hand_tracker_reset(tracker);
	ot_hands_reset(hands);
}

/*!
 * LOG_FRAMES=1: one line per analysed frame, the raw data of a camera-coverage test. Per observed hand: where it
 * is in the image (the middle knuckle, normalised 0..1, origin top-left of the frame the models saw) and its box,
 * flagged "edge" when it touches the border (the hand leaves the view there). Per side: whether it was published
 * and where, in display space.
 */
static void
log_frame(const struct oth_source *src,
          const struct ot_image *img,
          const struct ot_hand_result *res,
          const struct ot_hand_state out[2],
          int64_t capture_ns,
          int64_t lat_ns)
{
	static uint64_t index = 0; // the worker thread only
	const float w = (float)(img->width > 0 ? img->width : 1), h = (float)(img->height > 0 ? img->height : 1);
	char buf[1024];
	size_t n =
	    (size_t)snprintf(buf, sizeof(buf), "frame %llu t %.3f s %s: %s, %u hand(s)", (unsigned long long)++index,
	                     (double)capture_ns * 1e-9, src->kind == OTH_SRC_SHARED ? "shared" : "webcam",
	                     res->detected ? "detector ran" : "followed", res->count);
	if (res->detected && n < sizeof(buf)) {
		n += (size_t)snprintf(buf + n, sizeof(buf) - n, " (palms %u, best score %.2f)", res->palms,
		                      (double)res->best_raw_score);
	}
	for (uint32_t i = 0; i < res->count && n < sizeof(buf); i++) {
		const struct ot_hand_obs *o = &res->hands[i];
		float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
		for (int j = 0; j < OT_HAND_LM_COUNT; j++) {
			x0 = o->lm[j][0] < x0 ? o->lm[j][0] : x0;
			y0 = o->lm[j][1] < y0 ? o->lm[j][1] : y0;
			x1 = o->lm[j][0] > x1 ? o->lm[j][0] : x1;
			y1 = o->lm[j][1] > y1 ? o->lm[j][1] : y1;
		}
		const bool edge = x0 < 0.02f * w || y0 < 0.02f * h || x1 > 0.98f * w || y1 > 0.98f * h;
		n += (size_t)snprintf(buf + n, sizeof(buf) - n,
		                      " | hand %u: P(right) %.2f, presence %.2f, knuckle (%.2f, %.2f), box %.2f-%.2f x "
		                      "%.2f-%.2f%s",
		                      o->track_id, (double)o->right_mean, (double)o->presence,
		                      (double)(o->lm[OT_HL_MIDDLE_MCP][0] / w),
		                      (double)(o->lm[OT_HL_MIDDLE_MCP][1] / h), (double)(x0 / w), (double)(x1 / w),
		                      (double)(y0 / h), (double)(y1 / h), edge ? " edge" : "");
	}
	for (int s = 0; s < 2 && n < sizeof(buf); s++) {
		if (out[s].active) {
			n += (size_t)snprintf(
			    buf + n, sizeof(buf) - n,
			    " | %s: palm (%.3f, %.3f, %.3f) m, %.0f mm from the camera, pinch %.0f mm%s",
			    s == OT_SIDE_LEFT ? "left" : "right", (double)out[s].joints.pos[OT_HJ_PALM][0],
			    (double)out[s].joints.pos[OT_HJ_PALM][1], (double)out[s].joints.pos[OT_HJ_PALM][2],
			    (double)out[s].depth_m * 1000.0, (double)out[s].pinch_m * 1000.0,
			    out[s].pinching ? " PINCHING" : "");
		}
	}
	if (n < sizeof(buf)) {
		(void)snprintf(buf + n, sizeof(buf) - n, " | %.0f ms capture -> publish", (double)lat_ns * 1e-6);
	}
	log_line("%s", buf);
}

static void
worker(void *arg)
{
	(void)arg;
	ot_thread_set_latency_critical();
	struct oth_config c;
	ot_lock(&g_h.lock);
	c = g_h.cfg;
	ot_unlock(&g_h.lock);
	struct ot_hand_tracker *tracker = NULL;
	struct oth_source src;
	memset(&src, 0, sizeof(src));
	struct ot_frame_buffer fb;
	memset(&fb, 0, sizeof(fb));
	char err[OTH_DETAIL_MAX];
	bool failed = true;
	struct ot_cam_pose pose_raw, pose;
	memset(&pose_raw, 0, sizeof(pose_raw));
	memset(&pose, 0, sizeof(pose));
	struct ot_intrinsics k;
	memset(&k, 0, sizeof(k));
	// Background hands never take a track (ot_hands_admit reads k, the hand-size factor and pose as they change).
	struct ot_hands_admit admit = {.k = &k, .p = &c.hands, .pose = &pose, .last_rejected_m = 0.0f};
	c.tracker.admit = ot_hands_admit;
	c.tracker.admit_user = &admit;

	set_state(OTH_STATE_STARTING, "loading models");
	struct ot_pack pack;
	if (!load_pack(&c, &pack, true, err, sizeof(err))) {
		set_state(OTH_STATE_MODELS_MISSING, "%s", err);
		goto done;
	}
	if (!ensure_ort(&c, err, sizeof(err))) {
		set_state(OTH_STATE_FAILED, "%s", err);
		goto done;
	}
	if (!create_tracker(&c, &pack, strcmp(c.ep, "cpu") == 0, &tracker)) {
		set_state(OTH_STATE_FAILED, "no execution provider could run the models");
		goto done;
	}
	failed = false;

	struct ot_hands hands;
	ot_hands_reset(&hands);
	const float user_scale = c.hands.hand_scale;
	int64_t last_pose_read = 0;
	bool first_reject = true;
	bool first_hand = true;
	uint32_t logged_track[2] = {0, 0};
	uint32_t stereo_frames = 0, stereo_points = 0;
	struct oth_stats stats;
	memset(&stats, 0, sizeof(stats));
	stats.since_ns = ot_monotonic_ns();

	while (!stop_or_idle(&c)) {
		if (src.kind == OTH_SRC_NONE) {
			bool fatal = false;
			if (!open_shared(&c, &src) && !open_webcam(&c, &src, err, sizeof(err), &fatal)) {
				if (fatal) {
					set_state(OTH_STATE_PERMISSION_DENIED, "%s", err);
					failed = true;
					break;
				}
				if (g_h.stop) {
					break;
				}
				set_state(OTH_STATE_NO_CAMERA, "%s", err);
				if (wait_or_stop(&c, 2000)) {
					break;
				}
				continue;
			}
			fb.frame.seq = 0; // a new stream counts from 1 again
			adopt_source(&c, &src, &k, &pose_raw, &pose, tracker, &hands);
			c.hands.hand_scale = user_scale; // a new camera: the stereo factor starts over from the prior
			last_pose_read = ot_monotonic_ns();
		} else if (src.kind == OTH_SRC_WEBCAM && c.source == OTH_SOURCE_AUTO) {
			// A webcam serves while the display's own camera could not be opened: switch when it can.
			struct oth_source sh;
			memset(&sh, 0, sizeof(sh));
			if (open_shared(&c, &sh)) {
				log_line("switching from the webcam to the display's shared camera");
				close_source(&src);
				src = sh;
				adopt_source(&c, &src, &k, &pose_raw, &pose, tracker, &hands);
				c.hands.hand_scale = user_scale;
				last_pose_read = ot_monotonic_ns();
			}
		}

		// One frame.
		struct ot_image img;
		struct ot_shcam_frame sf;
		memset(&img, 0, sizeof(img));
		memset(&sf, 0, sizeof(sf));
		bool have_pair = false;
		int64_t capture_ns = 0;
		if (src.kind == OTH_SRC_WEBCAM) {
			if (!ot_capture_take(src.cap, &fb, 500)) {
				const int64_t t = ot_monotonic_ns();
				const bool silent = src.first_frame_ns == 0 && c.device[0] == '\0' &&
				                    t - src.opened_ns > OT_CAMERA_FIRST_FRAME_NS;
				if (ot_capture_lost(src.cap) || silent) {
					close_source(&src);
					ot_capture_note_lost(&src.cam,
					                     src.first_frame_ns != 0 ? t - src.first_frame_ns : 0);
					if (src.first_frame_ns != 0) {
						set_state(OTH_STATE_NO_CAMERA, "the camera went away");
					}
				}
				continue;
			}
			if (src.first_frame_ns == 0) {
				// Announced on the first frame: a camera another application holds may open and send
				// nothing.
				src.first_frame_ns = ot_monotonic_ns();
				if (strcmp(src.choice, src.logged_choice) != 0) {
					ot_copy_str(src.logged_choice, sizeof(src.logged_choice), src.choice);
					log_line("camera: %s", src.choice);
				}
				uint32_t w, h;
				float fps;
				ot_capture_mode(src.cap, &w, &h, &fps);
				set_state(OTH_STATE_RUNNING, "%s, %ux%u @ %.0f fps, HFOV %.0f deg (f = %.0f px)",
				          src.name, w, h, (double)fps, (double)c.hfov_deg, (double)k.f);
			}
			fb.frame.image.mirrored = c.mirror;
			if (fb.frame.image.width != k.width || fb.frame.image.height != k.height) {
				(void)ot_intrinsics_from_hfov(fb.frame.image.width, fb.frame.image.height, c.hfov_deg,
				                              &k);
			}
			img = fb.frame.image;
			capture_ns = fb.frame.capture_ns;
		} else {
			uint32_t cam_state = 0;
			const enum ot_shcam_take t = ot_shcam_take(src.sh, 100, &sf, &cam_state);
			const int64_t now = ot_monotonic_ns();
			if (t == OT_SHCAM_ENDED) {
				close_source(&src);
				shared_failed(XRT_ERROR_STEREO_CAMERA_STREAM_ENDED, c.source == OTH_SOURCE_AUTO);
				set_state(OTH_STATE_NO_CAMERA, "the shared camera's stream ended");
				continue;
			}
			if (t == OT_SHCAM_TIMEOUT) {
				const int64_t since =
				    now - (src.last_frame_ns != 0 ? src.last_frame_ns : src.opened_ns);
				if (since > OTH_SHARED_STALE_NS) {
					if (cam_state == XRT_STEREO_CAMERA_STATE_WAITING ||
					    cam_state == XRT_STEREO_CAMERA_STATE_AVAILABLE) {
						// Open and silent: the display delivers frames only while a 3D session
						// holds its tracker.
						set_state(
						    OTH_STATE_CAMERA_WAITING,
						    "the display sends its camera's frames only during a 3D session");
					} else if (cam_state == XRT_STEREO_CAMERA_STATE_SUSPENDED) {
						set_state(OTH_STATE_NO_CAMERA,
						          "the shared camera is suspended (session locked, sharing off "
						          "or frames stopped)");
					} else {
						set_state(OTH_STATE_NO_CAMERA, "the shared camera is unavailable");
					}
				}
				continue;
			}
			if (src.have_generation && sf.calibration_generation != src.generation) {
				// The rectified calibration moved: close and reopen to read it (spec §4d.2).
				log_line("the shared camera's calibration changed: reopening");
				close_source(&src);
				continue;
			}
			src.have_generation = true;
			src.generation = sf.calibration_generation;
			set_state(OTH_STATE_RUNNING, "%s (shared), %ux%u per eye, f = %.0f px, baseline %.1f mm",
			          src.name, sf.left.width, sf.left.height, (double)k.f,
			          (double)src.sh_info.baseline_m * 1000.0);
			src.last_frame_ns = now;
			if (sf.left.width != k.width || sf.left.height != k.height) {
				// Frames of another size than the stream opened with: scale the pinhole with them.
				const float sx = (float)sf.left.width / (float)(k.width > 0 ? k.width : 1);
				const float sy = (float)sf.left.height / (float)(k.height > 0 ? k.height : 1);
				k.f *= sx;
				k.cx *= sx;
				k.cy *= sy;
				k.width = sf.left.width;
				k.height = sf.left.height;
			}
			img = sf.left;
			have_pair = src.stereo;
			capture_ns = sf.capture_ns;
		}

		struct ot_hand_result res;
		const int64_t proc0 = ot_monotonic_ns();
		if (!ot_hand_tracker_process(tracker, &img, &res, err, sizeof(err))) {
			if (src.kind == OTH_SRC_SHARED) {
				ot_shcam_release(src.sh, &sf);
			}
			log_line("inference failed (%s): recreating the sessions on the CPU", err);
			ot_hand_tracker_destroy(tracker);
			tracker = NULL;
			if (!create_tracker(&c, &pack, true, &tracker)) {
				set_state(OTH_STATE_FAILED, "no execution provider could run the models");
				failed = true;
				break;
			}
			continue;
		}
		const int64_t now = ot_monotonic_ns();
		if (now - last_pose_read > 2000000000LL) {
			read_pose(src.key, &pose_raw, true); // follows a new calibration without a restart
			effective_pose(&src, &pose_raw, &pose);
			last_pose_read = now;
		}
		// The pair measures the hand-size factor: stereo depth / placed depth on each hand's palm.
		if (have_pair) {
			for (uint32_t i = 0; i < res.count; i++) {
				float cam[OT_HAND_LM_COUNT][3], depth, ratio;
				uint32_t n = 0;
				if (ot_hands_place_camera(&k, &c.hands, &pose, &res.hands[i], cam, &depth) &&
				    ot_stereo_hand_ratio(&sf.left, &sf.right, k.f, src.sh_info.baseline_m,
				                         (const float(*)[3])res.hands[i].lm, (const float(*)[3])cam,
				                         &ratio, &n)) {
					c.hands.hand_scale = ot_stereo_scale_update(c.hands.hand_scale, ratio, 0.1f);
					stereo_frames++;
					stereo_points += n;
				}
			}
		}
		if (src.kind == OTH_SRC_SHARED) {
			ot_shcam_release(src.sh, &sf);
		}
		struct ot_hand_state out[2];
		ot_hands_update(&hands, &k, &c.hands, &pose, &res, capture_ns, out);
		publish(out);
		const int64_t lat = ot_monotonic_ns() - capture_ns;
		if (c.stats_s > 0) {
			// Diagnostics, once per track: the model's handedness against the 3D shape's
			// (ot_hand_chirality), and where the hand sits in the image (is it inside the camera's view?).
			for (int s = 0; s < 2; s++) {
				if (out[s].active && out[s].track_id != logged_track[s]) {
					logged_track[s] = out[s].track_id;
					const int ch = ot_hand_chirality((const float(*)[3])out[s].points);
					log_line(
					    "hand track %u -> %s: model handedness P(right) %.2f, 3D shape %s, %.0f mm "
					    "from the "
					    "camera, size %.0f mm",
					    out[s].track_id, s == OT_SIDE_LEFT ? "left" : "right",
					    (double)out[s].right_mean,
					    ch > 0   ? "right"
					    : ch < 0 ? "left"
					             : "undecided",
					    (double)out[s].depth_m * 1000.0,
					    (double)ot_hand_size_m((const float(*)[3])out[s].points) * 1000.0);
				}
			}
		}
		if (first_hand && (out[0].active || out[1].active)) {
			first_hand = false;
			const struct ot_hand_state *s = out[0].active ? &out[0] : &out[1];
			log_line(
			    "first hand (%s): palm (%.3f, %.3f, %.3f) m, %.0f mm from the camera, %.0f ms capture -> "
			    "publish",
			    out[0].active ? "left" : "right", (double)s->joints.pos[OT_HJ_PALM][0],
			    (double)s->joints.pos[OT_HJ_PALM][1], (double)s->joints.pos[OT_HJ_PALM][2],
			    (double)s->depth_m * 1000.0, (double)lat * 1e-6);
		}
		if (c.log_frames) {
			log_frame(&src, &img, &res, out, capture_ns, lat);
		}
		stats.frames++;
		stats.hands += res.count;
		stats.detects += res.detected ? 1u : 0u;
		for (int s = 0; s < 2; s++) {
			if (out[s].active) {
				stats.palm_n[s]++;
				for (int ax = 0; ax < 3; ax++) {
					const double v = out[s].joints.pos[OT_HJ_PALM][ax];
					stats.palm_sum[s][ax] += v;
					stats.palm_sq[s][ax] += v * v;
				}
			}
		}
		if (res.rejected > 0) {
			stats.rejected += res.rejected;
			stats.rejected_m = admit.last_rejected_m;
			if (first_reject) {
				first_reject = false;
				log_line("a hand %.0f mm from the camera is farther than MAX_DISTANCE_MM (%.0f): not the "
				         "user's, ignored",
				         (double)admit.last_rejected_m * 1000.0, (double)c.hands.max_distance_m * 1000.0);
			}
		}
		stats.det_ms += res.ms_detect;
		stats.lm_ms += res.ms_landmarks;
		stats.proc_ms += (double)(ot_monotonic_ns() - proc0) * 1e-6;
		stats.lat_ms += (double)lat * 1e-6;
		if (c.stats_s > 0 && ot_monotonic_ns() - stats.since_ns >= (int64_t)c.stats_s * 1000000000LL) {
			if (src.kind == OTH_SRC_SHARED) {
				log_line(
				    "stats stereo: hand-size factor %.3f (HAND_SCALE %.2f), %u measured hands, %.1f "
				    "palm points "
				    "each",
				    (double)c.hands.hand_scale, (double)user_scale, stereo_frames,
				    stereo_frames > 0 ? (double)stereo_points / stereo_frames : 0.0);
				stereo_frames = 0;
				stereo_points = 0;
			}
			stats_flush(&stats);
		}
	}
	if (!failed) {
		struct ot_hand_state none[2];
		memset(none, 0, sizeof(none));
		publish(none);
		set_state(OTH_STATE_IDLE, g_h.stop ? NULL : "no joint locate for %u s: camera closed", c.idle_s);
	}

done:
	close_source(&src);
	ot_frame_buffer_free(&fb);
	ot_hand_tracker_destroy(tracker);
	ot_lock(&g_h.lock);
	g_h.thread_done = true;
	if (failed) {
		g_h.retry_after_ns = ot_monotonic_ns() + OTH_RETRY_NS;
	} else if (g_h.presence == XRT_INPUT_PROVIDER_PRESENCE_ABSENT) {
		// Ended without a camera (none yet, a stream waiting for a 3D session, suspended): nobody locates an
		// ABSENT provider's joints, so nothing would start this thread again. Offer PRESENT again later.
		g_h.absent_retry_ns = ot_monotonic_ns() + OTH_ABSENT_RETRY_NS;
	}
	ot_unlock(&g_h.lock);
}

//! Someone wants hands now: note it, and start the thread if it is not running. Non-blocking.
static void
demand(void)
{
	const int64_t now = ot_monotonic_ns();
	ot_lock(&g_h.lock);
	g_h.last_demand_ns = now;
	if (!g_h.probed || g_h.stoppers > 0 || (g_h.thread_running && !g_h.thread_done) || now < g_h.retry_after_ns) {
		ot_unlock(&g_h.lock);
		return;
	}
	if (g_h.thread_running) {
		// The previous worker returned: take its handle (clearing thread_running hands the join to us
		// alone), join it outside the lock (immediate), then decide again.
		const ot_thread old = g_h.thread;
		g_h.thread_running = false;
		g_h.thread_done = false;
		ot_unlock(&g_h.lock);
		ot_thread_join(old);
		ot_lock(&g_h.lock);
		if (!g_h.probed || g_h.stoppers > 0 || g_h.thread_running) {
			ot_unlock(&g_h.lock);
			return;
		}
	}
	// Started under the lock, so thread_running and the handle change together for every reader.
	g_h.stop = false;
	g_h.thread_done = false;
	ot_thread t;
	memset(&t, 0, sizeof(t));
	const bool ok = ot_thread_start(&t, worker, NULL);
	if (ok) {
		g_h.thread = t;
		g_h.thread_running = true;
	} else {
		g_h.retry_after_ns = now + OTH_RETRY_NS;
	}
	ot_unlock(&g_h.lock);
	if (!ok) {
		log_line("cannot start the hands thread");
	}
}

//! Stop the worker and wait for it. Exactly one caller joins a given worker; demand starts none meanwhile.
static void
hub_stop(void)
{
	ot_lock(&g_h.lock);
	const bool running = g_h.thread_running;
	const ot_thread t = g_h.thread;
	g_h.stop = true;
	g_h.thread_running = false; // the join is ours
	g_h.stoppers++;
	ot_unlock(&g_h.lock);
	if (running) {
		ot_thread_join(t);
	}
	ot_lock(&g_h.lock);
	g_h.thread_done = false;
	g_h.stoppers--;
	ot_unlock(&g_h.lock);
}

/*
 *
 * The devices.
 *
 */

enum
{
	// Input slots of a CONTROLLERS=1 device (khr/simple_controller + the hand).
	IN_SELECT = 0,
	IN_MENU,
	IN_GRIP,
	IN_AIM,
	IN_HT,
	IN_PALM,
	IN_COUNT,
};

struct oth_device
{
	struct xrt_device base;
	struct xrt_tracking_origin origin;
	struct xrt_input inputs[IN_COUNT];
	struct xrt_output outputs[1];
	int side; //!< OT_SIDE_*
	bool controllers;
	enum xrt_input_name ht_name;
};

static struct oth_device *
oth_device(struct xrt_device *xdev)
{
	return (struct oth_device *)xdev;
}

//! A copy of one side's newest hand, inactive when stale relative to @p at_ns.
static void
snapshot(int side, int64_t at_ns, struct ot_hand_state *out)
{
	ot_lock(&g_h.lock);
	*out = g_h.hands[side];
	ot_unlock(&g_h.lock);
	if (out->active && at_ns - out->capture_ns > OTH_STALE_NS + g_h.cfg.predict_max_ns) {
		out->active = false;
	}
}

//! Seconds to extrapolate from the frame to @p at_ns, clamped to [0, PREDICT_MAX_MS].
static float
predict_dt(const struct ot_hand_state *s, int64_t at_ns)
{
	int64_t d = at_ns - s->capture_ns;
	d = d < 0 ? 0 : d;
	d = d > g_h.cfg.predict_max_ns ? g_h.cfg.predict_max_ns : d;
	return (float)((double)d * 1e-9);
}

static void
fill_relation(const float pos[3], const float rot[4], const float vel[3], float dt, struct xrt_space_relation *r)
{
	r->pose.position.x = pos[0] + vel[0] * dt;
	r->pose.position.y = pos[1] + vel[1] * dt;
	r->pose.position.z = pos[2] + vel[2] * dt;
	r->pose.orientation.x = rot[0];
	r->pose.orientation.y = rot[1];
	r->pose.orientation.z = rot[2];
	r->pose.orientation.w = rot[3];
	r->linear_velocity.x = vel[0];
	r->linear_velocity.y = vel[1];
	r->linear_velocity.z = vel[2];
	r->relation_flags = (enum xrt_space_relation_flags)(
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	    XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT |
	    XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT);
}

static xrt_result_t
dev_get_hand_tracking(struct xrt_device *xdev,
                      enum xrt_input_name name,
                      int64_t at_timestamp_ns,
                      struct xrt_hand_joint_set *out_value,
                      int64_t *out_timestamp_ns)
{
	struct oth_device *d = oth_device(xdev);
	if (name != d->ht_name) {
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}
	demand();
	memset(out_value, 0, sizeof(*out_value));
	*out_timestamp_ns = at_timestamp_ns;
	struct ot_hand_state s;
	snapshot(d->side, at_timestamp_ns, &s);
	if (!s.active) {
		out_value->is_active = false;
		return XRT_SUCCESS;
	}
	// Joints are absolute in the device's (RIG_LOCAL) space; the hand pose is the identity. The whole hand
	// moves rigidly with the palm's velocity to the requested time.
	out_value->hand_pose.pose.orientation.w = 1.0f;
	out_value->hand_pose.relation_flags = (enum xrt_space_relation_flags)(
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	    XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT);
	const float dt = predict_dt(&s, at_timestamp_ns);
	for (int j = 0; j < OT_HJ_COUNT; j++) {
		struct xrt_hand_joint_value *v = &out_value->values.hand_joint_set_default[j];
		fill_relation(s.joints.pos[j], s.joints.rot[j], s.palm_velocity, dt, &v->relation);
		v->radius = s.joints.radius[j];
	}
	out_value->is_active = true;
	return XRT_SUCCESS;
}

static xrt_result_t
dev_get_tracked_pose(struct xrt_device *xdev,
                     enum xrt_input_name name,
                     int64_t at_timestamp_ns,
                     struct xrt_space_relation *out_relation)
{
	struct oth_device *d = oth_device(xdev);
	memset(out_relation, 0, sizeof(*out_relation));
	if (name != XRT_INPUT_SIMPLE_GRIP_POSE && name != XRT_INPUT_SIMPLE_AIM_POSE &&
	    name != XRT_INPUT_GENERIC_PALM_POSE) {
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}
	if (d->controllers) {
		demand();
	}
	struct ot_hand_state s;
	snapshot(d->side, at_timestamp_ns, &s);
	if (!s.active) {
		return XRT_SUCCESS; // no flags: not tracked
	}
	// Grip, aim and palm: the palm joint (-Z along the hand toward the fingers, +Y out of its back).
	fill_relation(s.joints.pos[OT_HJ_PALM], s.joints.rot[OT_HJ_PALM], s.palm_velocity,
	              predict_dt(&s, at_timestamp_ns), out_relation);
	return XRT_SUCCESS;
}

static xrt_result_t
dev_update_inputs(struct xrt_device *xdev)
{
	struct oth_device *d = oth_device(xdev);
	if (!d->controllers) {
		return XRT_SUCCESS;
	}
	demand();
	const int64_t now = ot_monotonic_ns();
	struct ot_hand_state s;
	snapshot(d->side, now, &s);
	for (int i = 0; i < IN_COUNT; i++) {
		d->inputs[i].timestamp = now;
	}
	d->inputs[IN_SELECT].value.boolean = s.active && s.pinching;
	d->inputs[IN_MENU].value.boolean = false;
	return XRT_SUCCESS;
}

static xrt_result_t
dev_set_output(struct xrt_device *xdev, enum xrt_output_name name, const struct xrt_output_value *value)
{
	// Hands have no haptics: accept and drop, so apps can bind the haptic action unconditionally.
	(void)xdev;
	(void)name;
	(void)value;
	return XRT_SUCCESS;
}

// Every other slot: not implemented (the runtime may call any slot it finds non-NULL).
static xrt_result_t
ni_face(struct xrt_device *x, enum xrt_input_name n, int64_t t, struct xrt_facial_expression_set *o)
{
	(void)x;
	(void)n;
	(void)t;
	(void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_body_skeleton(struct xrt_device *x, enum xrt_input_name n, struct xrt_body_skeleton *o)
{
	(void)x;
	(void)n;
	(void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_body_joints(struct xrt_device *x, enum xrt_input_name n, int64_t t, struct xrt_body_joint_set *o)
{
	(void)x;
	(void)n;
	(void)t;
	(void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_reset_body(struct xrt_device *x)
{
	(void)x;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_body_height(struct xrt_device *x, float h)
{
	(void)x;
	(void)h;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_output_limits(struct xrt_device *x, struct xrt_output_limits *l)
{
	(void)x;
	(void)l;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_presence(struct xrt_device *x, bool *p)
{
	(void)x;
	(void)p;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_begin_planes(struct xrt_device *x, const struct xrt_plane_detector_begin_info_ext *b, uint64_t id, uint64_t *o)
{
	(void)x;
	(void)b;
	(void)id;
	(void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_destroy_planes(struct xrt_device *x, uint64_t id)
{
	(void)x;
	(void)id;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_plane_state(struct xrt_device *x, uint64_t id, enum xrt_plane_detector_state_ext *s)
{
	(void)x;
	(void)id;
	(void)s;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_planes(struct xrt_device *x, uint64_t id, struct xrt_plane_detections_ext *d)
{
	(void)x;
	(void)id;
	(void)d;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_view_poses(struct xrt_device *x,
              const struct xrt_vec3 *e,
              int64_t t,
              uint32_t n,
              struct xrt_space_relation *h,
              struct xrt_fov *f,
              struct xrt_pose *p)
{
	(void)x;
	(void)e;
	(void)t;
	(void)n;
	(void)h;
	(void)f;
	(void)p;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_distortion(struct xrt_device *x, uint32_t v, float a, float b, struct xrt_uv_triplet *o)
{
	(void)x;
	(void)v;
	(void)a;
	(void)b;
	(void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_visibility_mask(struct xrt_device *x, enum xrt_visibility_mask_type t, uint32_t v, struct xrt_visibility_mask **m)
{
	(void)x;
	(void)t;
	(void)v;
	(void)m;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_ref_space(struct xrt_device *x, enum xrt_reference_space_type t, enum xrt_input_name n, bool u)
{
	(void)x;
	(void)t;
	(void)n;
	(void)u;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static bool
ni_form_factor(struct xrt_device *x, enum xrt_form_factor f)
{
	(void)x;
	(void)f;
	return false;
}
static xrt_result_t
ni_battery(struct xrt_device *x, bool *p, bool *c, float *v)
{
	(void)x;
	(void)p;
	(void)c;
	(void)v;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_brightness(struct xrt_device *x, float *b)
{
	(void)x;
	(void)b;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_set_brightness(struct xrt_device *x, float b, bool r)
{
	(void)x;
	(void)b;
	(void)r;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_feature(struct xrt_device *x, enum xrt_device_feature_type t)
{
	(void)x;
	(void)t;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_set_property(struct xrt_device *x, enum xrt_device_property_id p, int32_t v)
{
	(void)x;
	(void)p;
	(void)v;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_property(struct xrt_device *x, enum xrt_device_property_id p, int32_t *v)
{
	(void)x;
	(void)p;
	(void)v;
	return XRT_ERROR_NOT_IMPLEMENTED;
}

static void
dev_destroy(struct xrt_device *xdev)
{
	free(xdev);
	// The last device gone (the app's instance torn down): nobody can locate joints any more, so stop
	// the worker and close the camera now instead of at IDLE_S or process exit.
	ot_lock(&g_h.lock);
	const bool last = g_live_devices > 0 && --g_live_devices == 0;
	ot_unlock(&g_h.lock);
	if (last) {
		hub_stop();
	}
}

static struct xrt_device *
create_device(int side, bool controllers)
{
	struct oth_device *d = (struct oth_device *)calloc(1, sizeof(*d));
	if (d == NULL) {
		return NULL;
	}
	const bool left = side == OT_SIDE_LEFT;
	struct xrt_device *b = &d->base;
	d->side = side;
	d->controllers = controllers;
	d->ht_name = left ? XRT_INPUT_HT_UNOBSTRUCTED_LEFT : XRT_INPUT_HT_UNOBSTRUCTED_RIGHT;

	// Display-plane relative (spec §4b.4): no stage height, no mount offset; the runtime anchors the origin
	// at the initial rig. The camera's pose in display space is applied before publishing.
	d->origin.type = XRT_TRACKING_TYPE_RIG_LOCAL;
	d->origin.initial_offset.orientation.w = 1.0f;
	snprintf(d->origin.name, sizeof(d->origin.name), "%s", "Open Tracking Hands (display plane)");
	b->tracking_origin = &d->origin;

	if (controllers) {
		static const enum xrt_input_name k_in[IN_COUNT] = {
		    XRT_INPUT_SIMPLE_SELECT_CLICK, XRT_INPUT_SIMPLE_MENU_CLICK,    XRT_INPUT_SIMPLE_GRIP_POSE,
		    XRT_INPUT_SIMPLE_AIM_POSE,     XRT_INPUT_HT_UNOBSTRUCTED_LEFT, XRT_INPUT_GENERIC_PALM_POSE};
		for (int i = 0; i < IN_COUNT; i++) {
			d->inputs[i].active = true;
			d->inputs[i].name = k_in[i];
		}
		d->inputs[IN_HT].name = d->ht_name;
		b->input_count = IN_COUNT;
		d->outputs[0].name = XRT_OUTPUT_NAME_SIMPLE_VIBRATION;
		b->output_count = 1;
		b->outputs = d->outputs;
		b->name = XRT_DEVICE_SIMPLE_CONTROLLER;
		b->device_type = left ? XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER : XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER;
		b->supported.orientation_tracking = true;
		b->supported.position_tracking = true;
	} else {
		d->inputs[0].active = true;
		d->inputs[0].name = d->ht_name;
		b->input_count = 1;
		b->name = XRT_DEVICE_HAND_TRACKER;
		b->device_type = XRT_DEVICE_TYPE_HAND_TRACKER;
	}
	b->inputs = d->inputs;
	b->supported.hand_tracking = true;
	snprintf(b->str, sizeof(b->str), "Open Tracking %s Hand%s", left ? "Left" : "Right",
	         controllers ? " (controller)" : "");
	snprintf(b->serial, sizeof(b->serial), "OPEN-TRACKING-HAND-%s", left ? "L" : "R");

	b->update_inputs = dev_update_inputs;
	b->get_tracked_pose = dev_get_tracked_pose;
	b->get_hand_tracking = dev_get_hand_tracking;
	b->get_face_tracking = ni_face;
	b->get_body_skeleton = ni_body_skeleton;
	b->get_body_joints = ni_body_joints;
	b->reset_body_tracking_calibration = ni_reset_body;
	b->set_body_tracking_calibration_override = ni_body_height;
	b->set_output = dev_set_output;
	b->get_output_limits = ni_output_limits;
	b->get_presence = ni_presence;
	b->begin_plane_detection_ext = ni_begin_planes;
	b->destroy_plane_detection_ext = ni_destroy_planes;
	b->get_plane_detection_state_ext = ni_plane_state;
	b->get_plane_detections_ext = ni_planes;
	b->get_view_poses = ni_view_poses;
	b->compute_distortion = ni_distortion;
	b->get_visibility_mask = ni_visibility_mask;
	b->ref_space_usage = ni_ref_space;
	b->is_form_factor_available = ni_form_factor;
	b->get_battery_status = ni_battery;
	b->get_brightness = ni_get_brightness;
	b->set_brightness = ni_set_brightness;
	b->begin_feature = ni_feature;
	b->end_feature = ni_feature;
	b->set_property = ni_set_property;
	b->get_property = ni_get_property;
	b->destroy = dev_destroy;
	return b;
}


/*
 *
 * The vtable.
 *
 */

static xrt_result_t
oth_probe(struct xrt_input_plugin_instance **out_inst)
{
	hub_init();
	*out_inst = (struct xrt_input_plugin_instance *)&g_h;
	if (!setting_bool("ENABLE", true)) {
		log_line("declined: ENABLE=0");
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	struct oth_config c;
	read_config(&c);
	char err[512];
	struct ot_pack pack;
	if (!load_pack(&c, &pack, false, err, sizeof(err))) {
		log_line("declined: models missing: %s", err);
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	if (!ensure_ort(&c, err, sizeof(err))) {
		log_line("declined: %s", err);
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	if (c.log_file[0] != '\0' && g_log_fp == NULL) {
		g_log_fp = fopen(c.log_file, "a");
		if (g_log_fp == NULL) {
			log_line("LOG_FILE '%s' cannot be opened: logging to stderr only", c.log_file);
		}
	}
	// Sources, without opening any: the display's shared camera when the runtime offers the slots (whether
	// it opens is known only on demand), and a webcam that enumerates and is not refused by the OS.
	const bool shared = want_shared(&c);
	struct ot_camera_info cam;
	memset(&cam, 0, sizeof(cam));
	bool webcam = false;
	const char *webcam_why = "SOURCE=shared";
	char why[OTH_DETAIL_MAX];
	if (c.source != OTH_SOURCE_SHARED) {
		webcam = ot_capture_resolve(c.device, &cam, why, sizeof(why));
#if OT_HAVE_CAMERA_BACKEND
		webcam_why = why;
#else
		webcam_why = "no webcam backend on this OS yet (only DEVICE=file:<ppm> for tests)";
#endif
		if (webcam && strncmp(cam.key, "file:", 5) != 0) {
			const enum ot_camera_auth a = ot_capture_authorization();
			if (a == OT_CAMERA_DENIED || a == OT_CAMERA_RESTRICTED) {
				webcam = false;
				webcam_why = a == OT_CAMERA_DENIED ? "camera permission denied for this process "
				                                     "(" OT_CAMERA_PERMISSION_WHERE ")"
				                                   : "camera permission restricted by policy";
			}
		}
	}
	if (!shared && !webcam) {
		log_line("declined: %s; %s", webcam_why,
		         c.source == OTH_SOURCE_WEBCAM ? "SOURCE=webcam"
		                                       : "the runtime offers no shared camera (older runtime)");
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	ot_lock(&g_h.lock);
	g_h.cfg = c;
	g_h.probed = true;
	g_h.webcam_at_probe = webcam;
	g_h.presence = XRT_INPUT_PROVIDER_PRESENCE_PRESENT;
	ot_copy_str(g_h.camera_name, sizeof(g_h.camera_name), webcam ? cam.name : "shared stereo camera");
	ot_copy_str(g_h.camera_key, sizeof(g_h.camera_key), webcam ? cam.key : "");
	ot_unlock(&g_h.lock);
	if (shared && webcam) {
		log_line(
		    "probe: usable — the display's shared camera when the runtime opens it, else camera '%s' (%s); %s",
		    cam.name, cam.key, c.controllers ? "hands + controllers" : "hand joints only");
	} else if (shared) {
		log_line("probe: usable — the display's shared camera, opened on demand (%s); %s", webcam_why,
		         c.controllers ? "hands + controllers" : "hand joints only");
	} else {
		log_line("probe: usable — camera '%s' (%s); %s", cam.name, cam.key,
		         c.controllers ? "hands + controllers" : "hand joints only");
	}
	return XRT_SUCCESS;
}

static xrt_result_t
oth_create_devices(struct xrt_input_plugin_instance *inst,
                   struct xrt_device **out_devices,
                   uint32_t max_count,
                   uint32_t *out_count)
{
	(void)inst;
	*out_count = 0;
	if (max_count < 2) {
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}
	ot_lock(&g_h.lock);
	const bool controllers = g_h.cfg.controllers;
	ot_unlock(&g_h.lock);
	struct xrt_device *l = create_device(OT_SIDE_LEFT, controllers);
	struct xrt_device *r = create_device(OT_SIDE_RIGHT, controllers);
	if (l == NULL || r == NULL) {
		free(l);
		free(r);
		return XRT_ERROR_ALLOCATION;
	}
	out_devices[0] = l;
	out_devices[1] = r;
	*out_count = 2;
	ot_lock(&g_h.lock);
	g_live_devices += 2;
	ot_unlock(&g_h.lock);
	return XRT_SUCCESS;
}

static enum xrt_input_provider_presence
oth_get_presence(struct xrt_input_plugin_instance *inst)
{
	(void)inst;
	if (!g_hub_ready) {
		return XRT_INPUT_PROVIDER_PRESENCE_UNKNOWN;
	}
	ot_lock(&g_h.lock);
	// ABSENT for a reason that may have passed (no camera yet, a stream that waited for a 3D session), and no
	// thread to find out: offer PRESENT again, so an app's next locate starts the thread and tries the camera.
	if (g_h.presence == XRT_INPUT_PROVIDER_PRESENCE_ABSENT && g_h.absent_retry_ns != 0 &&
	    !(g_h.thread_running && !g_h.thread_done) && ot_monotonic_ns() >= g_h.absent_retry_ns) {
		g_h.absent_retry_ns = 0;
		g_h.presence = XRT_INPUT_PROVIDER_PRESENCE_PRESENT;
	}
	const enum xrt_input_provider_presence p = g_h.presence;
	ot_unlock(&g_h.lock);
	return p;
}

#ifdef XRT_INPUT_PLUGIN_IFACE_HAS_GET_ENGAGED_NS
/*!
 * The last time @p hand pinched (ADR-034 Amendment 6), for the controller role. Hand joints alone
 * (CONTROLLERS=0) publish no controllers, so they never engage. Each call is demand: the runtime
 * makes it while it resolves roles for a live app, and a closed camera could not see the pinch that
 * takes the role back from the keyboard and mouse.
 */
static int64_t
oth_get_engaged_ns(struct xrt_input_plugin_instance *inst, uint32_t hand)
{
	(void)inst;
	if (!g_hub_ready || hand > XRT_INPUT_PLUGIN_HAND_RIGHT || !g_h.cfg.controllers) {
		return 0;
	}
	demand();
	ot_lock(&g_h.lock);
	const int64_t t = g_h.engaged_ns[hand == XRT_INPUT_PLUGIN_HAND_LEFT ? OT_SIDE_LEFT : OT_SIDE_RIGHT];
	ot_unlock(&g_h.lock);
	return t;
}
#endif

static void
oth_destroy(struct xrt_input_plugin_instance *inst)
{
	(void)inst;
	if (g_hub_ready) {
		hub_stop();
	}
}

static struct xrt_input_plugin_iface g_iface = {
    .struct_size = sizeof(struct xrt_input_plugin_iface),
    .reserved_0 = 0,
    .id = OTH_ID,
    .display_name = "DXR Open Tracking: hands",
    .vendor = "DisplayXR",
    .version = OTH_VERSION,
    .probe = oth_probe,
    .create_devices = oth_create_devices,
    .destroy = oth_destroy,
    .get_presence = oth_get_presence,
    .describe_settings = describe_settings,
#ifdef XRT_INPUT_PLUGIN_IFACE_HAS_GET_ENGAGED_NS
    // Only against a runtime header that carries the slot (runtime PR #2460, unreleased): built against a
    // release without it, the vtable ends where that release's does and the pinch is not reported.
    .get_engaged_ns = oth_get_engaged_ns,
#endif
};

XRT_INPUT_PLUGIN_EXPORT xrt_result_t
xrtInputPluginNegotiate(uint32_t runtime_api_version,
                        const struct xrt_input_plugin_host_iface *host,
                        struct xrt_input_plugin_iface **out_iface,
                        uint32_t *out_plugin_api_version)
{
	*out_plugin_api_version = XRT_INPUT_PLUGIN_API_VERSION_CURRENT;
	if (runtime_api_version != XRT_INPUT_PLUGIN_API_VERSION_CURRENT) {
		*out_iface = NULL;
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	g_host = host;
	*out_iface = &g_iface;
	return XRT_SUCCESS;
}
