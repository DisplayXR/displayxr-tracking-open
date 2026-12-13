// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Unit tests of the camera choice: the pure rules (which camera, which
 *         mode), then ot_capture_open_selected over a scripted backend: the
 *         fall-through to the next camera, the waits, plug and unplug, two
 *         roles on one camera. No real camera is listed or opened.
 *
 *     open-tracking-camera-tests <case>
 */

#include "ot_camera_choice.h"
#include "ot_capture_impl.h"
#include "ot_platform.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0;

static void
check(bool ok, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	printf("[%s] ", ok ? "PASS" : "FAIL");
	vprintf(fmt, ap);
	printf("\n");
	va_end(ap);
	if (!ok) {
		g_fail++;
	}
}

/*
 * The scripted backend.
 */

struct fake_cam
{
	struct ot_camera_info info; //!< what enumeration says; modes are in `modes`
	struct ot_camera_modes modes;
	bool modes_in_list; //!< like macOS: the enumeration has the sizes
	bool modes_fail;
	const char *open_error; //!< NULL = opens
	uint32_t opens, reads;
};

static struct fake_cam *g_cams[8];
static uint32_t g_cam_count = 0;

static void
plug(struct fake_cam *a, struct fake_cam *b, struct fake_cam *c)
{
	g_cam_count = 0;
	struct fake_cam *const all[] = {a, b, c};
	for (int i = 0; i < 3; i++) {
		if (all[i] != NULL) {
			g_cams[g_cam_count++] = all[i];
		}
	}
}

static struct fake_cam *
fake_find(const char *locator)
{
	for (uint32_t i = 0; i < g_cam_count; i++) {
		if (strcmp(g_cams[i]->info.locator, locator) == 0) {
			return g_cams[i];
		}
	}
	return NULL;
}

uint32_t
ot_capture_platform_enumerate(struct ot_camera_info *out, uint32_t max)
{
	uint32_t n = 0;
	for (; n < g_cam_count && n < max; n++) {
		out[n] = g_cams[n]->info;
		if (g_cams[n]->modes_in_list) {
			out[n].modes = g_cams[n]->modes;
		}
	}
	return n;
}

bool
ot_capture_platform_read_modes(const struct ot_camera_info *cam, struct ot_camera_modes *out)
{
	struct fake_cam *f = fake_find(cam->locator);
	f->reads++;
	*out = f->modes;
	return !f->modes_fail;
}

static void
fake_close(struct ot_capture *c)
{
	(void)c;
}

static const struct ot_capture_ops g_fake_ops = {fake_close};

bool
ot_capture_platform_open(const struct ot_camera_info *cam,
                         const struct ot_capture_request *req,
                         struct ot_capture **out,
                         char *err,
                         size_t err_size)
{
	(void)req;
	struct fake_cam *f = fake_find(cam->locator);
	f->opens++;
	*out = NULL;
	if (f->open_error != NULL) {
		snprintf(err, err_size, "%s", f->open_error);
		return false;
	}
	*out = ot_capture_alloc();
	(*out)->ops = &g_fake_ops;
	return true;
}

enum ot_camera_auth
ot_capture_platform_authorization(void)
{
	return OT_CAMERA_AUTHORIZED;
}

enum ot_camera_auth
ot_capture_platform_request_access(uint32_t timeout_ms, volatile bool *cancel)
{
	(void)timeout_ms;
	(void)cancel;
	return OT_CAMERA_AUTHORIZED;
}

/*
 * The cameras.
 */

static struct fake_cam
camera(const char *name, uint16_t vid, uint16_t pid, bool builtin, const uint32_t (*sizes)[2], uint32_t count)
{
	struct fake_cam f;
	memset(&f, 0, sizeof(f));
	ot_copy_str(f.info.name, sizeof(f.info.name), name);
	snprintf(f.info.locator, sizeof(f.info.locator), "\\\\?\\usb#vid_%04x&pid_%04x&mi_00#%s", vid, pid, name);
	ot_copy_str(f.info.key, sizeof(f.info.key), f.info.locator);
	f.info.vid = vid;
	f.info.pid = pid;
	f.info.builtin = builtin;
	for (uint32_t i = 0; i < count; i++) {
		ot_camera_modes_add(&f.modes, sizes[i][0], sizes[i][1]);
	}
	return f;
}

#define COUNT(a) (uint32_t)(sizeof(a) / sizeof((a)[0]))

static const uint32_t k_webcam_sizes[][2] = {{1920, 1080}, {1280, 720}, {640, 480}, {320, 240}};
static const uint32_t k_4k_webcam_sizes[][2] = {{3840, 2160}, {1920, 1080}, {1280, 720}, {640, 360}};
static const uint32_t k_4k_only[][2] = {{3840, 2160}};
static const uint32_t k_sbs_only[][2] = {{1280, 480}};
static const uint32_t k_sbs_many[][2] = {{2560, 960}, {2560, 720}, {1280, 480}, {640, 240}};
static const uint32_t k_panorama[][2] = {{3840, 1080}, {1920, 1080}, {1280, 720}};
static const uint32_t k_1080_only[][2] = {{1920, 1080}};

static struct fake_cam
eyes(void)
{
	return camera("SpatialLabs Eyes", 0x0733, 0x011a, false, k_4k_only, 1);
}

static struct fake_cam
webcam(void)
{
	return camera("USB Webcam", 0x1111, 0x0001, false, k_webcam_sizes, COUNT(k_webcam_sizes));
}

//! What a list of cameras gives, with their sizes known.
static int
pick(const char *sel, const struct fake_cam *a, const struct fake_cam *b)
{
	struct ot_camera_info cams[2];
	uint32_t n = 0;
	cams[n] = a->info;
	cams[n++].modes = a->modes;
	if (b != NULL) {
		cams[n] = b->info;
		cams[n++].modes = b->modes;
	}
	return ot_camera_choose(sel, cams, n, NULL, 0);
}

static void
test_choice(void)
{
	const struct fake_cam e = eyes(), w = webcam();
	const struct fake_cam own = camera("Integrated Camera", 0x2222, 1, true, k_webcam_sizes, COUNT(k_webcam_sizes));
	const struct fake_cam uhd = camera("4K Webcam", 0x3333, 1, false, k_4k_webcam_sizes, COUNT(k_4k_webcam_sizes));
	const struct fake_cam sbs = camera("USB Camera", 0x4444, 1, false, k_sbs_only, COUNT(k_sbs_only));
	const struct fake_cam sbs2 = camera("3D Camera", 0x4444, 2, false, k_sbs_many, COUNT(k_sbs_many));
	const struct fake_cam squeezed = camera("Other Camera", 0x5555, 1, false, k_4k_only, 1);
	const struct fake_cam pano = camera("Panorama", 0x6666, 1, false, k_panorama, COUNT(k_panorama));
	const struct fake_cam grabber = camera("HDMI", 0x7777, 1, false, k_1080_only, 1);
	const struct fake_cam unread = camera("Unread", 0x8888, 1, false, NULL, 0);

	check(pick("", &e, &w) == 1, "a known stereo camera first, then a webcam: the webcam");
	check(pick(NULL, &w, &e) == 0, "a webcam first, then the stereo camera: the webcam");
	check(pick("", &e, NULL) == -1, "only the stereo camera: none");
	check(pick("", &w, &own) == 1, "the built-in camera goes before an external one");
	check(pick("", &own, &w) == 0, "  in either order");
	check(pick("", &sbs, NULL) == -1, "a camera with 1280x480 only: none");
	check(pick("", &sbs2, &w) == 1, "a camera with side-by-side sizes only is skipped");
	check(pick("", &uhd, &w) == 0, "a 4K webcam with ordinary sizes keeps its place");
	check(pick("", &uhd, NULL) == 0, "  and is chosen alone");
	check(pick("", &squeezed, &w) == 1, "an unknown camera with 3840x2160 only goes after a webcam");
	check(pick("", &squeezed, NULL) == 0, "  but is not lost");
	check(pick("", &pano, &w) == 0, "a panorama camera with ordinary sizes too keeps its place");
	check(pick("", &grabber, &w) == 0, "a camera with 1920x1080 only keeps its place");
	check(pick("", &unread, &w) == 1, "a camera whose sizes are unknown goes after a webcam");
	check(pick("", &unread, NULL) == 0, "  but is not lost");
	check(pick("", &unread, &e) == 0, "  and goes before a stereo camera, which is never chosen");

	struct fake_cam phone = camera("Somebody's iPhone Camera", 0, 0, false, k_webcam_sizes, COUNT(k_webcam_sizes));
	phone.info.phone = true;
	check(pick("", &phone, &w) == 1 && pick("", &w, &phone) == 0, "a paired phone is skipped for a webcam");
	check(pick("", &phone, NULL) == -1, "  and never chosen, also when it is the only camera");
	check(pick("iphone", &phone, &w) == 0 && pick("0", &phone, &w) == 0, "  but DEVICE selects it");
	struct fake_cam named = phone;
	named.info.phone = false;
	check(pick("", &named, &w) == 0, "  the system's property decides, not the name");

	check(pick("spatiallabs", &e, &w) == 0, "DEVICE by name: the stereo camera, because the user says so");
	check(pick("0", &e, &w) == 0, "DEVICE by index: the same");
	check(pick("3D", &w, &sbs2) == 1, "DEVICE names a camera with side-by-side sizes: honoured");
	check(pick("1", &e, &w) == 1 && pick("2", &e, &w) == -1, "an index out of the list matches nothing");
	check(pick("no such", &e, &w) == -1, "a name that matches nothing: none, not another camera");

	struct ot_camera_info cams[2] = {e.info, w.info};
	cams[0].modes = e.modes;
	cams[1].modes = w.modes;
	char text[512];
	ot_camera_describe("", cams, 2, NULL, 1, text, sizeof(text));
	check(strcmp(text,
	             "using 'USB Webcam'; skipped 'SpatialLabs Eyes': a stereo camera (known USB id), set DEVICE to "
	             "use it") == 0,
	      "one line: %s", text);
	ot_camera_describe("eyes", cams, 2, NULL, 0, text, sizeof(text));
	check(strcmp(text, "using 'SpatialLabs Eyes', as DEVICE asks, although it is a stereo camera (known USB id)") ==
	          0,
	      "one line: %s", text);

	uint16_t vid = 0, pid = 0;
	check(ot_parse_mac_vid_pid("UVC Camera VendorID_1843 ProductID_282", "x", &vid, &pid) && vid == 0x0733 &&
	          pid == 0x011a,
	      "USB id from a macOS model id (%04x:%04x)", vid, pid);
	check(ot_parse_mac_vid_pid(NULL, "0x14200000733011a", &vid, &pid) && vid == 0x0733 && pid == 0x011a,
	      "  from a macOS unique id (%04x:%04x)", vid, pid);
	check(!ot_parse_mac_vid_pid("FaceTime HD Camera", "47B4B64B-7067-4B9C-AD2B-AE273A71F4B5", &vid, &pid),
	      "  none in a UUID");
}

static void
test_mode(void)
{
	const struct ot_capture_request req = {1280, 720, 30};
	const struct ot_camera_mode hd = {1280, 720, 30.0}, hd60 = {1280, 720, 60.0}, hd15 = {1280, 720, 15.0},
	                            vga = {640, 480, 30.0}, fhd = {1920, 1080, 30.0}, uhd = {3840, 2160, 60.0},
	                            sbs = {1280, 480, 30.0}, sbs_hd = {2560, 720, 30.0};
#define BETTER(a, b) (ot_camera_mode_better(&(a), &(b), &req) && !ot_camera_mode_better(&(b), &(a), &req))
	check(BETTER(hd, vga), "the largest at or below the request");
	check(BETTER(hd, hd15), "then the highest rate");
	check(BETTER(hd, hd60) && BETTER(vga, hd60), "a rate above the request only when nothing else fits");
	check(BETTER(vga, fhd), "a size above the request only when nothing else fits");
	check(BETTER(fhd, uhd), "  then the smallest");
	check(BETTER(vga, sbs) && BETTER(fhd, sbs), "an ordinary shape before a side-by-side one");
	check(BETTER(sbs, sbs_hd), "a camera with side-by-side modes only still opens, at the size that fits");
	check(!ot_camera_mode_better(&hd, &hd, &req), "equal modes: the first listed stays");
	const struct ot_capture_request wide = {1280, 480, 30};
	check(ot_camera_mode_better(&sbs, &vga, &wide), "a side-by-side request gets that shape");
}

#define SEC 1000000000LL

static const struct ot_capture_request g_req = {1280, 720, 30};

//! One attempt at time @p now; the name of what opened (and its stream), "" for none.
static const char *
attempt(const char *sel, int64_t now, struct ot_capture **cap, char *text, size_t text_size)
{
	static struct ot_camera_info cam;
	if (!ot_capture_open_selected_at(sel, &g_req, NULL, &cam, cap, text, text_size, now)) {
		return "";
	}
	return cam.name;
}

static void
test_open(void)
{
	char text[512], text2[512];
	struct ot_capture *cap = NULL, *cap2 = NULL;

	// A stereo camera first, then a webcam.
	struct fake_cam e = eyes(), w = webcam();
	plug(&e, &w, NULL);
	check(strcmp(attempt("", 0, &cap, text, sizeof(text)), "USB Webcam") == 0, "the webcam opens: %s", text);
	check(e.opens == 0 && e.reads == 0, "the known stereo camera is not touched, not even for its sizes");
	ot_capture_close(cap);

	// Only the stereo camera: never opened, however often it is asked.
	plug(&e, NULL, NULL);
	bool none = true;
	for (int64_t t = 0; t < 300; t += 2) {
		none = none && attempt("", t * SEC, &cap, text, sizeof(text))[0] == '\0';
	}
	check(none && e.opens == 0, "only the stereo camera: never opened: %s", text);
	struct ot_camera_info cam;
	check(!ot_capture_resolve("", &cam, text, sizeof(text)), "  and probe finds none: %s", text);

	// The same one named by DEVICE.
	check(strcmp(attempt("Eyes", 0, &cap, text, sizeof(text)), "SpatialLabs Eyes") == 0 && e.opens == 1,
	      "DEVICE opens it: %s", text);
	ot_capture_close(cap);

	// The first choice is in use: the next one opens in the same attempt.
	struct fake_cam own = camera("Integrated Camera", 0x2222, 1, true, k_webcam_sizes, COUNT(k_webcam_sizes));
	own.open_error = "in use by another application";
	plug(&w, &own, &e);
	w.opens = 0;
	check(strcmp(attempt("", 0, &cap, text, sizeof(text)), "USB Webcam") == 0 && own.opens == 1 && w.opens == 1,
	      "the built-in camera is in use: the next one opens: %s", text);

	// Everything else fails: a paired phone stays asleep, unless DEVICE names it.
	struct fake_cam phone = camera("Somebody's iPhone Camera", 0, 0, false, k_webcam_sizes, COUNT(k_webcam_sizes));
	phone.info.phone = true;
	struct fake_cam broken = camera("Broken Camera", 0x2222, 2, true, k_webcam_sizes, COUNT(k_webcam_sizes));
	broken.open_error = "it did not start";
	struct ot_capture *pcap = NULL;
	plug(&broken, &phone, NULL);
	none = true;
	for (int64_t t = 0; t < 300; t += 2) {
		none = none && attempt("", t * SEC, &pcap, text, sizeof(text))[0] == '\0';
	}
	check(none && broken.opens > 1 && phone.opens == 0 && phone.reads == 0,
	      "the webcam fails: the paired phone is never opened: %s", text);
	check(strcmp(attempt("iPhone", 0, &pcap, text, sizeof(text)), "Somebody's iPhone Camera") == 0 &&
	          phone.opens == 1,
	      "  DEVICE opens it: %s", text);
	ot_capture_close(pcap);
	plug(&w, &own, &e);

	// The second role joins the camera that is open, although the built-in one is free by now.
	own.open_error = NULL;
	check(strcmp(attempt("", 60 * SEC, &cap2, text, sizeof(text)), "USB Webcam") == 0 && cap2 == cap &&
	          w.opens == 1 && own.opens == 1,
	      "the other role uses the open camera");
	ot_capture_close(cap2);
	ot_capture_close(cap);

	// Everything in use: growing waits, the same text each time.
	plug(NULL, NULL, NULL);
	check(attempt("", 0, &cap, text, sizeof(text))[0] == '\0', "no camera: %s", text);
	own.open_error = "in use by another application";
	own.opens = 0;
	plug(&own, NULL, NULL);
	int64_t last = -1;
	char times[128] = "";
	bool same_text = true;
	text2[0] = '\0';
	for (int64_t t = 0; t <= 120; t++) {
		const uint32_t before = own.opens;
		(void)attempt("", t * SEC, &cap, text, sizeof(text));
		same_text = same_text && (text2[0] == '\0' || strcmp(text, text2) == 0);
		ot_copy_str(text2, sizeof(text2), text);
		if (own.opens != before) {
			const size_t len = strlen(times);
			snprintf(times + len, sizeof(times) - len, "%d ", last < 0 ? 0 : (int)(t - last));
			last = t;
		}
	}
	check(strcmp(times, "0 2 4 8 16 30 30 30 ") == 0, "waits between attempts in s: %s", times);
	check(same_text, "the same text at every attempt: %s", text);

	// A webcam is plugged in while the other one waits: tried at once.
	struct fake_cam late = camera("Late Webcam", 0x9999, 1, false, k_webcam_sizes, COUNT(k_webcam_sizes));
	plug(&own, &late, NULL);
	check(strcmp(attempt("", 121 * SEC, &cap, text, sizeof(text)), "Late Webcam") == 0,
	      "a plugged camera opens at once");
	ot_capture_close(cap);

	// Unplug and plug again: the failures are forgotten.
	own.open_error = NULL;
	plug(&late, NULL, NULL);
	ot_capture_note_lost_at(&late.info, 0, 121 * SEC);
	(void)attempt("", 122 * SEC, &cap, text, sizeof(text));
	plug(&own, &late, NULL);
	check(strcmp(attempt("", 122 * SEC, &cap, text, sizeof(text)), "Integrated Camera") == 0,
	      "a camera plugged in again starts afresh");
	ot_capture_close(cap);

	// Opens, but another application takes it (or holds it and no picture comes): the next one.
	ot_capture_note_lost_at(&own.info, 0, 200 * SEC);
	check(strcmp(attempt("", 200 * SEC, &cap, text, sizeof(text)), "Late Webcam") == 0,
	      "a camera that sends nothing is given up: %s", text);
	ot_capture_close(cap);

	// Both roles report the loss of their shared stream: one failure, not two.
	struct fake_cam one = webcam();
	plug(NULL, NULL, NULL);
	(void)attempt("", 0, &cap, text, sizeof(text));
	plug(&one, NULL, NULL);
	(void)attempt("", 0, &cap, text, sizeof(text));
	ot_capture_close(cap);
	ot_capture_note_lost_at(&one.info, SEC, 10 * SEC);
	ot_capture_note_lost_at(&one.info, SEC, 10 * SEC);
	check(attempt("", 11 * SEC, &cap, text, sizeof(text))[0] == '\0', "a lost camera waits");
	check(attempt("", 12 * SEC, &cap, text, sizeof(text))[0] != '\0', "  2 s, also when both roles report it");
	ot_capture_close(cap);

	// Sizes: read once per connection, side-by-side ones are passed over, unreadable ones used last.
	struct fake_cam sbs = camera("USB Camera", 0x4444, 1, false, k_sbs_only, COUNT(k_sbs_only));
	struct fake_cam unread = camera("Unread", 0x8888, 1, false, NULL, 0);
	unread.modes_fail = true;
	plug(&sbs, &unread, NULL);
	for (int64_t t = 0; t < 20; t += 2) {
		check(strcmp(attempt("", t * SEC, &cap, text, sizeof(text)), "Unread") == 0, "t = %d s: %s", (int)t,
		      text);
		ot_capture_close(cap);
	}
	check(sbs.reads == 1 && sbs.opens == 0, "the side-by-side camera: sizes read once, never opened");
	check(unread.reads == 1, "unreadable sizes are not asked for at every attempt");

	// A display's tracker camera is never chosen, not by DEVICE either.
	struct fake_cam tracker = camera("Camera", 0x04f2, 0xb70c, true, k_webcam_sizes, COUNT(k_webcam_sizes));
	plug(&tracker, NULL, NULL);
	check(attempt("", 0, &cap, text, sizeof(text))[0] == '\0' &&
	          attempt("0", 0, &cap, text, sizeof(text))[0] == '\0' &&
	          attempt("Camera", 0, &cap, text, sizeof(text))[0] == '\0' && tracker.opens == 0 && tracker.reads == 0,
	      "a tracker camera is never opened, whatever DEVICE says");
	plug(&tracker, &w, NULL);
	check(strcmp(attempt("", 0, &cap, text, sizeof(text)), "USB Webcam") == 0, "  the webcam beside it is");
	ot_capture_close(cap);
	plug(NULL, NULL, NULL);
}

int
main(int argc, char **argv)
{
	const char *which = argc > 1 ? argv[1] : "all";
	const bool all = strcmp(which, "all") == 0;
	if (all || strcmp(which, "choice") == 0) {
		test_choice();
	}
	if (all || strcmp(which, "mode") == 0) {
		test_mode();
	}
	if (all || strcmp(which, "open") == 0) {
		test_open();
	}
	printf("%s\n", g_fail ? "FAILED" : "ok");
	return g_fail ? 1 : 0;
}
