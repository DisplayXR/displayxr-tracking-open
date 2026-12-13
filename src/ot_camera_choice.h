// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Which camera to open, and what to do when it does not open (pure,
 *         every OS; both roles go through it via ot_capture_open_selected).
 *
 * With DEVICE empty the choice is automatic. A camera falls in one of three
 * classes, from its USB id and the picture sizes it lists:
 *
 *  - SKIP: a stereo camera, which puts both eyes in one picture (tracking
 *    would see two faces, or one squeezed). Either a known USB id, or EVERY
 *    size it lists is at least 2.5 times as wide as high: two 5:4, 4:3, 16:10
 *    or 16:9 views side by side. No single-view webcam offers only such sizes.
 *    Also a paired iPhone or iPad (macOS Continuity Camera, Desk View): using
 *    it wakes somebody's phone, which only the user may ask for.
 *  - LAST: it may be a stereo camera, or its sizes could not be read. It lists
 *    no ordinary size (narrower than 1.9:1) at or below 1920x1080: a stereo
 *    camera with each eye squeezed to half width has an ordinary shape, so
 *    the shape alone cannot tell, but webcams always offer a small size too.
 *    Uncertain, so it is used only when nothing better opens: never lost.
 *  - SUITABLE: everything else.
 *
 * The order is: a camera this process already has open (the other role's),
 * then SUITABLE before LAST, the machine's own camera before an external one,
 * and the system's order. A camera that fails waits (2 s, doubling to 30 s)
 * and the next one is tried at once. The records follow the list of connected
 * cameras: a newly plugged camera is tried at once, and unplugging one forgets
 * its failures.
 *
 * An explicit DEVICE is always honoured, whatever the class. A display's own
 * tracker camera (ot_camera_refusal.h) is never in the list, so it is never
 * chosen either way.
 */

#pragma once

#include "ot_capture.h"

#ifdef __cplusplus
extern "C" {
#endif

//! First wait after a failure; doubles up to the maximum.
#define OT_CAMERA_BACKOFF_MIN_MS 2000u
#define OT_CAMERA_BACKOFF_MAX_MS 30000u
//! A camera that worked this long starts over from the first wait when it fails.
#define OT_CAMERA_WORKED_NS (30LL * 1000000000LL)
//! Sizes that could not be read are asked for again after this.
#define OT_CAMERA_MODES_RETRY_NS (30LL * 1000000000LL)

enum ot_camera_class
{
	OT_CAMERA_SUITABLE = 0,
	OT_CAMERA_LAST, //!< uncertain: only when nothing better opens
	OT_CAMERA_SKIP, //!< a stereo camera or a paired phone: never automatically
};

//! Count one listed picture size.
void
ot_camera_modes_add(struct ot_camera_modes *m, uint32_t w, uint32_t h);

/*!
 * The USB id macOS reports: @p model_id "... VendorID_1234 ProductID_5678" (decimal), else the low 32 bits of
 * a @p unique_id "0x<location><vid><pid>". False when neither carries one.
 */
bool
ot_parse_mac_vid_pid(const char *model_id, const char *unique_id, uint16_t *vid, uint16_t *pid);

//! The class of @p cam; @p why (may be NULL) gets the reason, "" for SUITABLE.
enum ot_camera_class
ot_camera_classify(const struct ot_camera_info *cam, const char **why);

//! What is remembered about one connected camera.
struct ot_camera_record
{
	char locator[OT_CAMERA_LOCATOR_MAX];
	struct ot_camera_modes modes; //!< read once per connection (Windows)
	int64_t modes_retry_ns;       //!< do not read them again before this; 0 = not tried
	bool failed;
	int64_t retry_ns; //!< a failed camera is not opened before this
	uint32_t backoff_ms;
	char why[256]; //!< why it failed
};

struct ot_camera_memory
{
	struct ot_camera_record rec[OT_CAMERA_MAX];
	uint32_t count;
};

//! Follow the list of connected cameras: forget the ones that are gone, add the new ones.
void
ot_camera_memory_sync(struct ot_camera_memory *mem, const struct ot_camera_info *cams, uint32_t n);

struct ot_camera_record *
ot_camera_memory_find(struct ot_camera_memory *mem, const char *locator);

/*!
 * The camera did not open, or stopped after @p worked_ns of pictures (0 = none came). A camera that is already
 * waiting keeps its time (both roles report the loss of a stream they share).
 */
void
ot_camera_record_failed(struct ot_camera_record *rec, const char *why, int64_t worked_ns, int64_t now_ns);

//! It opened. The wait it had reached is kept until it has worked for a while.
void
ot_camera_record_opened(struct ot_camera_record *rec);

/*!
 * THE choice. @p sel is the DEVICE setting: NULL / "" = automatic, all digits = an index, else a substring of the
 * name or a key. @p mem (may be NULL) holds the failures. The index of the camera to open now, or -1 when there is
 * none: nothing matches, or every candidate is waiting.
 */
int
ot_camera_choose(
    const char *sel, const struct ot_camera_info *cams, uint32_t n, const struct ot_camera_memory *mem, int64_t now_ns);

/*!
 * One line for the log: the camera @p chosen (-1 = none), and the ones skipped or failed with the reason. The same
 * situation always gives the same text, so a caller logs it only when it changes.
 */
void
ot_camera_describe(const char *sel,
                   const struct ot_camera_info *cams,
                   uint32_t n,
                   const struct ot_camera_memory *mem,
                   int chosen,
                   char *out,
                   size_t out_size);

//! One capture mode, for ot_camera_mode_better.
struct ot_camera_mode
{
	uint32_t width, height;
	double fps;
};

/*!
 * Is @p a a better mode than @p b for @p req? A side-by-side shape loses to an ordinary one (unless the request has
 * that shape itself); then a mode at or below the request wins, the largest first, then the highest rate. A camera
 * with nothing at or below the request gives its smallest mode.
 */
bool
ot_camera_mode_better(const struct ot_camera_mode *a,
                      const struct ot_camera_mode *b,
                      const struct ot_capture_request *req);

#ifdef __cplusplus
}
#endif
