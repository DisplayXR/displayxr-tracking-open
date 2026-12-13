// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Camera capture behind one C interface. Backends:
 *
 *  - `ot_capture_avf.m` — macOS AVFoundation;
 *  - `ot_capture_mf.cpp` — Windows Media Foundation;
 *  - `ot_capture_stub.c` — Linux: no camera yet (V4L2 is a follow-up), so
 *    enumeration finds nothing and the provider declines in probe;
 *  - `ot_capture_file.c` — a "camera" that replays still images (binary PPM),
 *    every OS, selected by `DEVICE=file:<path>`: the hardware-free source of
 *    the fake-host tests. Never a default.
 *
 * Enumeration never lists a display's own tracker camera (ot_camera_refusal.h),
 * so no backend opens one, whatever DEVICE says.
 *
 * Frames are kept in the process (never written anywhere). The backend copies
 * each frame into a latest-wins mailbox; each consumer takes the newest one,
 * so a slow inference drops frames instead of queueing them.
 *
 * One stream per device per process: a second ot_capture_open of the same
 * device (the hands role beside the viewer role, in one process) returns the
 * SAME capture with a reference added, and ot_capture_close drops one. Every
 * consumer sees every frame (each ot_frame_buffer remembers which it took
 * last); the first opener's mode wins. So the two roles light one camera and
 * one privacy indicator, and each runs its own inference on the frames.
 * Timestamps are the CAPTURE time in the runtime's monotonic domain
 * (ot_monotonic_ns), not the arrival time.
 */

#pragma once

#include "ot_face_geom.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OT_CAMERA_KEY_MAX 128
#define OT_CAMERA_NAME_MAX 128
#define OT_CAMERA_LOCATOR_MAX 1024
#define OT_CAMERA_MAX 16

//! This OS has a real camera backend (else only the file camera works).
#if defined(__APPLE__) || defined(_WIN32)
#define OT_HAVE_CAMERA_BACKEND 1
#else
#define OT_HAVE_CAMERA_BACKEND 0
#endif

//! Where the user turns the OS camera permission back on.
#if defined(_WIN32)
#define OT_CAMERA_PERMISSION_WHERE                                                                                     \
	"Settings > Privacy & security > Camera (camera access, and \"Let desktop apps access your camera\")"
#else
#define OT_CAMERA_PERMISSION_WHERE "System Settings > Privacy & Security > Camera"
#endif

//! The picture sizes a camera lists, counted by shape (ot_camera_modes_add, ot_camera_choice.h).
struct ot_camera_modes
{
	uint32_t total;          //!< 0 = not read
	uint32_t wide;           //!< at least 2.5:1: two views side by side
	uint32_t ordinary_small; //!< narrower than 1.9:1, at or below 1920x1080
};

struct ot_camera_info
{
	char key[OT_CAMERA_KEY_MAX];   //!< stable id (AVCaptureDevice uniqueID; MF symbolic link; "file:<file name>")
	char locator[OT_CAMERA_LOCATOR_MAX]; //!< what opens it (the uniqueID; the symbolic link; "file:<path>")
	char name[OT_CAMERA_NAME_MAX]; //!< human name
	bool builtin;                  //!< the machine's own camera
	bool phone;                    //!< a paired phone or tablet (macOS Continuity Camera, Desk View)
	bool open;                     //!< this process has a stream on it (the other role's)
	uint16_t vid, pid;             //!< USB id, 0 when unknown
	struct ot_camera_modes modes;
};

//! The OS camera permission for this process (macOS TCC; Windows privacy switches; Linux always AUTHORIZED).
enum ot_camera_auth
{
	OT_CAMERA_AUTHORIZED = 0,
	OT_CAMERA_NOT_DETERMINED = 1, //!< the OS asks the user on first use
	OT_CAMERA_DENIED = 2,
	OT_CAMERA_RESTRICTED = 3, //!< a policy forbids it
};

struct ot_capture_request
{
	uint32_t width, height, fps; //!< the best mode at or below this is chosen, else the smallest
};

struct ot_frame
{
	struct ot_image image; //!< valid until the next ot_capture_take on the same ot_frame_buffer
	int64_t capture_ns;    //!< capture time, runtime monotonic domain
	int64_t arrival_ns;    //!< when the backend got it (latency diagnostics)
	uint64_t seq;
};

//! The consumer's own copy of a frame.
struct ot_frame_buffer
{
	uint8_t *data;
	size_t cap;
	struct ot_frame frame;
};

struct ot_capture;

/*
 * Enumeration and permission: never open a device.
 */

//! Cameras present now (the real backend only; a `file:` device is resolved by ot_capture_resolve).
uint32_t
ot_capture_enumerate(struct ot_camera_info *out, uint32_t max);

/*!
 * Which device @p sel names: NULL / "" = the automatic choice
 * (ot_camera_choice.h); all digits = that index; "file:<path>" = the file
 * camera (exists?); anything else = the first whose name contains it
 * (case-insensitive). False with the reason in @p why (may be NULL).
 *
 * Opens nothing, so on Windows a camera whose sizes were never read may be
 * named here and passed over by ot_capture_open_selected.
 */
bool
ot_capture_resolve(const char *sel, struct ot_camera_info *out, char *why, size_t why_size);

enum ot_camera_auth
ot_capture_authorization(void);

/*!
 * Ask the OS for permission (macOS: the TCC prompt, attributed to the
 * process's responsible app). Blocks up to @p timeout_ms, polling @p cancel.
 */
enum ot_camera_auth
ot_capture_request_access(uint32_t timeout_ms, volatile bool *cancel);

/*
 * Streaming.
 */

//! Open @p cam, or add a reference to the stream this process already has on it.
bool
ot_capture_open(const struct ot_camera_info *cam,
                const struct ot_capture_request *req,
                struct ot_capture **out,
                char *err,
                size_t err_size);

/*!
 * Choose and open the camera for @p sel: what both roles use. When the first
 * choice does not open, the next suitable one is tried; a camera that failed
 * is left alone for a growing time (ot_camera_choice.h). Call it again every
 * couple of seconds while it returns false: the list of cameras is read each
 * time, so a camera that is plugged in is tried at once.
 *
 * On Windows the sizes of a camera that is not known yet are read once per
 * connection, which opens the device without starting it.
 *
 * @p text gets one line: the camera used and the ones skipped with the reason,
 * or why none opened. The same situation gives the same text: log it only when
 * it changes. @p cancel is checked between cameras.
 */
bool
ot_capture_open_selected(const char *sel,
                         const struct ot_capture_request *req,
                         volatile bool *cancel,
                         struct ot_camera_info *cam,
                         struct ot_capture **out,
                         char *text,
                         size_t text_size);

//! With DEVICE empty, a camera that sends no picture for this long is given up for the next one.
#define OT_CAMERA_FIRST_FRAME_NS (10LL * 1000000000LL)

/*!
 * An opened camera stopped (or never sent a picture: @p worked_ns = 0): it
 * waits before it is opened again, so the next ot_capture_open_selected tries
 * another one. Close the stream first.
 */
void
ot_capture_note_lost(const struct ot_camera_info *cam, int64_t worked_ns);

//! The mode actually opened.
void
ot_capture_mode(const struct ot_capture *c, uint32_t *w, uint32_t *h, float *fps);

/*!
 * Copy the newest frame newer than @p buf's into @p buf, waiting up to
 * @p timeout_ms. False on timeout (or when the device is gone).
 */
bool
ot_capture_take(struct ot_capture *c, struct ot_frame_buffer *buf, uint32_t timeout_ms);

//! The device disappeared or the session failed.
bool
ot_capture_lost(const struct ot_capture *c);

//! Drop one reference; the stream stops with the last.
void
ot_capture_close(struct ot_capture *c);

void
ot_frame_buffer_free(struct ot_frame_buffer *buf);


/*
 * The mailbox the backends share (ot_capture_common.c).
 */

struct ot_mailbox;

struct ot_mailbox *
ot_mailbox_create(void);
void
ot_mailbox_destroy(struct ot_mailbox *mb);
//! Producer: copy a frame in (any thread).
void
ot_mailbox_put(struct ot_mailbox *mb,
               const uint8_t *data,
               uint32_t w,
               uint32_t h,
               uint32_t stride,
               enum ot_pixel_format fmt,
               int64_t capture_ns,
               int64_t arrival_ns);
bool
ot_mailbox_take(struct ot_mailbox *mb, struct ot_frame_buffer *buf, uint32_t timeout_ms);
void
ot_mailbox_set_lost(struct ot_mailbox *mb);
bool
ot_mailbox_lost(struct ot_mailbox *mb);

/*
 * The file camera (ot_capture_file.c), shared by every OS.
 */

bool
ot_capture_file_resolve(const char *path, struct ot_camera_info *out);
bool
ot_capture_file_open(const char *path,
                     const struct ot_capture_request *req,
                     struct ot_capture **out,
                     char *err,
                     size_t err_size);
bool
ot_capture_is_file(const struct ot_capture *c);

//! Read a binary PPM (P6, maxval 255). Caller frees *data.
bool
ot_ppm_read(const char *path, uint8_t **data, uint32_t *w, uint32_t *h);

#ifdef __cplusplus
}
#endif
