// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Capture dispatch, device selection and the latest-wins mailbox.
 */

#include "ot_capture_impl.h"
#include "ot_camera_choice.h"
#include "ot_camera_refusal.h"
#include "ot_platform.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct ot_mailbox
{
	ot_mutex lock;
	ot_cond cond;
	uint8_t *data;
	size_t cap;
	uint32_t w, h, stride;
	enum ot_pixel_format fmt;
	int64_t capture_ns, arrival_ns;
	uint64_t seq;
	bool lost;
};

struct ot_mailbox *
ot_mailbox_create(void)
{
	struct ot_mailbox *mb = (struct ot_mailbox *)calloc(1, sizeof(*mb));
	if (mb != NULL) {
		ot_mutex_init(&mb->lock);
		ot_cond_init(&mb->cond);
	}
	return mb;
}

void
ot_mailbox_destroy(struct ot_mailbox *mb)
{
	if (mb == NULL) {
		return;
	}
	ot_cond_destroy(&mb->cond);
	ot_mutex_destroy(&mb->lock);
	free(mb->data);
	free(mb);
}

void
ot_mailbox_put(struct ot_mailbox *mb,
               const uint8_t *data,
               uint32_t w,
               uint32_t h,
               uint32_t stride,
               enum ot_pixel_format fmt,
               int64_t capture_ns,
               int64_t arrival_ns)
{
	const uint32_t bpp = ot_pixel_bytes(fmt);
	const size_t row = (size_t)w * bpp;
	const size_t need = row * h;
	ot_lock(&mb->lock);
	if (mb->cap < need) {
		uint8_t *p = (uint8_t *)realloc(mb->data, need);
		if (p == NULL) {
			ot_unlock(&mb->lock);
			return;
		}
		mb->data = p;
		mb->cap = need;
	}
	for (uint32_t y = 0; y < h; y++) {
		memcpy(mb->data + y * row, data + (size_t)y * stride, row); // tightly packed in the mailbox
	}
	mb->w = w;
	mb->h = h;
	mb->stride = (uint32_t)row;
	mb->fmt = fmt;
	mb->capture_ns = capture_ns;
	mb->arrival_ns = arrival_ns;
	mb->seq++;
	ot_cond_signal(&mb->cond);
	ot_unlock(&mb->lock);
}

bool
ot_mailbox_take(struct ot_mailbox *mb, struct ot_frame_buffer *buf, uint32_t timeout_ms)
{
	const int64_t deadline = ot_monotonic_ns() + (int64_t)timeout_ms * 1000000LL;
	ot_lock(&mb->lock);
	while (mb->seq == buf->frame.seq && !mb->lost) {
		const int64_t left = deadline - ot_monotonic_ns();
		if (left <= 0) {
			ot_unlock(&mb->lock);
			return false;
		}
		(void)ot_cond_wait_ms(&mb->cond, &mb->lock, (uint32_t)((left + 999999) / 1000000));
	}
	if (mb->seq == buf->frame.seq) {
		ot_unlock(&mb->lock);
		return false; // lost
	}
	const size_t need = (size_t)mb->stride * mb->h;
	if (buf->cap < need) {
		uint8_t *p = (uint8_t *)realloc(buf->data, need);
		if (p == NULL) {
			ot_unlock(&mb->lock);
			return false;
		}
		buf->data = p;
		buf->cap = need;
	}
	memcpy(buf->data, mb->data, need);
	struct ot_frame *f = &buf->frame;
	f->image.data = buf->data;
	f->image.width = mb->w;
	f->image.height = mb->h;
	f->image.stride = mb->stride;
	f->image.format = mb->fmt;
	f->image.mirrored = false;
	f->capture_ns = mb->capture_ns;
	f->arrival_ns = mb->arrival_ns;
	f->seq = mb->seq;
	ot_unlock(&mb->lock);
	return true;
}

void
ot_mailbox_set_lost(struct ot_mailbox *mb)
{
	ot_lock(&mb->lock);
	mb->lost = true;
	ot_cond_signal(&mb->cond);
	ot_unlock(&mb->lock);
}

bool
ot_mailbox_lost(struct ot_mailbox *mb)
{
	ot_lock(&mb->lock);
	const bool l = mb->lost;
	ot_unlock(&mb->lock);
	return l;
}

struct ot_capture *
ot_capture_alloc(void)
{
	struct ot_capture *c = (struct ot_capture *)calloc(1, sizeof(*c));
	if (c == NULL) {
		return NULL;
	}
	c->mb = ot_mailbox_create();
	if (c->mb == NULL) {
		free(c);
		return NULL;
	}
	return c;
}

//! The platform's cameras minus a display's own tracker cameras, which are never listed (so never opened).
static uint32_t
enumerate_allowed(struct ot_camera_info *out, uint32_t max)
{
	const uint32_t n = ot_capture_platform_enumerate(out, max);
	uint32_t k = 0;
	for (uint32_t i = 0; i < n && i < max; i++) {
		if (ot_camera_refusal(out[i].name, out[i].locator) != NULL) {
			continue;
		}
		if (k != i) {
			out[k] = out[i];
		}
		k++;
	}
	return k;
}

uint32_t
ot_capture_enumerate(struct ot_camera_info *out, uint32_t max)
{
	return enumerate_allowed(out, max);
}

/*
 * The choice (ot_camera_choice.h), one memory for both roles.
 */

static ot_mutex g_memory_lock = OT_MUTEX_INITIALIZER;
static struct ot_camera_memory g_memory;

//! The cameras present, with what is remembered of their sizes.
static uint32_t
list_cameras(struct ot_camera_info cams[OT_CAMERA_MAX])
{
	const uint32_t n = enumerate_allowed(cams, OT_CAMERA_MAX);
	ot_lock(&g_memory_lock);
	ot_camera_memory_sync(&g_memory, cams, n);
	for (uint32_t i = 0; i < n; i++) {
		const struct ot_camera_record *rec = ot_camera_memory_find(&g_memory, cams[i].locator);
		if (rec != NULL && cams[i].modes.total == 0) {
			cams[i].modes = rec->modes;
		}
	}
	ot_unlock(&g_memory_lock);
	return n;
}

bool
ot_capture_resolve(const char *sel, struct ot_camera_info *out, char *why, size_t why_size)
{
	if (why != NULL && why_size > 0) {
		why[0] = '\0';
	}
	if (sel != NULL && strncmp(sel, "file:", 5) == 0) {
		if (ot_capture_file_resolve(sel + 5, out)) {
			return true;
		}
		if (why != NULL) {
			snprintf(why, why_size, "no camera matches DEVICE='%s'", sel);
		}
		return false;
	}
	struct ot_camera_info cams[OT_CAMERA_MAX];
	const uint32_t n = list_cameras(cams);
	const int i = ot_camera_choose(sel, cams, n, NULL, 0);
	if (i < 0) {
		if (why != NULL) {
			ot_camera_describe(sel, cams, n, NULL, -1, why, why_size);
		}
		return false;
	}
	*out = cams[i];
	return true;
}

enum ot_camera_auth
ot_capture_authorization(void)
{
	return ot_capture_platform_authorization();
}

enum ot_camera_auth
ot_capture_request_access(uint32_t timeout_ms, volatile bool *cancel)
{
	return ot_capture_platform_request_access(timeout_ms, cancel);
}

// The streams this process has open, by locator (ot_capture.h: one per device, shared).
static ot_mutex g_shared_lock = OT_MUTEX_INITIALIZER;
static struct ot_capture *g_shared = NULL;

bool
ot_capture_open(const struct ot_camera_info *cam,
                const struct ot_capture_request *req,
                struct ot_capture **out,
                char *err,
                size_t err_size)
{
	ot_lock(&g_shared_lock);
	for (struct ot_capture *c = g_shared; c != NULL; c = c->next_shared) {
		if (strcmp(c->locator, cam->locator) == 0 && !ot_mailbox_lost(c->mb)) {
			c->refs++;
			*out = c;
			ot_unlock(&g_shared_lock);
			return true;
		}
	}
	// Opening under the lock: a second role asking at the same moment waits for this stream instead of
	// opening the device twice.
	const bool ok = strncmp(cam->locator, "file:", 5) == 0
	                    ? ot_capture_file_open(cam->locator + 5, req, out, err, err_size)
	                    : ot_capture_platform_open(cam, req, out, err, err_size);
	if (ok) {
		ot_copy_str((*out)->locator, sizeof((*out)->locator), cam->locator);
		(*out)->refs = 1;
		(*out)->next_shared = g_shared;
		g_shared = *out;
	}
	ot_unlock(&g_shared_lock);
	return ok;
}

//! Which of @p cams this process streams from (the other role's camera).
static void
mark_open(struct ot_camera_info *cams, uint32_t n)
{
	ot_lock(&g_shared_lock);
	for (const struct ot_capture *c = g_shared; c != NULL; c = c->next_shared) {
		for (uint32_t i = 0; i < n; i++) {
			if (strcmp(c->locator, cams[i].locator) == 0 && !ot_mailbox_lost(c->mb)) {
				cams[i].open = true;
			}
		}
	}
	ot_unlock(&g_shared_lock);
}

//! The sizes of the cameras the choice needs them for: once per connection, never of a known stereo camera.
static void
read_missing_modes(struct ot_camera_info *cams, uint32_t n, volatile bool *cancel, int64_t now_ns)
{
	for (uint32_t i = 0; i < n; i++) {
		if (cancel != NULL && *cancel) {
			return;
		}
		if (cams[i].modes.total != 0 || cams[i].open || ot_camera_classify(&cams[i], NULL) == OT_CAMERA_SKIP) {
			continue;
		}
		ot_lock(&g_memory_lock);
		struct ot_camera_record *rec = ot_camera_memory_find(&g_memory, cams[i].locator);
		const bool due = rec != NULL && now_ns >= rec->modes_retry_ns;
		ot_unlock(&g_memory_lock);
		if (!due) {
			continue;
		}
		struct ot_camera_modes m;
		memset(&m, 0, sizeof(m));
		if (!ot_capture_platform_read_modes(&cams[i], &m)) {
			memset(&m, 0, sizeof(m));
		}
		cams[i].modes = m;
		ot_lock(&g_memory_lock);
		rec = ot_camera_memory_find(&g_memory, cams[i].locator);
		if (rec != NULL) {
			rec->modes = m;
			rec->modes_retry_ns = now_ns + OT_CAMERA_MODES_RETRY_NS;
		}
		ot_unlock(&g_memory_lock);
	}
}

// One role chooses at a time: the other then sees what opened and what failed. Taken before the two locks above.
static ot_mutex g_select_lock = OT_MUTEX_INITIALIZER;

bool
ot_capture_open_selected_at(const char *sel,
                            const struct ot_capture_request *req,
                            volatile bool *cancel,
                            struct ot_camera_info *cam,
                            struct ot_capture **out,
                            char *text,
                            size_t text_size,
                            int64_t now_ns)
{
	*out = NULL;
	if (sel != NULL && strncmp(sel, "file:", 5) == 0) {
		if (!ot_capture_resolve(sel, cam, text, text_size) ||
		    !ot_capture_open(cam, req, out, text, text_size)) {
			return false;
		}
		snprintf(text, text_size, "using %s", cam->name);
		return true;
	}
	const bool automatic = sel == NULL || sel[0] == '\0';
	struct ot_camera_info cams[OT_CAMERA_MAX];
	int i = -1;
	ot_lock(&g_select_lock);
	const uint32_t n = list_cameras(cams);
	mark_open(cams, n);
	if (automatic) {
		read_missing_modes(cams, n, cancel, now_ns);
	}
	for (;;) {
		ot_lock(&g_memory_lock);
		i = cancel != NULL && *cancel ? -1 : ot_camera_choose(sel, cams, n, &g_memory, now_ns);
		ot_unlock(&g_memory_lock);
		if (i < 0) {
			break;
		}
		char err[256] = "";
		const bool ok = ot_capture_open(&cams[i], req, out, err, sizeof(err));
		ot_lock(&g_memory_lock);
		struct ot_camera_record *rec = ot_camera_memory_find(&g_memory, cams[i].locator);
		if (rec != NULL && ok) {
			ot_camera_record_opened(rec);
		} else if (rec != NULL) {
			ot_camera_record_failed(rec, err, 0, now_ns); // not chosen again in this loop
		}
		ot_unlock(&g_memory_lock);
		if (ok) {
			*cam = cams[i];
			break;
		}
		if (rec == NULL) {
			i = -1;
			break;
		}
	}
	ot_lock(&g_memory_lock);
	ot_camera_describe(sel, cams, n, &g_memory, i, text, text_size);
	ot_unlock(&g_memory_lock);
	ot_unlock(&g_select_lock);
	return i >= 0;
}

bool
ot_capture_open_selected(const char *sel,
                         const struct ot_capture_request *req,
                         volatile bool *cancel,
                         struct ot_camera_info *cam,
                         struct ot_capture **out,
                         char *text,
                         size_t text_size)
{
	return ot_capture_open_selected_at(sel, req, cancel, cam, out, text, text_size, ot_monotonic_ns());
}

void
ot_capture_note_lost_at(const struct ot_camera_info *cam, int64_t worked_ns, int64_t now_ns)
{
	ot_lock(&g_memory_lock);
	struct ot_camera_record *rec = ot_camera_memory_find(&g_memory, cam->locator);
	if (rec != NULL) {
		ot_camera_record_failed(rec,
		                        worked_ns > 0 ? "it stopped sending pictures"
		                                      : "it sent no picture (another application may be using it)",
		                        worked_ns, now_ns);
	}
	ot_unlock(&g_memory_lock);
}

void
ot_capture_note_lost(const struct ot_camera_info *cam, int64_t worked_ns)
{
	ot_capture_note_lost_at(cam, worked_ns, ot_monotonic_ns());
}

void
ot_capture_mode(const struct ot_capture *c, uint32_t *w, uint32_t *h, float *fps)
{
	*w = c->width;
	*h = c->height;
	*fps = c->fps;
}

bool
ot_capture_take(struct ot_capture *c, struct ot_frame_buffer *buf, uint32_t timeout_ms)
{
	return ot_mailbox_take(c->mb, buf, timeout_ms);
}

bool
ot_capture_lost(const struct ot_capture *c)
{
	return ot_mailbox_lost(c->mb);
}

bool
ot_capture_is_file(const struct ot_capture *c)
{
	return c != NULL && c->is_file;
}

void
ot_capture_close(struct ot_capture *c)
{
	if (c == NULL) {
		return;
	}
	ot_lock(&g_shared_lock);
	if (c->refs > 1) {
		c->refs--;
		ot_unlock(&g_shared_lock);
		return;
	}
	for (struct ot_capture **p = &g_shared; *p != NULL; p = &(*p)->next_shared) {
		if (*p == c) {
			*p = c->next_shared;
			break;
		}
	}
	ot_unlock(&g_shared_lock);
	if (c->ops != NULL && c->ops->close != NULL) {
		c->ops->close(c);
	}
	ot_mailbox_destroy(c->mb);
	free(c);
}

void
ot_frame_buffer_free(struct ot_frame_buffer *buf)
{
	free(buf->data);
	memset(buf, 0, sizeof(*buf));
}
