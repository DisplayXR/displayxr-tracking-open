// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The camera choice, see ot_camera_choice.h.
 */

#include "ot_camera_choice.h"

#include "ot_platform.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

//! USB stereo cameras whose sizes do not give them away. Numbers only, like ot_camera_refusal.c.
static const uint16_t k_stereo_vid_pid[][2] = {
    {0x0733, 0x011a}, // one mode, 3840x2160: both eyes squeezed into a 16:9 picture
};

//! Two views side by side: at least 2.5:1 (two 5:4 views). The widest single-view shape in use is 21:9.
static bool
is_wide(uint32_t w, uint32_t h)
{
	return (uint64_t)w * 2u >= (uint64_t)h * 5u;
}

void
ot_camera_modes_add(struct ot_camera_modes *m, uint32_t w, uint32_t h)
{
	if (w == 0 || h == 0) {
		return;
	}
	m->total++;
	if (is_wide(w, h)) {
		m->wide++;
	} else if ((uint64_t)w * 10u < (uint64_t)h * 19u && w <= 1920 && h <= 1080) {
		m->ordinary_small++;
	}
}

static bool
number_after(const char *s, const char *key, int base, uint16_t *out)
{
	const char *p = s != NULL ? strstr(s, key) : NULL;
	if (p == NULL) {
		return false;
	}
	p += strlen(key);
	char *end = NULL;
	const unsigned long v = strtoul(p, &end, base);
	if (end == p || v > 0xFFFFu) {
		return false;
	}
	*out = (uint16_t)v;
	return true;
}

bool
ot_parse_mac_vid_pid(const char *model_id, const char *unique_id, uint16_t *vid, uint16_t *pid)
{
	uint16_t v = 0, p = 0;
	if (number_after(model_id, "VendorID_", 10, &v) && number_after(model_id, "ProductID_", 10, &p)) {
		*vid = v;
		*pid = p;
		return true;
	}
	if (unique_id == NULL || strncmp(unique_id, "0x", 2) != 0) {
		return false;
	}
	// "0x" + the location without leading zeros + 4 digits of vendor + 4 of product.
	const size_t len = strlen(unique_id + 2);
	if (len <= 8 || len > 16 || strspn(unique_id + 2, "0123456789abcdefABCDEF") != len) {
		return false;
	}
	const unsigned long low = strtoul(unique_id + 2 + (len - 8), NULL, 16);
	*vid = (uint16_t)(low >> 16);
	*pid = (uint16_t)(low & 0xFFFFu);
	return true;
}

enum ot_camera_class
ot_camera_classify(const struct ot_camera_info *cam, const char **why)
{
	const char *dummy;
	if (why == NULL) {
		why = &dummy;
	}
	if (cam->phone) {
		*why = "a paired iPhone or iPad (Continuity Camera or Desk View)";
		return OT_CAMERA_SKIP;
	}
	for (size_t i = 0; i < sizeof(k_stereo_vid_pid) / sizeof(k_stereo_vid_pid[0]); i++) {
		if (cam->vid == k_stereo_vid_pid[i][0] && cam->pid == k_stereo_vid_pid[i][1]) {
			*why = "a stereo camera (known USB id)";
			return OT_CAMERA_SKIP;
		}
	}
	const struct ot_camera_modes *m = &cam->modes;
	if (m->total == 0) {
		*why = "its picture sizes could not be read";
		return OT_CAMERA_LAST;
	}
	if (m->wide == m->total) {
		*why = "a stereo camera (it lists only side-by-side sizes)";
		return OT_CAMERA_SKIP;
	}
	if (m->ordinary_small == 0) {
		*why = "it lists no ordinary size at or below 1920x1080";
		return OT_CAMERA_LAST;
	}
	*why = "";
	return OT_CAMERA_SUITABLE;
}

/*
 * The memory.
 */

static const struct ot_camera_record *
find_const(const struct ot_camera_memory *mem, const char *locator)
{
	for (uint32_t i = 0; mem != NULL && i < mem->count; i++) {
		if (strcmp(mem->rec[i].locator, locator) == 0) {
			return &mem->rec[i];
		}
	}
	return NULL;
}

struct ot_camera_record *
ot_camera_memory_find(struct ot_camera_memory *mem, const char *locator)
{
	return (struct ot_camera_record *)find_const(mem, locator);
}

void
ot_camera_memory_sync(struct ot_camera_memory *mem, const struct ot_camera_info *cams, uint32_t n)
{
	uint32_t k = 0;
	for (uint32_t r = 0; r < mem->count; r++) {
		bool here = false;
		for (uint32_t i = 0; i < n && !here; i++) {
			here = strcmp(mem->rec[r].locator, cams[i].locator) == 0;
		}
		if (here) {
			if (k != r) {
				mem->rec[k] = mem->rec[r];
			}
			k++;
		}
	}
	mem->count = k;
	for (uint32_t i = 0; i < n && mem->count < OT_CAMERA_MAX; i++) {
		if (find_const(mem, cams[i].locator) == NULL) {
			struct ot_camera_record *rec = &mem->rec[mem->count++];
			memset(rec, 0, sizeof(*rec));
			ot_copy_str(rec->locator, sizeof(rec->locator), cams[i].locator);
		}
	}
}

void
ot_camera_record_failed(struct ot_camera_record *rec, const char *why, int64_t worked_ns, int64_t now_ns)
{
	if (rec->failed && now_ns < rec->retry_ns) {
		return;
	}
	if (rec->backoff_ms == 0 || worked_ns >= OT_CAMERA_WORKED_NS) {
		rec->backoff_ms = OT_CAMERA_BACKOFF_MIN_MS;
	} else {
		rec->backoff_ms *= 2u;
		if (rec->backoff_ms > OT_CAMERA_BACKOFF_MAX_MS) {
			rec->backoff_ms = OT_CAMERA_BACKOFF_MAX_MS;
		}
	}
	rec->failed = true;
	rec->retry_ns = now_ns + (int64_t)rec->backoff_ms * 1000000LL;
	ot_copy_str(rec->why, sizeof(rec->why), why);
}

void
ot_camera_record_opened(struct ot_camera_record *rec)
{
	rec->failed = false;
	rec->retry_ns = 0;
	rec->why[0] = '\0';
}

/*
 * The choice.
 */

static bool
is_auto(const char *sel)
{
	return sel == NULL || sel[0] == '\0';
}

//! The camera an explicit DEVICE names, -1 when none matches.
static int
match(const char *sel, const struct ot_camera_info *cams, uint32_t n)
{
	if (strspn(sel, "0123456789") == strlen(sel)) {
		const long idx = strtol(sel, NULL, 10);
		return idx >= 0 && idx < (long)n ? (int)idx : -1;
	}
	for (uint32_t i = 0; i < n; i++) {
		if (ot_contains_ci(cams[i].name, sel) || strcmp(cams[i].key, sel) == 0) {
			return (int)i;
		}
	}
	return -1;
}

//! Smaller = earlier; cameras of the same rank keep the system's order.
static int
rank(const struct ot_camera_info *cam, enum ot_camera_class cls)
{
	if (cam->open) {
		return 0;
	}
	return 1 + (cls == OT_CAMERA_LAST ? 2 : 0) + (cam->builtin ? 0 : 1);
}

int
ot_camera_choose(
    const char *sel, const struct ot_camera_info *cams, uint32_t n, const struct ot_camera_memory *mem, int64_t now_ns)
{
	int best = -1, best_rank = 0;
	const int only = is_auto(sel) ? -1 : match(sel, cams, n);
	if (!is_auto(sel) && only < 0) {
		return -1;
	}
	for (uint32_t i = 0; i < n; i++) {
		const enum ot_camera_class cls = ot_camera_classify(&cams[i], NULL);
		if (only >= 0 ? (int)i != only : cls == OT_CAMERA_SKIP) {
			continue;
		}
		const struct ot_camera_record *rec = find_const(mem, cams[i].locator);
		if (rec != NULL && rec->failed && now_ns < rec->retry_ns) {
			continue;
		}
		const int r = rank(&cams[i], cls);
		if (best < 0 || r < best_rank) {
			best = (int)i;
			best_rank = r;
		}
	}
	return best;
}

static void
append(char *out, size_t cap, const char *a, const char *b, const char *c, const char *d)
{
	const size_t len = strlen(out);
	if (len + 1 < cap) {
		snprintf(out + len, cap - len, "%s%s%s%s", a, b, c, d);
	}
}

void
ot_camera_describe(const char *sel,
                   const struct ot_camera_info *cams,
                   uint32_t n,
                   const struct ot_camera_memory *mem,
                   int chosen,
                   char *out,
                   size_t out_size)
{
	if (out_size == 0) {
		return;
	}
	out[0] = '\0';
	const char *why;
	if (!is_auto(sel)) {
		const int i = match(sel, cams, n);
		if (i < 0) {
			append(out, out_size, "no camera matches DEVICE='", sel, "'", "");
			return;
		}
		const struct ot_camera_record *rec = find_const(mem, cams[i].locator);
		if (chosen < 0) {
			append(out, out_size, "DEVICE='", sel,
			       "': ", rec != NULL && rec->failed ? rec->why : "not open");
			return;
		}
		append(out, out_size, "using '", cams[i].name, "', as DEVICE asks", "");
		if (ot_camera_classify(&cams[i], &why) == OT_CAMERA_SKIP) {
			append(out, out_size, ", although it is ", why, "", "");
		}
		return;
	}
	if (n == 0) {
		append(out, out_size, "no camera is connected", "", "", "");
		return;
	}
	if (chosen >= 0) {
		append(out, out_size, "using '", cams[chosen].name, "'", cams[chosen].builtin ? " (built-in)" : "");
		if (ot_camera_classify(&cams[chosen], &why) == OT_CAMERA_LAST) {
			append(out, out_size, ", a last choice: ", why, "", "");
		}
	} else {
		append(out, out_size, "no usable camera", "", "", "");
	}
	for (uint32_t i = 0; i < n; i++) {
		const struct ot_camera_record *rec = find_const(mem, cams[i].locator);
		if ((int)i == chosen) {
			continue;
		}
		if (ot_camera_classify(&cams[i], &why) == OT_CAMERA_SKIP) {
			append(out, out_size, "; skipped '", cams[i].name, "': ", why);
			append(out, out_size, ", set DEVICE to use it", "", "", "");
		} else if (rec != NULL && rec->failed) {
			append(out, out_size, "; not '", cams[i].name, "': ", rec->why);
		}
	}
}

bool
ot_camera_mode_better(const struct ot_camera_mode *a,
                      const struct ot_camera_mode *b,
                      const struct ot_capture_request *req)
{
	if (!is_wide(req->width, req->height)) {
		const bool wa = is_wide(a->width, a->height), wb = is_wide(b->width, b->height);
		if (wa != wb) {
			return wb;
		}
	}
	const double max_fps = (double)req->fps + 0.5; // 30.000030 fps counts as 30
	const bool size_a = a->width <= req->width && a->height <= req->height;
	const bool size_b = b->width <= req->width && b->height <= req->height;
	const bool rate_a = a->fps <= max_fps, rate_b = b->fps <= max_fps;
	if ((size_a && rate_a) != (size_b && rate_b)) {
		return size_a && rate_a;
	}
	if (size_a != size_b) {
		return size_a;
	}
	const uint64_t area_a = (uint64_t)a->width * a->height, area_b = (uint64_t)b->width * b->height;
	if (area_a != area_b) {
		return size_a ? area_a > area_b : area_a < area_b;
	}
	if (rate_a != rate_b) {
		return rate_a;
	}
	return rate_a ? a->fps > b->fps + 0.01 : a->fps < b->fps - 0.01;
}
