// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What a capture backend implements (private to src/ot_capture_*).
 */

#pragma once

#include "ot_capture.h"

#ifdef __cplusplus
extern "C" {
#endif

struct ot_capture_ops
{
	void (*close)(struct ot_capture *c); //!< stop delivering, free impl (not the mailbox)
};

struct ot_capture
{
	const struct ot_capture_ops *ops;
	struct ot_mailbox *mb;
	uint32_t width, height;
	float fps;
	bool is_file;
	void *impl;
	// Process-wide sharing (ot_capture_common.c): one stream per device, reference-counted.
	char locator[OT_CAMERA_LOCATOR_MAX];
	uint32_t refs;
	struct ot_capture *next_shared;
};

//! A capture with a mailbox; the backend fills ops / impl / mode.
struct ot_capture *
ot_capture_alloc(void);

/*
 * The platform backend (one per OS: ot_capture_avf.m, ot_capture_mf.cpp, ot_capture_stub.c).
 */

//! Cameras present now, without opening any. Fills vid / pid, builtin, and modes where that opens nothing.

uint32_t
ot_capture_platform_enumerate(struct ot_camera_info *out, uint32_t max);

/*!
 * Read the sizes @p cam lists, for a backend whose enumeration cannot: it may open the device but never starts
 * it. False when they cannot be read.
 */
bool
ot_capture_platform_read_modes(const struct ot_camera_info *cam, struct ot_camera_modes *out);

bool
ot_capture_platform_open(const struct ot_camera_info *cam,
                         const struct ot_capture_request *req,
                         struct ot_capture **out,
                         char *err,
                         size_t err_size);

enum ot_camera_auth
ot_capture_platform_authorization(void);

enum ot_camera_auth
ot_capture_platform_request_access(uint32_t timeout_ms, volatile bool *cancel);

/*
 * The selection with the clock given (tests).
 */

bool
ot_capture_open_selected_at(const char *sel,
                            const struct ot_capture_request *req,
                            volatile bool *cancel,
                            struct ot_camera_info *cam,
                            struct ot_capture **out,
                            char *text,
                            size_t text_size,
                            int64_t now_ns);

void
ot_capture_note_lost_at(const struct ot_camera_info *cam, int64_t worked_ns, int64_t now_ns);

#ifdef __cplusplus
}
#endif
