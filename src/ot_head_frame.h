// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The head-fixed eye point: where each eye sits in the HEAD's frame,
 *         learned while the eye is open, so a blink does not move it. Pure C.
 *
 * In a blink the lid hides the iris and the mesh guesses it: the iris centre
 * moves and the iris shrinks although the head is still. So the iris is only
 * used to LEARN, and the eye point that is reported is always
 *
 *     eye = A · q + t
 *
 * with (A, t) this frame's head frame, fitted to landmarks that a blink leaves
 * alone, and q the eye's learned place in it. Nothing switches when an eye
 * closes or opens: learning pauses, the formula stays.
 *
 * The fit is an affine map from a nominal upper face (@ref ot_head_template) to
 * the mesh points, by linear least squares (closed form). Affine, not a
 * similarity, because then A · q + t is a fixed weighted sum of the mesh points
 * whose weights sum to 1: such a sum turns, moves and scales exactly with a rigid
 * head, however little that head looks like the nominal one.
 *
 * All times are capture times, so the result does not depend on the frame rate.
 */

#pragma once

#include "ot_eyes.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OT_HEAD_POINTS 20

//! The mesh landmarks the head frame is fitted to.
extern const int ot_head_landmarks[OT_HEAD_POINTS];
//! The same points on the nominal face, cm: +X the subject's left, +Y up, +Z out of the face.
extern const float ot_head_template[OT_HEAD_POINTS][3];

//! Nominal face -> mesh px: p = a · (x - c) + t.
struct ot_head_fit
{
	float a[3][3];
	float inv[3][3];
	float t[3];
	float c[3];
};

//! Fit the head frame to one mesh; false when the points are degenerate (or not there).
bool
ot_head_fit_landmarks(const float (*lm)[3], struct ot_head_fit *fit);

//! Lid gap / eye width of eye @p e (0 = the user's left), measured in the head frame so a turn does not change it.
float
ot_head_eye_aspect(const struct ot_head_fit *fit, const float (*lm)[3], int e);

struct ot_head_eye
{
	bool known;         //!< seen open: @ref level and the learned values are valid
	float level;        //!< this person's own open aspect
	float openness;     //!< this frame's aspect / level (1 while not known)
	bool narrow;        //!< the lids are closer than when open: a blink, a wink, a look down
	int64_t narrow_ns;  //!< since when
	float q[3];         //!< learned iris centre, head frame
	float ratio[2];     //!< learned iris width and height, relative to the head's own scale in that direction
	float learned_s;    //!< how much open-eye time the learned values stand for (capped)
	float cand, cand_s; //!< looking for the open level: the candidate and how long it has held
	float seek_s;       //!< looking for the open level: total time
};

struct ot_head_frame
{
	struct ot_head_eye eye[2];
	bool have_t;
	int64_t t_ns;
};

void
ot_head_frame_reset(struct ot_head_frame *h);

//! A frame without a face: the learned values stay, the search for an open level starts again.
void
ot_head_frame_lost(struct ot_head_frame *h);

/*!
 * Take one frame. @p obs is the ordinary observation of @p lm; for each eye that
 * has been seen open its iris centre and contour are replaced by the head-fixed
 * ones. An eye that has not passes through, and the first learned value is the
 * observation itself, so the change-over is not visible.
 *
 * @param f_px            The camera's focal length.
 * @param learn_openness  Learn from an eye at least this open (see @ref ot_eye_params).
 * @param raw_ok          The ordinary observation is usable (not a collapsed iris).
 * @param[out] measured   False while the iris itself cannot be trusted as a measurement: see design.md §12.
 * @return false when this frame has no head frame (@p obs untouched).
 */
bool
ot_head_frame_update(struct ot_head_frame *h,
                     const float (*lm)[3],
                     float f_px,
                     int64_t t_ns,
                     float learn_openness,
                     bool raw_ok,
                     struct ot_face_obs *obs,
                     bool *measured);

#ifdef __cplusplus
}
#endif
