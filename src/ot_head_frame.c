// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The head-fixed eye point, see ot_head_frame.h.
 */

#include "ot_head_frame.h"
#include "ot_landmarks.h"

#include <math.h>
#include <string.h>

// Averaging time of the learned values, and the weight the very first one starts with.
#define LEARN_TAU_S 3.0f
#define LEARN_START_S 0.1f
// Learning ramps up from learn_openness to learn_openness + this.
#define LEARN_RAMP 0.09f
// An aspect that holds within this fraction for this long is the open level: longer than the closed part of a blink.
#define PLATEAU_TOL 0.15f
#define PLATEAU_S 0.4f
// Stop insisting on a steady plateau (a very noisy mesh) after this long.
#define SEEK_MAX_S 2.0f
// The open level follows slowly, faster up than down; a jump above it means it was learned on a half-closed eye.
#define LEVEL_UP_TAU_S 2.0f
#define LEVEL_DOWN_TAU_S 8.0f
#define LEVEL_JUMP 1.25f
// An eye held less open than this is closed: its level never adapts to that.
#define LEVEL_FLOOR 0.6f
// Lids closing / open again.
#define NARROW_ENTER 0.80f
#define NARROW_LEAVE 0.88f
// Longer than a blink: a held wink or a look down, not a transient.
#define BLINK_MAX_S 0.6f
// Both eyes below this for longer than a blink: closed, not looking down.
#define SHUT 0.5f
// A longer step between two frames counts as this much time.
#define MAX_STEP_S 0.25f

/*
 * Bridge and upper sides of the nose, the inner canthus side of the nose (245 / 465, on bone, not on a lid) and the
 * temples beside the eyes. The bridge alone spans 2 cm and the eyes sit 3 cm to its side: the temples turn that
 * extrapolation into an interpolation. Left out on purpose: lids and eye corners (a blink moves them), brows,
 * glabella and forehead (raising the brows moves them), nose tip, wings, cheeks and everything below (a smile, speech),
 * and the face oval (it slides along the silhouette as the head turns).
 *
 * Positions: MediaPipe's canonical face model, rounded to 0.1 mm (Apache-2.0, THIRD_PARTY_NOTICES.md).
 */
const int ot_head_landmarks[OT_HEAD_POINTS] = {
    168, 6,   197, 195,           // nose bridge, midline
    193, 417, 122, 351, 188, 412, // sides of the bridge (right, left)
    245, 465, 196, 419,           //
    143, 372, 34,  264, 139, 368, // temples
};

const float ot_head_template[OT_HEAD_POINTS][3] = {
    {0.00f, 3.27f, 5.24f},  {0.00f, 2.47f, 5.79f}, {0.00f, 1.73f, 6.32f},  {0.00f, 1.06f, 6.77f},
    {-0.77f, 3.18f, 4.86f}, {0.77f, 3.18f, 4.86f}, {-0.56f, 2.31f, 5.57f}, {0.56f, 2.31f, 5.57f},
    {-0.95f, 1.91f, 5.20f}, {0.95f, 1.91f, 5.20f}, {-1.03f, 2.38f, 4.62f}, {1.03f, 2.38f, 4.62f},
    {-0.52f, 1.58f, 6.15f}, {0.52f, 1.58f, 6.15f}, {-6.41f, 2.24f, 1.56f}, {6.41f, 2.24f, 1.56f},
    {-7.21f, 2.26f, 0.07f}, {7.21f, 2.26f, 0.07f}, {-6.85f, 3.66f, 0.72f}, {6.85f, 3.66f, 0.72f},
};

static bool
invert3(const float m[3][3], float out[3][3])
{
	const float c0 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
	const float c1 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
	const float c2 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
	const float det = m[0][0] * c0 + m[0][1] * c1 + m[0][2] * c2;
	// Relative to the matrix's own size: a flat or collapsed head has no inverse worth using.
	float n2 = 0.0f;
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			n2 += m[i][j] * m[i][j];
		}
	}
	const float size = sqrtf(n2 / 3.0f);
	if (!isfinite(det) || !(fabsf(det) > 1e-3f * size * size * size)) {
		return false;
	}
	const float d = 1.0f / det;
	out[0][0] = c0 * d;
	out[1][0] = c1 * d;
	out[2][0] = c2 * d;
	out[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * d;
	out[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * d;
	out[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * d;
	out[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * d;
	out[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * d;
	out[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * d;
	return true;
}

static void
mul3(const float m[3][3], const float v[3], float out[3])
{
	for (int i = 0; i < 3; i++) {
		out[i] = m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2];
	}
}

bool
ot_head_fit_landmarks(const float (*lm)[3], struct ot_head_fit *fit)
{
	memset(fit, 0, sizeof(*fit));
	for (int n = 0; n < OT_HEAD_POINTS; n++) {
		for (int i = 0; i < 3; i++) {
			fit->c[i] += ot_head_template[n][i] / OT_HEAD_POINTS;
			fit->t[i] += lm[ot_head_landmarks[n]][i] / OT_HEAD_POINTS;
		}
	}
	// Normal equations about the centroids: a = (Σ p xᵀ) (Σ x xᵀ)⁻¹.
	float px[3][3] = {{0}}, xx[3][3] = {{0}}, xx_inv[3][3];
	for (int n = 0; n < OT_HEAD_POINTS; n++) {
		for (int i = 0; i < 3; i++) {
			const float xi = ot_head_template[n][i] - fit->c[i];
			const float pi = lm[ot_head_landmarks[n]][i] - fit->t[i];
			for (int j = 0; j < 3; j++) {
				const float xj = ot_head_template[n][j] - fit->c[j];
				xx[i][j] += xi * xj;
				px[i][j] += pi * xj;
			}
		}
	}
	if (!invert3((const float(*)[3])xx, xx_inv)) {
		return false;
	}
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			for (int l = 0; l < 3; l++) {
				fit->a[i][j] += px[i][l] * xx_inv[l][j];
			}
		}
	}
	return invert3((const float(*)[3])fit->a, fit->inv);
}

//! Mesh px -> head frame.
static void
to_head(const struct ot_head_fit *fit, const float p[3], float out[3])
{
	const float d[3] = {p[0] - fit->t[0], p[1] - fit->t[1], p[2] - fit->t[2]};
	mul3(fit->inv, d, out);
	for (int i = 0; i < 3; i++) {
		out[i] += fit->c[i];
	}
}

static void
from_head(const struct ot_head_fit *fit, const float q[3], float out[3])
{
	const float d[3] = {q[0] - fit->c[0], q[1] - fit->c[1], q[2] - fit->c[2]};
	mul3(fit->a, d, out);
	for (int i = 0; i < 3; i++) {
		out[i] += fit->t[i];
	}
}

float
ot_head_eye_aspect(const struct ot_head_fit *fit, const float (*lm)[3], int e)
{
	static const int upper[2][3] = {{386, 385, 387}, {159, 158, 160}};
	static const int lower[2][3] = {{374, 380, 373}, {145, 153, 144}};
	static const int inner[2] = {362, 133}, outer[2] = {OT_LM_LEFT_EYE_OUTER, OT_LM_RIGHT_EYE_OUTER};
	float a[3], b[3], gap = 0.0f;
	for (int i = 0; i < 3; i++) {
		to_head(fit, lm[upper[e][i]], a);
		to_head(fit, lm[lower[e][i]], b);
		gap += (a[1] - b[1]) / 3.0f;
	}
	to_head(fit, lm[inner[e]], a);
	to_head(fit, lm[outer[e]], b);
	const float w =
	    sqrtf((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
	return w > 1e-3f && gap > 0.0f ? gap / w : 0.0f;
}

/*!
 * The head's own scale across (axis 0) and up (axis 1) in the image, px per cm, at the mesh depth @p z: the fit's
 * scale is that of its centroid, and an eye that a turn brings nearer looks larger.
 */
static float
image_scale(const struct ot_head_fit *fit, int axis, float z, float f_px)
{
	const float s = sqrtf(fit->a[0][axis] * fit->a[0][axis] + fit->a[1][axis] * fit->a[1][axis]);
	const float nearer = 1.0f + (z - fit->t[2]) / f_px;
	return s / (nearer > 0.5f ? nearer : 0.5f);
}

static float
ring_extent(const struct ot_face_obs *obs, int e, int axis)
{
	const float *a = obs->iris_ring[e][axis], *b = obs->iris_ring[e][axis + 2];
	return sqrtf((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]));
}

static void
learn(struct ot_head_eye *y, const struct ot_head_fit *fit, float f_px, const struct ot_face_obs *obs, int e, float w_s)
{
	// A running mean over the first LEARN_TAU_S of open-eye time, an exponential one after it.
	const float k = w_s / (y->learned_s + w_s);
	float q[3], p[3];
	to_head(fit, obs->iris[e], q);
	for (int i = 0; i < 3; i++) {
		y->q[i] += k * (q[i] - y->q[i]);
	}
	from_head(fit, y->q, p);
	for (int i = 0; i < 2; i++) {
		y->ratio[i] += k * (ring_extent(obs, e, i) / image_scale(fit, i, p[2], f_px) - y->ratio[i]);
	}
	y->learned_s = fminf(y->learned_s + w_s, LEARN_TAU_S);
}

//! Not seen open yet: wait for an aspect that holds longer than a blink does.
static void
seek_open(struct ot_head_eye *y, float aspect, float dt)
{
	y->seek_s += dt;
	y->openness = 1.0f;
	if (!(aspect > 0.0f)) {
		y->cand_s = 0.0f;
		y->cand = 0.0f;
		return;
	}
	if (!(fabsf(aspect - y->cand) <= PLATEAU_TOL * y->cand)) {
		if (y->seek_s < SEEK_MAX_S || aspect > y->cand) {
			y->cand = aspect;
			y->cand_s = 0.0f;
		}
		return;
	}
	y->cand_s += dt;
	y->cand += (aspect - y->cand) * dt / (y->cand_s + dt);
	if (y->cand_s >= PLATEAU_S || y->seek_s >= SEEK_MAX_S) {
		y->known = true;
		y->level = y->cand;
	}
}

static void
follow_level(struct ot_head_eye *y, float aspect, float dt, int64_t t_ns)
{
	if (aspect > LEVEL_JUMP * y->level) {
		// What passed for open was not. Keep the point where it is, but let the next frames move it quickly.
		y->level = aspect;
		y->learned_s = LEARN_START_S;
	}
	y->openness = aspect / y->level;
	if (!y->narrow && y->openness < NARROW_ENTER) {
		y->narrow = true;
		y->narrow_ns = t_ns;
	} else if (y->narrow && y->openness > NARROW_LEAVE) {
		y->narrow = false;
	}
	const bool held = y->narrow && t_ns - y->narrow_ns > (int64_t)(BLINK_MAX_S * 1e9f);
	if (!y->narrow || (held && y->openness > LEVEL_FLOOR)) {
		const float tau = aspect > y->level ? LEVEL_UP_TAU_S : LEVEL_DOWN_TAU_S;
		y->level += (aspect - y->level) * dt / (tau + dt);
	}
}

void
ot_head_frame_reset(struct ot_head_frame *h)
{
	memset(h, 0, sizeof(*h));
}

void
ot_head_frame_lost(struct ot_head_frame *h)
{
	for (int e = 0; e < 2; e++) {
		h->eye[e].cand = 0.0f;
		h->eye[e].cand_s = 0.0f;
	}
}

bool
ot_head_frame_update(struct ot_head_frame *h,
                     const float (*lm)[3],
                     float f_px,
                     int64_t t_ns,
                     float learn_openness,
                     bool raw_ok,
                     struct ot_face_obs *obs,
                     bool *measured)
{
	*measured = raw_ok;
	struct ot_head_fit fit;
	if (!ot_head_fit_landmarks(lm, &fit) || !(f_px > 0.0f)) {
		return false;
	}
	float dt = h->have_t && t_ns > h->t_ns ? (float)((double)(t_ns - h->t_ns) * 1e-9) : 0.0f;
	dt = dt > MAX_STEP_S ? MAX_STEP_S : dt;
	if (!h->have_t || t_ns > h->t_ns) {
		h->t_ns = t_ns;
		h->have_t = true;
	}

	bool blinking = false;
	for (int e = 0; e < 2; e++) {
		struct ot_head_eye *y = &h->eye[e];
		const float aspect = ot_head_eye_aspect(&fit, lm, e);
		if (!y->known) {
			seek_open(y, aspect, dt);
			if (y->known && !raw_ok) {
				y->known = false; // nothing to start from on this frame
			}
			if (y->known) {
				learn(y, &fit, f_px, obs, e, LEARN_START_S); // learned_s is 0: exactly this frame's eye
			}
		} else {
			follow_level(y, aspect, dt, t_ns);
			const float g = fminf((y->openness - learn_openness) / LEARN_RAMP, 1.0f);
			if (raw_ok && g > 0.0f && dt > 0.0f) {
				learn(y, &fit, f_px, obs, e, g * dt);
			}
		}
		blinking = blinking || !y->known || (y->narrow && t_ns - y->narrow_ns <= (int64_t)(BLINK_MAX_S * 1e9f));
	}
	const bool shut = h->eye[0].known && h->eye[1].known && h->eye[0].openness < SHUT && h->eye[1].openness < SHUT;
	*measured = raw_ok && !blinking && !shut;

	for (int e = 0; e < 2; e++) {
		const struct ot_head_eye *y = &h->eye[e];
		if (!y->known) {
			continue;
		}
		from_head(&fit, y->q, obs->iris[e]);
		for (int i = 0; i < 2; i++) {
			const float r = 0.5f * y->ratio[i] * image_scale(&fit, i, obs->iris[e][2], f_px);
			for (int s = 0; s < 2; s++) {
				float *p = obs->iris_ring[e][i + 2 * s];
				p[0] = obs->iris[e][0];
				p[1] = obs->iris[e][1];
				p[i] += s == 0 ? r : -r;
			}
		}
	}
	return true;
}
