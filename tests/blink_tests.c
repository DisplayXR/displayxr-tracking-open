// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The head-fixed eye point through ot_viewer_update, on SYNTHETIC faces: a rigid head that is
 *         not the nominal one, projected through the pinhole, with blinks added as an assumption about
 *         what the mesh does (lids close, the hidden iris drifts inward and down and shrinks, the
 *         landmarks around it move a little too). The truth is known; assertions are on the published eyes,
 *         with HEAD_FIXED_EYES on and off. None of this shows how the real mesh behaves on a real face.
 *
 *     open-tracking-blink-tests <case>
 */

#include "ot_head_frame.h"
#include "ot_landmarks.h"
#include "ot_viewer.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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
 * The synthetic person and scene.
 */

struct person
{
	float size[3]; //!< against the nominal face, per axis
	float rough_m; //!< how far each landmark is from the scaled nominal one (fixed per person)
	float ipd_m;   //!< eye separation
	float eye_y_cm, eye_z_cm;
	float open; //!< lid gap / eye width when open
};

static const struct person k_anna = {{1.04f, 0.95f, 1.08f}, 0.0025f, 0.063f, 2.7f, 3.6f, 0.30f};
static const struct person k_narrow = {{0.96f, 1.03f, 0.92f}, 0.0025f, 0.063f, 2.7f, 3.6f, 0.15f};
static const struct person k_other = {{1.10f, 1.08f, 0.95f}, 0.0025f, 0.063f, 3.1f, 3.2f, 0.25f};

//! One instant: where the head is and what the face does.
struct moment
{
	float pos[3];  //!< the middle of the eyes, camera frame, m
	float yaw;     //!< rad, about a point 9 cm behind the eyes
	float shut[2]; //!< 0 open .. 1 closed; [0] = the user's left
	float hide[2]; //!< how far the iris guess is off, 0..1 (a blink: = shut; a look down: 0)
	float smile;   //!< 0..1
	bool face;
	const struct person *who;
};

typedef void (*scene_fn)(double t, struct moment *m);

static float
rough(int id, int axis)
{
	const float s = sinf((float)(id * 3 + axis) * 12.9898f) * 43758.5453f;
	return 2.0f * (s - floorf(s)) - 1.0f;
}

static uint32_t g_rng;

static float
gauss(void)
{
	float s = 0.0f;
	for (int i = 0; i < 12; i++) {
		g_rng = g_rng * 1664525u + 1013904223u;
		s += (float)(g_rng >> 8) / 16777216.0f;
	}
	return s - 6.0f;
}

struct scene
{
	const struct ot_intrinsics *k;
	const struct moment *m;
	float noise_px;
	struct ot_face_result *out;
};

//! Head-local metres (+X the user's right, +Y up, +Z into the head, origin between the eyes) -> landmark @p id.
static void
put(const struct scene *sc, int id, const float local[3])
{
	const float cs = cosf(sc->m->yaw), sn = sinf(sc->m->yaw), back = 0.09f;
	const float l[3] = {local[0], local[1], local[2] - back};
	const float p[3] = {sc->m->pos[0] + cs * l[0] + sn * l[2], sc->m->pos[1] + l[1],
	                    sc->m->pos[2] + back - sn * l[0] + cs * l[2]};
	const float zr = sc->m->pos[2], n = sc->noise_px;
	float *o = sc->out->lm[id];
	o[0] = sc->k->cx - sc->k->f * p[0] / p[2] + (n > 0 ? n * gauss() : 0.0f);
	o[1] = sc->k->cy - sc->k->f * p[1] / p[2] + (n > 0 ? n * gauss() : 0.0f);
	o[2] = (p[2] - zr) * sc->k->f / zr + (n > 0 ? 2.0f * n * gauss() : 0.0f); // z is the noisier output
}

//! The true eye, camera frame.
static void
true_eye(const struct moment *m, int e, float out[3])
{
	const float x = (e == 0 ? -0.5f : 0.5f) * m->who->ipd_m, back = 0.09f;
	const float cs = cosf(m->yaw), sn = sinf(m->yaw);
	out[0] = m->pos[0] + cs * x - sn * back;
	out[1] = m->pos[1];
	out[2] = m->pos[2] + back - sn * x - cs * back;
}

static void
make_face(const struct scene *sc)
{
	const struct moment *m = sc->m;
	const struct person *w = m->who;
	memset(sc->out, 0, sizeof(*sc->out));
	sc->out->found = m->face;
	if (!m->face) {
		return;
	}
	sc->out->presence = 0.99f;
	const float hide = 0.5f * (m->hide[0] + m->hide[1]);
	for (int i = 0; i < OT_HEAD_POINTS; i++) {
		const float *t = ot_head_template[i];
		const int id = ot_head_landmarks[i];
		const bool temple = fabsf(t[0]) > 5.0f;
		float p[3] = {-t[0] * w->size[0] * 0.01f, (t[1] - w->eye_y_cm) * w->size[1] * 0.01f,
		              -(t[2] - w->eye_z_cm) * w->size[2] * 0.01f};
		for (int a = 0; a < 3; a++) {
			p[a] += w->rough_m * rough(id, a) +
			        0.0004f * hide * rough(id + 1000, a); // the blink leaks a little
		}
		p[1] += m->smile * (temple ? 0.0012f : 0.0004f); // a smile pulls the temples up a bit
		put(sc, id, p);
	}
	const float fh[3] = {0.0f, 0.06f, -0.01f}, ch[3] = {0.0f, -0.11f, -0.01f};
	put(sc, OT_LM_FOREHEAD, fh);
	put(sc, OT_LM_CHIN, ch);

	static const int upper[2][3] = {{386, 385, 387}, {159, 158, 160}};
	static const int lower[2][3] = {{374, 380, 373}, {145, 153, 144}};
	static const int inner[2] = {362, 133}, outer[2] = {OT_LM_LEFT_EYE_OUTER, OT_LM_RIGHT_EYE_OUTER};
	static const int centre[2] = {OT_LM_LEFT_IRIS_CENTRE, OT_LM_RIGHT_IRIS_CENTRE};
	for (int e = 0; e < 2; e++) {
		const float s = e == 0 ? -1.0f : 1.0f; // outward
		const float x = s * 0.5f * w->ipd_m, wide = 0.028f;
		// A closed eye still measures a small gap; a smile raises the lower lid.
		const float gap = wide * w->open * (1.0f - 0.85f * m->shut[e]) * (1.0f - 0.25f * m->smile);
		const float low = -0.5f * wide * w->open * (1.0f - 0.3f * m->smile);
		for (int i = 0; i < 3; i++) {
			const float dx = (float)(i == 0 ? 0 : (i == 1 ? -1 : 1)) * s * 0.004f;
			const float u[3] = {x + dx, low + gap, 0.0f}, l[3] = {x + dx, low, 0.0f};
			put(sc, upper[e][i], u);
			put(sc, lower[e][i], l);
		}
		const float in[3] = {x - s * 0.5f * wide, 0.0f, 0.002f}, ou[3] = {x + s * 0.5f * wide, 0.0f, 0.004f};
		put(sc, inner[e], in);
		put(sc, outer[e], ou);
		// The hidden iris: 2.5 mm inward, 2 mm down, a fifth smaller.
		const float h = m->hide[e];
		const float c[3] = {x - s * 0.0025f * h, -0.002f * h, 0.0f}, r = 0.5f * 0.0117f * (1.0f - 0.2f * h);
		put(sc, centre[e], c);
		const float ring[4][3] = {
		    {c[0] - r, c[1], 0}, {c[0], c[1] + r, 0}, {c[0] + r, c[1], 0}, {c[0], c[1] - r, 0}};
		for (int i = 0; i < 4; i++) {
			put(sc, centre[e] + 1 + i, ring[i]);
		}
	}
}

/*
 * Running a scene.
 */

struct opts
{
	bool on; //!< HEAD_FIXED_EYES
	double fps;
	float noise_px;
	float learn_openness; //!< 0 = the default
	uint32_t seed;
};

#define MAX_FRAMES 2400

struct run
{
	int n;
	double t[MAX_FRAMES];
	float eye[MAX_FRAMES][2][3];
	float truth[MAX_FRAMES][2][3];
	uint32_t flags[MAX_FRAMES];
	float raw_dist[MAX_FRAMES];
};

static struct run g_a, g_b, g_c, g_d;

static void
run_scene(scene_fn fn, double seconds, struct opts o, struct run *r)
{
	struct ot_intrinsics k;
	ot_intrinsics_from_hfov(1280, 720, 70.0f, &k);
	struct ot_eye_params ep;
	ot_eye_params_defaults(&ep);
	ep.head_fixed = o.on;
	if (o.learn_openness != 0.0f) {
		ep.learn_openness = o.learn_openness;
	}
	const struct ot_filter_params fp = {1.0f, 3.0f, 1.0f};
	struct ot_pose pose;
	memset(&pose, 0, sizeof(pose));
	pose.q[3] = pose.focal_scale = pose.iris_scale = 1.0f;
	static struct ot_viewer v;
	static struct ot_face_result face;
	ot_viewer_reset(&v);
	g_rng = 12345u + o.seed;
	r->n = 0;
	for (int i = 0; i < MAX_FRAMES && (double)i / o.fps < seconds; i++) {
		const double t = (double)i / o.fps;
		struct moment m;
		memset(&m, 0, sizeof(m));
		m.pos[2] = 0.6f;
		m.face = true;
		m.who = &k_anna;
		fn(t, &m);
		const struct scene sc = {&k, &m, o.noise_px, &face};
		make_face(&sc);
		struct xrt_tracking_viewer_sample s;
		if (!ot_viewer_update(&v, &k, &ep, &fp, &pose, &face, 1000000000LL + (int64_t)(t * 1e9), "cam", &s,
		                      NULL)) {
			continue;
		}
		r->t[r->n] = t;
		memcpy(r->eye[r->n][0], s.left_eye, sizeof(s.left_eye));
		memcpy(r->eye[r->n][1], s.right_eye, sizeof(s.right_eye));
		true_eye(&m, 0, r->truth[r->n][0]);
		true_eye(&m, 1, r->truth[r->n][1]);
		r->flags[r->n] = s.flags;
		r->raw_dist[r->n] = s.camera.left_distance_m;
		r->n++;
	}
}

struct err
{
	double side, depth; //!< mm: across the view, and along it
};

static void
err_add(struct err *e, const float a[3], const float b[3])
{
	e->side = fmax(e->side, 1000.0 * hypot(a[0] - b[0], a[1] - b[1]));
	e->depth = fmax(e->depth, 1000.0 * fabs(a[2] - b[2]));
}

//! The largest difference between two runs of the same length in [t0, t1]: what the blinks alone did.
static struct err
worst_between(const struct run *a, const struct run *b, double t0, double t1)
{
	struct err e = {0, 0};
	for (int i = 0; i < a->n && i < b->n; i++) {
		if (a->t[i] >= t0 && a->t[i] <= t1) {
			err_add(&e, a->eye[i][0], b->eye[i][0]);
			err_add(&e, a->eye[i][1], b->eye[i][1]);
		}
	}
	return e;
}

static struct err
worst_from_truth(const struct run *a, double t0, double t1)
{
	struct err e = {0, 0};
	for (int i = 0; i < a->n; i++) {
		if (a->t[i] >= t0 && a->t[i] <= t1) {
			err_add(&e, a->eye[i][0], a->truth[i][0]);
			err_add(&e, a->eye[i][1], a->truth[i][1]);
		}
	}
	return e;
}

//! The largest step from one sample to the next in [t0, t1].
static struct err
worst_step(const struct run *a, double t0, double t1)
{
	struct err e = {0, 0};
	for (int i = 1; i < a->n; i++) {
		if (a->t[i] >= t0 && a->t[i] <= t1) {
			err_add(&e, a->eye[i][0], a->eye[i - 1][0]);
			err_add(&e, a->eye[i][1], a->eye[i - 1][1]);
		}
	}
	return e;
}

static struct opts
opt(bool on)
{
	const struct opts o = {on, 30.0, 0.0f, 0.0f, 0};
	return o;
}

/*
 * What the face does.
 */

//! A blink of 0.26 s starting at @p t0: 80 ms down, 60 ms shut, 120 ms up.
static float
blink_at(double t, double t0)
{
	const double u = t - t0;
	if (u <= 0.0 || u >= 0.26) {
		return 0.0f;
	}
	return (float)(u < 0.08 ? u / 0.08 : (u < 0.14 ? 1.0 : (0.26 - u) / 0.12));
}

static void
close_eye(struct moment *m, int e, float f)
{
	m->shut[e] = fmaxf(m->shut[e], f);
	m->hide[e] = fmaxf(m->hide[e], f);
}

//! Blinks at 2, 3.7, 5.4 ... s (from 2 s on; every 1.7 s).
static void
add_blinks(double t, struct moment *m)
{
	for (double t0 = 2.0; t0 < t; t0 += 1.7) {
		const float f = blink_at(t, t0);
		close_eye(m, 0, f);
		close_eye(m, 1, f);
	}
}

static void
scene_still(double t, struct moment *m)
{
	(void)t;
	m->pos[0] = 0.04f;
	m->pos[1] = -0.03f;
}

static void
scene_still_blinks(double t, struct moment *m)
{
	scene_still(t, m);
	add_blinks(t, m);
}

static void
scene_moving(double t, struct moment *m)
{
	// Side to side, nearer and farther, turning; starts at rest.
	const double u = t > 1.0 ? t - 1.0 : 0.0;
	m->pos[0] = 0.10f * (float)sin(2.0 * M_PI * 0.35 * u);
	m->pos[1] = 0.03f * (float)sin(2.0 * M_PI * 0.22 * u);
	m->pos[2] = 0.60f + 0.10f * (float)sin(2.0 * M_PI * 0.30 * u);
	m->yaw = 0.35f * (float)sin(2.0 * M_PI * 0.27 * u);
}

static void
scene_moving_blinks(double t, struct moment *m)
{
	scene_moving(t, m);
	add_blinks(t, m);
}

static void
scene_slide(double t, struct moment *m)
{
	const double u = t > 2.0 ? fmin(t - 2.0, 1.0) : 0.0;
	m->pos[0] = -0.10f + 0.25f * (float)u; // 0.25 m/s for one second
}

static void
scene_lean(double t, struct moment *m)
{
	const double u = t > 2.0 ? fmin(t - 2.0, 1.0) : 0.0;
	m->pos[2] = 0.75f - 0.25f * (float)u;
}

static void
scene_lean_slowly(double t, struct moment *m)
{
	const double u = t > 2.0 ? fmin(t - 2.0, 4.0) : 0.0;
	m->pos[2] = 0.75f - 0.05f * (float)u;
}

static void
scene_turn(double t, struct moment *m)
{
	const double u = t > 2.0 ? fmin(t - 2.0, 0.5) : 0.0;
	m->yaw = 0.45f * (float)(u / 0.5);
}

//! A held wink: the left eye closed from 3 s to 7 s.
static void
scene_wink(double t, struct moment *m)
{
	scene_still(t, m);
	const double f = fmin(fmax((t - 3.0) / 0.08, 0.0), 1.0) * fmin(fmax((7.12 - t) / 0.12, 0.0), 1.0);
	close_eye(m, 0, (float)f);
}

//! The first frame is in the middle of a blink; the next blink is at 2 s.
static void
scene_start_blinking(double t, struct moment *m)
{
	scene_still(t, m);
	add_blinks(t, m);
	const float f = blink_at(t + 0.1, 0.0);
	close_eye(m, 0, f);
	close_eye(m, 1, f);
}

//! Both eyes closed for the first 1.5 s, longer than any blink.
static void
scene_start_shut(double t, struct moment *m)
{
	scene_still(t, m);
	const float f = (float)fmin(fmax((1.62 - t) / 0.12, 0.0), 1.0);
	close_eye(m, 0, f);
	close_eye(m, 1, f);
	const float g = blink_at(t, 4.0);
	close_eye(m, 0, g);
	close_eye(m, 1, g);
}

static void
scene_new_person(double t, struct moment *m)
{
	scene_still(t, m);
	m->face = !(t > 4.0 && t < 5.5);
	if (t >= 5.5) {
		m->who = &k_other;
	}
	const float f = blink_at(t, 7.5);
	close_eye(m, 0, f);
	close_eye(m, 1, f);
}

static void
scene_short_loss(double t, struct moment *m)
{
	scene_still(t, m);
	m->face = !(t > 4.0 && t < 4.4);
	const float f = blink_at(t, 4.45); // a blink right after: only the kept point covers it
	close_eye(m, 0, f);
	close_eye(m, 1, f);
}

static void
scene_smile(double t, struct moment *m)
{
	scene_still(t, m);
	m->smile = (float)(fmin(fmax((t - 3.0) / 0.3, 0.0), 1.0) * fmin(fmax((6.3 - t) / 0.3, 0.0), 1.0));
	const float f = blink_at(t, 4.5);
	close_eye(m, 0, f);
	close_eye(m, 1, f);
}

static void
scene_narrow_blinks(double t, struct moment *m)
{
	scene_still_blinks(t, m);
	m->who = &k_narrow;
}

static void
scene_turned_blinks(double t, struct moment *m)
{
	scene_still_blinks(t, m);
	m->yaw = 0.52f;
}

//! Looking down from 3 s to 12 s: the lids follow (35 % lower), the iris stays visible.
static void
scene_look_down(double t, struct moment *m)
{
	scene_still(t, m);
	const float f = (float)(0.41 * fmin(fmax((t - 3.0) / 0.1, 0.0), 1.0));
	m->shut[0] = m->shut[1] = f;
	const float g = blink_at(t, 8.0);
	close_eye(m, 0, g);
	close_eye(m, 1, g);
}

/*
 * Cases.
 */

static void
test_fit(void)
{
	struct ot_intrinsics k;
	ot_intrinsics_from_hfov(1280, 720, 70.0f, &k);
	static struct ot_face_result face, turned;
	struct moment m;
	memset(&m, 0, sizeof(m));
	m.pos[2] = 0.6f;
	m.face = true;
	m.who = &k_anna;
	struct scene sc = {&k, &m, 0.0f, &face};
	make_face(&sc);
	struct ot_head_fit fit;
	check(ot_head_fit_landmarks((const float(*)[3])face.lm, &fit), "a face has a head frame");
	const float open = ot_head_eye_aspect(&fit, (const float(*)[3])face.lm, 0);
	// Any affine change of the mesh points is followed exactly: the aspect does not move.
	memcpy(&turned, &face, sizeof(face));
	for (int i = 0; i < OT_LM_COUNT; i++) {
		const float *p = face.lm[i];
		turned.lm[i][0] = 0.8f * (0.9f * p[0] - 0.3f * p[1] + 0.4f * p[2]) + 100.0f;
		turned.lm[i][1] = 0.8f * (0.3f * p[0] + 0.9f * p[1] - 0.2f * p[2]) - 50.0f;
		turned.lm[i][2] = 0.8f * (-0.4f * p[0] + 0.1f * p[1] + 0.9f * p[2]) + 7.0f;
	}
	struct ot_head_fit fit2;
	check(ot_head_fit_landmarks((const float(*)[3])turned.lm, &fit2) &&
	          fabsf(ot_head_eye_aspect(&fit2, (const float(*)[3])turned.lm, 0) - open) < 1e-3f,
	      "the lid gap / width is the same on a turned, scaled mesh (%.3f)", open);
	m.yaw = 0.6f;
	make_face(&sc);
	ot_head_fit_landmarks((const float(*)[3])face.lm, &fit);
	for (int e = 0; e < 2; e++) {
		const float a = ot_head_eye_aspect(&fit, (const float(*)[3])face.lm, e);
		check(fabsf(a / open - 1.0f) < 0.05f, "  and within 5 %% through the pinhole at 34 deg yaw (%.3f)", a);
	}
	memset(&face, 0, sizeof(face));
	check(!ot_head_fit_landmarks((const float(*)[3])face.lm, &fit), "no points, no head frame");
}

static void
test_still(void)
{
	static const struct
	{
		const char *name;
		scene_fn blinks;
	} k_s[3] = {{"still head", scene_still_blinks},
	            {"narrow eyes", scene_narrow_blinks},
	            {"head turned 30 deg", scene_turned_blinks}};
	for (int i = 0; i < 3; i++) {
		run_scene(k_s[i].blinks, 12.0, opt(true), &g_a);
		run_scene(k_s[i].blinks, 12.0, opt(false), &g_b);
		// Against the eye just before the first blink.
		struct err on = {0, 0}, off = {0, 0};
		int ref = 0;
		while (g_a.t[ref] < 1.95) {
			ref++;
		}
		for (int j = ref; j < g_a.n; j++) {
			for (int e = 0; e < 2; e++) {
				err_add(&on, g_a.eye[j][e], g_a.eye[ref][e]);
				err_add(&off, g_b.eye[j][e], g_b.eye[ref][e]);
			}
		}
		check(on.side < 0.3 && on.depth < 1.5, "%s, blinks: sideways %.2f mm, depth %.2f mm", k_s[i].name,
		      on.side, on.depth);
		check(off.side > 4.0 * on.side && off.depth > 8.0 * on.depth, "  off: %.2f and %.2f mm", off.side,
		      off.depth);
		const struct err to = worst_from_truth(&g_a, 1.0, 12.0);
		check(to.side < 1.0 && to.depth < 8.0, "  from the true eye: %.2f and %.2f mm", to.side, to.depth);
	}
}

static void
test_moving(void)
{
	run_scene(scene_moving_blinks, 20.0, opt(true), &g_a);
	run_scene(scene_moving, 20.0, opt(true), &g_b);
	run_scene(scene_moving_blinks, 20.0, opt(false), &g_c);
	run_scene(scene_moving, 20.0, opt(false), &g_d);
	const struct err on = worst_between(&g_a, &g_b, 0.0, 20.0), off = worst_between(&g_c, &g_d, 0.0, 20.0);
	check(on.side < 0.4 && on.depth < 2.0, "moving and turning: blinks add %.2f mm sideways, %.2f mm depth",
	      on.side, on.depth);
	check(off.side > 3.0 * on.side && off.depth > 5.0 * on.depth, "  off: %.2f and %.2f mm", off.side, off.depth);

	// Lag: never more than with the setting off (the old filter). The one exception is depth on a slow lean.
	static const struct
	{
		const char *name;
		scene_fn fn;
		double side_slack, depth_slack;
	} k_m[5] = {{"everything at once", scene_moving, 0.5, 0.5},
	            {"sideways 0.25 m/s", scene_slide, 0.5, 0.5},
	            {"leaning in 0.25 m/s", scene_lean, 0.5, 0.5},
	            {"leaning in 0.05 m/s", scene_lean_slowly, 0.5, 4.0},
	            {"turning 50 deg/s", scene_turn, 0.5, 1.0}};
	for (int i = 0; i < 5; i++) {
		run_scene(k_m[i].fn, 12.0, opt(true), &g_a);
		run_scene(k_m[i].fn, 12.0, opt(false), &g_b);
		const struct err a = worst_from_truth(&g_a, 1.5, 12.0), b = worst_from_truth(&g_b, 1.5, 12.0);
		check(a.side <= b.side + k_m[i].side_slack && a.depth <= b.depth + k_m[i].depth_slack,
		      "%s: behind the true eye by %.1f / %.1f mm (side / depth), off %.1f / %.1f", k_m[i].name, a.side,
		      a.depth, b.side, b.depth);
	}
}

static void
test_wink(void)
{
	run_scene(scene_wink, 10.0, opt(true), &g_a);
	run_scene(scene_still, 10.0, opt(true), &g_b);
	run_scene(scene_wink, 10.0, opt(false), &g_c);
	run_scene(scene_still, 10.0, opt(false), &g_d);
	const struct err on = worst_between(&g_a, &g_b, 0.0, 10.0), off = worst_between(&g_c, &g_d, 0.0, 10.0);
	check(on.side < 0.3 && on.depth < 1.5, "left eye closed for 4 s: %.2f mm sideways, %.2f mm depth", on.side,
	      on.depth);
	check(off.side > 1.5 && off.depth > 20.0, "  off: %.2f and %.2f mm", off.side, off.depth);
}

static void
test_start(void)
{
	run_scene(scene_start_blinking, 6.0, opt(true), &g_a);
	run_scene(scene_still, 6.0, opt(true), &g_b);
	const struct err e = worst_between(&g_a, &g_b, 1.9, 6.0);
	check(e.side < 0.3 && e.depth < 1.5, "started in a blink: the later ones move it %.2f / %.2f mm", e.side,
	      e.depth);

	// The change-over from the ordinary eye point to the learned one, on an open eye: no step.
	run_scene(scene_still, 3.0, opt(true), &g_a);
	const struct err s = worst_step(&g_a, 0.0, 3.0);
	check(s.side < 0.02 && s.depth < 0.1,
	      "the first learned value lands on the ordinary one: largest step %.3f / %.3f mm", s.side, s.depth);
	struct opts noisy = opt(true);
	noisy.noise_px = 0.3f;
	run_scene(scene_still, 3.0, noisy, &g_a);
	const struct err b = worst_step(&g_a, 0.05, 0.38), a = worst_step(&g_a, 0.38, 0.6);
	check(a.side < 1.5 * b.side + 0.1 && a.depth < 1.5 * b.depth + 0.5,
	      "  with noise: %.2f / %.2f mm around it, %.2f / %.2f mm before", a.side, a.depth, b.side, b.depth);

	run_scene(scene_start_shut, 8.0, opt(true), &g_a);
	run_scene(scene_still, 8.0, opt(true), &g_b);
	const struct err l = worst_between(&g_a, &g_b, 3.9, 8.0);
	check(l.side < 0.5 && l.depth < 6.0,
	      "eyes shut for the first 1.5 s: right again after 2 s, then a blink: %.2f / %.2f mm", l.side, l.depth);
}

static void
test_new_person(void)
{
	run_scene(scene_new_person, 10.0, opt(true), &g_a);
	const struct err e = worst_from_truth(&g_a, 5.5, 10.0);
	check(e.side < 1.0 && e.depth < 8.0,
	      "another person after 1.5 s without a face: right from the first frame, through "
	      "a blink (%.2f / %.2f mm)",
	      e.side, e.depth);
	run_scene(scene_short_loss, 6.0, opt(true), &g_a);
	const struct err s = worst_from_truth(&g_a, 4.4, 6.0);
	check(s.side < 1.0 && s.depth < 8.0,
	      "0.4 s without the face, then a blink: the learned point is kept (%.2f / %.2f mm)", s.side, s.depth);
}

static void
test_smile(void)
{
	run_scene(scene_smile, 9.0, opt(true), &g_a);
	run_scene(scene_still, 9.0, opt(true), &g_b);
	const struct err e = worst_between(&g_a, &g_b, 0.0, 9.0);
	check(e.side < 1.2 && e.depth < 5.0, "a smile and a blink in it: %.2f / %.2f mm", e.side, e.depth);
}

static double
spread(const struct run *r, int axis, double t0, double t1)
{
	double s = 0, s2 = 0;
	int n = 0;
	for (int i = 0; i < r->n; i++) {
		if (r->t[i] >= t0 && r->t[i] <= t1) {
			const double x = 1000.0 * (double)r->eye[i][0][axis];
			s += x;
			s2 += x * x;
			n++;
		}
	}
	return sqrt(fmax(s2 / n - (s / n) * (s / n), 0.0));
}

static double
mean_z(const struct run *r, double t0, double t1)
{
	double s = 0;
	int n = 0;
	for (int i = 0; i < r->n; i++) {
		if (r->t[i] >= t0 && r->t[i] <= t1) {
			s += 1000.0 * (double)r->eye[i][0][2];
			n++;
		}
	}
	return s / n;
}

static void
test_noise(void)
{
	struct opts on = opt(true), off = opt(false);
	on.noise_px = off.noise_px = 0.3f;
	run_scene(scene_still, 20.0, on, &g_a);
	run_scene(scene_still, 20.0, off, &g_b);
	const double ax = spread(&g_a, 0, 4, 20), az = spread(&g_a, 2, 4, 20);
	const double bx = spread(&g_b, 0, 4, 20), bz = spread(&g_b, 2, 4, 20);
	check(ax < bx && az < 0.6 * bz, "still head, noisy mesh: spread x %.3f mm, z %.2f mm (off %.3f, %.2f)", ax, az,
	      bx, bz);
	const double za = mean_z(&g_a, 4, 20), zb = mean_z(&g_b, 4, 20);
	check(fabs(za / zb - 1.0) < 0.01, "  the same distance on average (%.1f mm, off %.1f)", za, zb);
	run_scene(scene_still_blinks, 20.0, on, &g_a);
	run_scene(scene_still_blinks, 20.0, off, &g_b);
	const struct err a = worst_from_truth(&g_a, 1.9, 20.0), b = worst_from_truth(&g_b, 1.9, 20.0);
	check(a.side < 0.7 * b.side && a.depth < 0.5 * b.depth,
	      "  with blinks: %.2f / %.2f mm from the true eye (off %.2f / "
	      "%.2f)",
	      a.side, a.depth, b.side, b.depth);
}

//! Share of the samples in [t0, t1] with the camera block.
static double
camera_share(const struct run *r, double t0, double t1)
{
	int n = 0, c = 0;
	for (int i = 0; i < r->n; i++) {
		if (r->t[i] >= t0 && r->t[i] <= t1) {
			n++;
			c += (r->flags[i] & XRT_TRACKING_SAMPLE_CAMERA_VALID) ? 1 : 0;
		}
	}
	return n > 0 ? (double)c / n : -1.0;
}

static void
test_look_down(void)
{
	run_scene(scene_look_down, 12.0, opt(true), &g_a);
	run_scene(scene_still, 12.0, opt(true), &g_b);
	const struct err e = worst_between(&g_a, &g_b, 0.0, 12.0);
	check(e.side < 0.3 && e.depth < 1.5, "looking down for 9 s with a blink in it: %.2f / %.2f mm", e.side,
	      e.depth);
	check(camera_share(&g_a, 4.0, 7.9) == 1.0, "  the iris is visible: the camera block stays");
}

static void
test_camera_block(void)
{
	run_scene(scene_still_blinks, 3.5, opt(true), &g_a);
	check(camera_share(&g_a, 0.5, 2.0) == 1.0, "open eyes: the camera block is there");
	check(camera_share(&g_a, 2.06, 2.2) == 0.0, "during a blink it is not");
	check(camera_share(&g_a, 2.3, 3.5) == 1.0, "and it is back after it");
	bool tracking = true, raw = true;
	run_scene(scene_still_blinks, 3.5, opt(false), &g_b);
	for (int i = 0; i < g_a.n; i++) {
		tracking = tracking && (g_a.flags[i] & XRT_TRACKING_SAMPLE_TRACKING) != 0;
		if (g_a.flags[i] & XRT_TRACKING_SAMPLE_CAMERA_VALID) {
			raw = raw && g_a.raw_dist[i] == g_b.raw_dist[i];
		}
	}
	check(tracking, "TRACKING stays set through a blink");
	check(raw, "the block is this frame's own measurement, the same as with the setting off");
	check(camera_share(&g_b, 0.0, 3.5) == 1.0, "off: always there, as before");
	// The calibration asks the user to close the left eye and hold it: its samples must keep coming.
	run_scene(scene_wink, 10.0, opt(true), &g_a);
	check(camera_share(&g_a, 3.05, 3.5) == 0.0 && camera_share(&g_a, 3.75, 6.9) == 1.0,
	      "one eye held closed: missing for the first moment only");
	run_scene(scene_start_shut, 1.4, opt(true), &g_a);
	check(camera_share(&g_a, 0.0, 0.35) == 0.0, "nothing before an eye has been seen open");
}

static void
test_rates(void)
{
	static const double k_fps[3] = {15.0, 30.0, 60.0};
	struct opts o = opt(true);
	// The held wink with the learning gate forced open: how far the point creeps in 4 s is the learning speed.
	double creep[3];
	for (int i = 0; i < 3; i++) {
		o.fps = k_fps[i];
		o.learn_openness = -1.0f;
		run_scene(scene_wink, 7.0, o, &g_a);
		creep[i] = 1000.0 * hypot(g_a.eye[g_a.n - 1][0][0] - g_a.eye[0][0][0],
		                          g_a.eye[g_a.n - 1][0][1] - g_a.eye[0][0][1]);
		o.learn_openness = 0.0f;
		run_scene(scene_still_blinks, 12.0, o, &g_a);
		run_scene(scene_still, 12.0, o, &g_b);
		const struct err e = worst_between(&g_a, &g_b, 0.0, 12.0);
		check(e.side < 0.3 && e.depth < 1.5, "%.0f fps: blinks move it %.2f / %.2f mm", k_fps[i], e.side,
		      e.depth);
	}
	check(
	    creep[1] > 1.0 && fabs(creep[0] / creep[1] - 1.0) < 0.1 && fabs(creep[2] / creep[1] - 1.0) < 0.1,
	    "learning runs on capture time: the same distance learned in 4 s at 15 / 30 / 60 fps (%.2f, %.2f, %.2f mm)",
	    creep[0], creep[1], creep[2]);
}

//! A deliberately broken version (it also learns while the eye is closed) must fail what the wink case asserts.
static void
test_broken(void)
{
	struct opts o = opt(true);
	o.learn_openness = -1.0f;
	run_scene(scene_wink, 10.0, o, &g_a);
	run_scene(scene_still, 10.0, opt(true), &g_b);
	const struct err e = worst_between(&g_a, &g_b, 0.0, 10.0);
	check(e.side > 3.0 * 0.3 && e.depth > 3.0 * 1.5,
	      "learning during the closure is caught: %.2f / %.2f mm (limits 0.3 / "
	      "1.5)",
	      e.side, e.depth);
}

int
main(int argc, char **argv)
{
	static const struct
	{
		const char *name;
		void (*fn)(void);
	} k_cases[] = {{"fit", test_fit},
	               {"still", test_still},
	               {"moving", test_moving},
	               {"wink", test_wink},
	               {"start", test_start},
	               {"new-person", test_new_person},
	               {"smile", test_smile},
	               {"noise", test_noise},
	               {"look-down", test_look_down},
	               {"camera-block", test_camera_block},
	               {"rates", test_rates},
	               {"broken", test_broken}};
	const char *which = argc > 1 ? argv[1] : "all";
	bool ran = false;
	for (size_t i = 0; i < sizeof(k_cases) / sizeof(k_cases[0]); i++) {
		if (strcmp(which, "all") == 0 || strcmp(which, k_cases[i].name) == 0) {
			k_cases[i].fn();
			ran = true;
		}
	}
	check(ran, "case '%s'", which);
	printf("%s\n", g_fail ? "FAILED" : "ok");
	return g_fail ? 1 : 0;
}
