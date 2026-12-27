/*
 * Blob detection
 * Copyright 2014-2015 Philipp Zabel
 * Copyright 2019-2023 Jan Schmidt
 * SPDX-License-Identifier:	LGPL-2.0+ or BSL-1.0
 */
/*!
 * @file
 * @brief  Blob thresholding and tracking in camera frames
 * @author Jan Schmidt <jan@centricular.com>
 * @ingroup constellation
 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "util/u_logging.h"

#include "blobwatch.h"

/* Keep enough history frames that the caller can keep hold
 * of a previous blobservation and pass it to the long term
 * tracker while we still have 2 left to ping-pong between */
#define NUM_FRAMES_HISTORY 5
#define MAX_EXTENTS_PER_LINE 30

/* Room for every lit scanline segment and connected region of one frame. A frame with LEDs, lamps and
 * windows needs a few hundred; past the limit, further segments are ignored. */
#define MAX_RUNS 8192
#define MAX_REGIONS 4096
#define NO_RUN UINT16_MAX

/* Up to this size (in pixels, less one) a blob is accepted whatever its shape. */
#define BLOB_ANY_SHAPE_MAX_WH 35
/* A larger blob must look like a filled ellipse. The hard limit is about a 7 mm LED seen from 2 cm
 * (66 pixels at the 190 pixel focal length of the Rift S) plus half as much again for glare. */
#define BLOB_ELLIPSE_MAX_WH 96

/* LEDs that can be separated within one region, along its long axis. */
#define MAX_SPLIT 4
/* Regions longer than this are not searched for merged LEDs: a chain of the largest accepted blobs. */
#define SPLIT_MAX_WH (2 * BLOB_ELLIPSE_MAX_WH)
/* Two lobes are separate LEDs if the light across the waist between them is below this share of the
 * weaker lobe's. Equal flat discs reach it when their centres are about 0.6 diameters apart. */
#define SPLIT_WAIST_RATIO 0.8f
/* Long to short axis variance below which a region is too round to hold two LEDs side by side. */
#define SPLIT_MIN_ELONGATION 1.5f
/* Smallest lobe that counts as an LED, in pixels. */
#define SPLIT_MIN_AREA 3

/* Set to 1 to do extra array tracking consistency checks */
#define CONSISTENCY_CHECKS 0

#define QUEUE_ENTRIES (NUM_FRAMES_HISTORY + 1)

#define abs(x) ((x) >= 0 ? (x) : -(x))
#define min(x, y) ((x) < (y) ? (x) : (y))
#define max(x, y) ((x) > (y) ? (x) : (y))

/* Contiguous lit pixels on one scanline */
struct run
{
	uint16_t y;
	uint16_t start;
	uint16_t end;
	uint16_t region;
	uint16_t next; /* Next run of the same region, or NO_RUN */
};

/* Connected runs. Regions that turn out to touch further down are joined into the older one. */
struct region
{
	uint16_t parent; /* Own index unless joined into another region */
	uint16_t first_run;
	uint16_t last_run;

	uint16_t top;
	uint16_t bottom;
	uint16_t left;
	uint16_t right;
	uint32_t area;

	/* Maximum pixel colour detected */
	uint8_t max_pixel;
};

typedef struct blobservation_queue blobservation_queue;

struct blobservation_queue
{
	blobservation *data[QUEUE_ENTRIES];
	unsigned int head, tail;
};

#define INIT_QUEUE(q) (q)->head = (q)->tail = 0;

#define PUSH_QUEUE(q, b)                                                                                               \
	do {                                                                                                           \
		unsigned int next = ((q)->tail + 1) % QUEUE_ENTRIES;                                                   \
		assert(next != (q)->head); /* Check there's room */                                                    \
		assert((b) != NULL);                                                                                   \
		(q)->data[(q)->tail] = (b);                                                                            \
		(q)->tail = next;                                                                                      \
	} while (0)

static blobservation *
POP_QUEUE(blobservation_queue *q)
{
	blobservation *b;
	unsigned int next_head = (q->head + 1) % QUEUE_ENTRIES;

	if ((q)->tail == (q)->head) /* Check there's something in the queue */
		return NULL;

	b = q->data[q->head];
	q->head = next_head;

	return b;
}

/*
 * Blob detector internal state
 */
struct blobwatch
{
	uint32_t next_blob_id;
	uint8_t pixel_threshold;         /* Minimum pixel magnitude considered non-black */
	uint8_t blob_required_threshold; /* Minimum pixel magnitude a blob must contain somewhere to be retained */

	bool debug;

	/* Working storage for the frame being processed */
	struct run runs[MAX_RUNS];
	struct region regions[MAX_REGIONS];
	unsigned int num_runs;
	unsigned int num_regions;

	blobservation observations[NUM_FRAMES_HISTORY];

	blobservation_queue observation_q;

	blobservation *last_observation;
};

/*
 * Allocates and initializes blobwatch structure.
 *
 * Returns the newly allocated blobwatch structure.
 */
blobwatch *
blobwatch_new(uint8_t pixel_threshold, uint8_t blob_required_threshold)
{
	blobwatch *bw = malloc(sizeof(*bw));
	int i;

	if (!bw)
		return NULL;

	memset(bw, 0, sizeof(*bw));
	bw->next_blob_id = 1;

	/* Minimum pixel magnitude to be included in a blob at all */
	bw->pixel_threshold = pixel_threshold;

	/* Require at least 1 pixel over this threshold in a blob -
	 * allows for collecting fainter blobs, as long as they have a bright
	 * point somewhere, and helps to eliminate generally faint background noise */
	bw->blob_required_threshold = blob_required_threshold;

	bw->last_observation = NULL;
	bw->debug = true;

	INIT_QUEUE(&bw->observation_q);
	/* Push all observations into the available queue */
	for (i = 0; i < NUM_FRAMES_HISTORY; i++)
		PUSH_QUEUE(&bw->observation_q, bw->observations + i);

	return bw;
}

void
blobwatch_free(blobwatch *bw)
{
	free(bw);
}

static void
compute_greysum(struct xrt_frame *frame, const struct region *r, float *led_x, float *led_y)
{
	const uint16_t width = r->right - r->left + 1;
	const uint16_t height = r->bottom - r->top + 1;
	uint8_t *pixels;
	uint16_t x, y;
	uint32_t x_pos, y_pos;
	uint32_t greysum_total = 0, greysum_x = 0, greysum_y = 0;

	/* Point to top left pixel of the region */
	pixels = frame->data + frame->stride * r->top + r->left;

	for (y = 0; y < height; y++) {
		/* Use 1...frame_width/height as coords, otherwise the first column never contributes anything */
		y_pos = r->top + y + 1;
		x_pos = r->left + 1;

		for (x = 0; x < width; x++) {
			uint32_t pix = pixels[x];

			greysum_total += pix;
			greysum_x += x_pos * pix;
			greysum_y += y_pos * pix;
			x_pos++;
		}

		pixels += frame->stride;
	}

	*led_x = (float)(greysum_x) / greysum_total - 1;
	*led_y = (float)(greysum_y) / greysum_total - 1;
}

/*
 * Stores the blob covering region r in the observation, if there is room.
 */
static void
store_blob(blobwatch *bw, blobservation *ob, const struct region *r, float led_x, float led_y)
{
	if (ob->num_blobs >= MAX_BLOBS_PER_FRAME)
		return;

	struct blob *b = &ob->blobs[ob->num_blobs++];
	b->blob_id = bw->next_blob_id++;
	b->x = led_x;
	b->y = led_y;
	b->vx = 0;
	b->vy = 0;

	b->left = r->left;
	b->top = r->top;
	b->width = r->right - r->left + 1;
	b->height = r->bottom - r->top + 1;
	b->area = r->area;
	b->age = 0;
	b->track_index = -1;
	b->id_age = 0;
	b->prev_led_id = b->led_id = LED_INVALID_ID;
	b->brightness = r->max_pixel;
}

/*
 * Mean and spread of a set of pixels, with the direction of its long axis.
 */
struct moments
{
	double weight, x, y, xx, yy, xy;

	float mean_x, mean_y;
	float axis_x, axis_y;      /* Unit vector along the long axis */
	float var_long, var_short; /* Variance along and across it */
};

/*
 * Adds pixels of one scanline, given the sums of their weight w, w * x and w * x * x.
 */
static void
moments_add(struct moments *m, uint32_t w, uint32_t wx, uint32_t wxx, double y)
{
	m->weight += w;
	m->x += wx;
	m->y += w * y;
	m->xx += wxx;
	m->yy += w * y * y;
	m->xy += wx * y;
}

static void
moments_finish(struct moments *m)
{
	double mx = m->x / m->weight;
	double my = m->y / m->weight;
	/* A pixel is a unit square, not a point */
	double xx = m->xx / m->weight - mx * mx + 1.0 / 12.0;
	double yy = m->yy / m->weight - my * my + 1.0 / 12.0;
	double xy = m->xy / m->weight - mx * my;
	double spread = sqrt((xx - yy) * (xx - yy) + 4.0 * xy * xy);
	double angle = 0.5 * atan2(2.0 * xy, xx - yy);

	m->mean_x = (float)mx;
	m->mean_y = (float)my;
	m->axis_x = (float)cos(angle);
	m->axis_y = (float)sin(angle);
	m->var_long = (float)(0.5 * (xx + yy + spread));
	m->var_short = (float)(0.5 * (xx + yy - spread));
}

/*
 * Position along the long axis, in pixels from the mean.
 */
static inline float
moments_along(const struct moments *m, float x, float y)
{
	return (x - m->mean_x) * m->axis_x + (y - m->mean_y) * m->axis_y;
}

/*
 * Looks for LEDs that ran together in one region, and returns where to cut it along its long axis.
 *
 * Two merged LEDs leave a waist between them, and usually a dip in brightness too. Adding up the light
 * across the long axis shows both, also when the LEDs are saturated and only the waist is left. A single
 * LED seen from the side is long too, but has no waist.
 *
 * Returns the number of cuts written to cuts, 0 for a single LED.
 */
static int
find_cuts(const blobwatch *bw,
          const struct xrt_frame *frame,
          const struct region *r,
          struct moments *m,
          float cuts[MAX_SPLIT - 1])
{
	float light[2 * SPLIT_MAX_WH + 4] = {0};
	const int width = r->right - r->left + 1;
	const int height = r->bottom - r->top + 1;

	/* An upright, evenly round or square box that is well filled is one LED: skip the pixel pass. Merged
	 * LEDs make the box long, or leave its corners empty when they lie diagonally. */
	if (4 * max(width, height) < 5 * min(width, height) && 100 * r->area > 72u * width * height)
		return 0;

	*m = (struct moments){0};
	for (uint16_t i = r->first_run; i != NO_RUN; i = bw->runs[i].next) {
		const struct run *run = &bw->runs[i];
		const uint8_t *line = frame->data + frame->stride * run->y;
		uint32_t w = 0, wx = 0, wxx = 0; /* At most 255 * SPLIT_MAX_WH ^ 3 / 3, which fits */
		for (uint32_t x = run->start; x <= run->end; x++) {
			uint32_t pix = line[x] - bw->pixel_threshold;
			uint32_t pos = x - r->left;
			w += pix;
			wx += pix * pos;
			wxx += pix * pos * pos;
		}
		moments_add(m, w, wx, wxx, run->y - r->top);
	}
	moments_finish(m);
	m->mean_x += r->left;
	m->mean_y += r->top;
	if (m->var_long < SPLIT_MIN_ELONGATION * m->var_short)
		return 0;

	/* Share each pixel between the two nearest steps, so a tilted axis does not add ripples */
	const int middle = SPLIT_MAX_WH + 1;
	const int last = 2 * SPLIT_MAX_WH + 3;
	for (uint16_t i = r->first_run; i != NO_RUN; i = bw->runs[i].next) {
		const struct run *run = &bw->runs[i];
		const uint8_t *line = frame->data + frame->stride * run->y;
		for (int x = run->start; x <= run->end; x++) {
			float along = moments_along(m, x, run->y) + middle;
			int step = (int)along;
			if (step < 0 || step >= last)
				continue;
			float w = line[x] - bw->pixel_threshold;
			light[step] += w * (step + 1 - along);
			light[step + 1] += w * (along - step);
		}
	}

	int num_cuts = 0;
	float peak = 0, waist = 0;
	int waist_at = 0;
	for (int i = 0; i <= last; i++) {
		if (light[i] >= peak && waist_at == 0) {
			peak = light[i];
			waist = peak;
			continue;
		}
		if (waist_at == 0 || light[i] < waist) {
			waist = light[i];
			waist_at = i;
			continue;
		}
		if (waist < SPLIT_WAIST_RATIO * min(peak, light[i])) {
			/* Rose again far enough: the waist separated two lobes */
			if (num_cuts == MAX_SPLIT - 1)
				break;
			cuts[num_cuts++] = waist_at - middle;
			peak = waist = light[i];
			waist_at = 0;
		} else if (light[i] >= peak) {
			/* Only a ripple on the way up */
			peak = waist = light[i];
			waist_at = 0;
		}
	}
	return num_cuts;
}

/*
 * Whether a large blob is a filled ellipse, as a close LED is. Windows, light strips, and lit walls have
 * corners, gaps or ragged edges.
 */
static bool
is_ellipse(const blobwatch *bw, const struct region *r, const struct moments *split, float from, float to)
{
	struct moments m = {0};
	unsigned int area = 0, outside = 0;

	for (int pass = 0; pass < 2; pass++) {
		for (uint16_t i = r->first_run; i != NO_RUN; i = bw->runs[i].next) {
			const struct run *run = &bw->runs[i];
			uint32_t w = 0, wx = 0, wxx = 0;
			for (int x = run->start; x <= run->end; x++) {
				if (split != NULL) {
					float along = moments_along(split, x, run->y);
					if (along < from || along >= to)
						continue;
				}
				if (pass == 0) {
					uint32_t pos = x - r->left;
					w++;
					wx += pos;
					wxx += pos * pos;
					continue;
				}
				float px = x - r->left;
				float py = run->y - r->top;
				float along = moments_along(&m, px, py);
				float across = (py - m.mean_y) * m.axis_x - (px - m.mean_x) * m.axis_y;
				if (along * along / m.var_long + across * across / m.var_short > 4.4f)
					outside++;
			}
			if (pass == 0) {
				moments_add(&m, w, wx, wxx, run->y - r->top);
				area += w;
			}
		}
		if (pass == 0)
			moments_finish(&m);
	}

	/* The edge of a filled ellipse is two standard deviations out, so its area follows from its spread.
	 * A gap or hole makes the real area smaller, and corners reach further out: 7% of a rectangle does. */
	return area > 0.9f * 4.0f * (float)M_PI * sqrtf(m.var_long * m.var_short) && outside < 0.03f * area &&
	       m.var_long < 16.0f * m.var_short;
}

/*
 * Whether region r has the size, and if large the shape, of an LED. With split set, only the part
 * between from and to along its axis counts, and r is the bounding box of that part.
 */
static bool
is_led_sized(const blobwatch *bw, const struct region *r, const struct moments *split, float from, float to)
{
	const int wh = max(r->right - r->left, r->bottom - r->top);
	return wh <= BLOB_ANY_SHAPE_MAX_WH || (wh <= BLOB_ELLIPSE_MAX_WH && is_ellipse(bw, r, split, from, to));
}

static void
region_to_blobs(blobwatch *bw, blobservation *ob, const struct region *r, struct xrt_frame *frame)
{
	/* Don't store unless there was at least one "bright enough" pixel in the blob */
	if (r->max_pixel < bw->blob_required_threshold) {
		ob->dropped_dark_blobs++;
		return;
	}

	/* Don't store 1x1 blobs */
	if (r->area == 1)
		return;

	const int wh = max(r->right - r->left, r->bottom - r->top);
	if (wh > SPLIT_MAX_WH)
		return;

	struct moments m;
	float cuts[MAX_SPLIT - 1];
	int num_cuts = find_cuts(bw, frame, r, &m, cuts);

	if (num_cuts > 0) {
		struct region part[MAX_SPLIT];
		uint32_t sum[MAX_SPLIT] = {0}, sum_x[MAX_SPLIT] = {0}, sum_y[MAX_SPLIT] = {0};
		bool valid = true;

		for (int p = 0; p <= num_cuts; p++) {
			part[p] = (struct region){
			    .first_run = r->first_run, .top = UINT16_MAX, .left = UINT16_MAX, .right = 0};
		}
		for (uint16_t i = r->first_run; i != NO_RUN; i = bw->runs[i].next) {
			const struct run *run = &bw->runs[i];
			const uint8_t *line = frame->data + frame->stride * run->y;
			for (int x = run->start; x <= run->end; x++) {
				float along = moments_along(&m, x, run->y);
				int p = 0;
				while (p < num_cuts && along >= cuts[p])
					p++;
				struct region *q = &part[p];
				q->top = min(q->top, run->y);
				q->bottom = max(q->bottom, run->y);
				q->left = min(q->left, x);
				q->right = max(q->right, x);
				q->max_pixel = max(q->max_pixel, line[x]);
				q->area++;
				sum[p] += line[x];
				sum_x[p] += line[x] * (uint32_t)(x - r->left);
				sum_y[p] += line[x] * (uint32_t)(run->y - r->top);
			}
		}
		for (int p = 0; p <= num_cuts; p++)
			valid = valid && part[p].area >= SPLIT_MIN_AREA;

		if (valid) {
			for (int p = 0; p <= num_cuts; p++) {
				float from = p == 0 ? -INFINITY : cuts[p - 1];
				float to = p == num_cuts ? INFINITY : cuts[p];
				if (part[p].max_pixel < bw->blob_required_threshold) {
					ob->dropped_dark_blobs++;
				} else if (is_led_sized(bw, &part[p], &m, from, to)) {
					store_blob(bw, ob, &part[p], r->left + (float)sum_x[p] / sum[p],
					           r->top + (float)sum_y[p] / sum[p]);
				}
			}
			return;
		}
	}

	if (is_led_sized(bw, r, NULL, 0, 0)) {
		float led_x, led_y;

		compute_greysum(frame, r, &led_x, &led_y);
		store_blob(bw, ob, r, led_x, led_y);
	}
}

static uint16_t
find_region(blobwatch *bw, uint16_t i)
{
	while (bw->regions[i].parent != i)
		i = bw->regions[i].parent = bw->regions[bw->regions[i].parent].parent;
	return i;
}

/*
 * Joins two regions into the older one and returns its index.
 */
static uint16_t
join_regions(blobwatch *bw, uint16_t a, uint16_t b)
{
	if (a == b)
		return a;

	const uint16_t keep = min(a, b);
	const uint16_t gone = max(a, b);
	struct region *to = &bw->regions[keep];
	const struct region *from = &bw->regions[gone];

	bw->runs[to->last_run].next = from->first_run;
	to->last_run = from->last_run;
	to->top = min(to->top, from->top);
	to->bottom = max(to->bottom, from->bottom);
	to->left = min(to->left, from->left);
	to->right = max(to->right, from->right);
	to->area += from->area;
	to->max_pixel = max(to->max_pixel, from->max_pixel);
	bw->regions[gone].parent = keep;
	return keep;
}

/*
 * Collects the contiguous ranges of pixels brighter than the pixel threshold in one scanline, up to
 * MAX_EXTENTS_PER_LINE of them, and joins each with every range it touches on the scanline above, whose
 * runs are numbered prev to prev_end.
 */
static void
process_scanline(
    const uint8_t *line, blobwatch *bw, uint32_t y, unsigned int prev, unsigned int prev_end, struct xrt_frame *frame)
{
	int num_extents = 0;

	for (uint32_t x = 0; x < frame->width; x++) {
		/* Loop until pixel value exceeds threshold */
		if (line[x] <= bw->pixel_threshold)
			continue;

		if (num_extents++ == MAX_EXTENTS_PER_LINE || bw->num_runs == MAX_RUNS || bw->num_regions == MAX_REGIONS)
			return;

		uint8_t max_pixel = line[x];
		const uint32_t start = x++;

		/* Loop until pixel value falls below threshold */
		while (x < frame->width && line[x] > bw->pixel_threshold) {
			max_pixel = max(max_pixel, line[x]);
			x++;
		}
		const uint32_t end = x - 1;

		const uint16_t run = bw->num_runs++;
		uint16_t region = bw->num_regions++;
		bw->runs[run] = (struct run){.y = y, .start = start, .end = end, .next = NO_RUN};
		bw->regions[region] = (struct region){
		    .parent = region,
		    .first_run = run,
		    .last_run = run,
		    .top = y,
		    .bottom = y,
		    .left = start,
		    .right = end,
		    .area = end - start + 1,
		    .max_pixel = max_pixel,
		};

		while (prev < prev_end && bw->runs[prev].end < start)
			prev++;
		/* The last range above can reach the next one on this line too, so it is not skipped here */
		for (unsigned int i = prev; i < prev_end && bw->runs[i].start <= end; i++)
			region = join_regions(bw, find_region(bw, bw->runs[i].region), region);

		bw->runs[run].region = region;
	}
}

/*
 * Finds the connected regions of a frame and stores the resulting blobs in ob->blobs.
 */
static void
process_frame(blobwatch *bw, blobservation *ob, struct xrt_frame *frame)
{
	ob->num_blobs = 0;
	ob->dropped_dark_blobs = 0;
	bw->num_runs = 0;
	bw->num_regions = 0;

	unsigned int prev = 0;
	const uint8_t *line = frame->data;
	for (uint32_t y = 0; y < frame->height; y++) {
		const unsigned int prev_end = bw->num_runs;
		process_scanline(line, bw, y, prev, prev_end, frame);
		prev = prev_end;
		line += frame->stride;
	}

	for (unsigned int i = 0; i < bw->num_regions; i++) {
		if (bw->regions[i].parent == i)
			region_to_blobs(bw, ob, &bw->regions[i], frame);
	}
}

/*
 * Finds the first free tracking slot.
 */
static int
find_free_track(uint8_t *tracked)
{
	int i;

	for (i = 0; i < MAX_BLOBS_PER_FRAME; i++) {
		if (tracked[i] == 0)
			return i;
	}

	return -1;
}

void
copy_matching_blob(struct blob *to, struct blob *from)
{
	to->blob_id = from->blob_id;
	to->vx = to->x - from->x;
	to->vy = to->y - from->y;
	to->id_age = from->id_age;
	to->led_id = from->led_id;
	to->age = from->age + 1;
}

/*
 * Detects blobs in the current frame and compares them with the observation
 * history. The returned blobservation in the `output` variable must be returned
 * to the blobwatch via blobwatch_release_observation()
 */
void
blobwatch_process(blobwatch *bw, struct xrt_frame *frame, blobservation **output)
{
	blobservation *ob = POP_QUEUE(&bw->observation_q);
	assert(ob != NULL);

	process_frame(bw, ob, frame);

	/* Return observed blobs */
	if (output) {
		*output = ob;
	}

	/* If there is no previous observation, our work is done here - no need to match
	 * blobs against the prior */
	if (bw->last_observation == NULL) {
		bw->last_observation = ob;
		return;
	}

	blobservation *last_ob = bw->last_observation;
	int closest_ob[MAX_BLOBS_PER_FRAME];             // index of last_ob that is closest to each ob
	int closest_last_ob[MAX_BLOBS_PER_FRAME];        // index of ob that is closest to each last_ob
	int closest_last_ob_distsq[MAX_BLOBS_PER_FRAME]; // distsq of ob that is closest to each last_ob
	int i, j;

	/* Clear closest_* */
	for (i = 0; i < MAX_BLOBS_PER_FRAME; i++) {
		closest_ob[i] = -1;
		closest_last_ob[i] = -1;
		closest_last_ob_distsq[i] = 1000000;
	}

	int scan_again = 1;
	int scan_times = 0;
	while (scan_again) {
		scan_again = 0;

		/* Try to match each blob with the closest blob from the previous frame. */
		for (i = 0; i < ob->num_blobs; i++) {
			if (closest_ob[i] != -1)
				continue; // already has a match

			struct blob *b2 = &ob->blobs[i];
			int closest_j = -1;
			int closest_distsq = -1;

			for (j = 0; j < last_ob->num_blobs; j++) {
				struct blob *b1 = &last_ob->blobs[j];
				int x, y, dx, dy, distsq;

				/* Estimate b1's next position */
				x = b1->x + b1->vx;
				y = b1->y + b1->vy;

				/* Absolute distance */
				dx = abs(x - b2->x);
				dy = abs(y - b2->y);
				distsq = dx * dx + dy * dy;

				if (closest_distsq < 0 || distsq < closest_distsq) {
					if (closest_last_ob[j] != -1 && closest_last_ob_distsq[j] <= distsq) {
						// some blob already claimed this one as closest
						// don't usurp if previous one is closer
						continue;
					}
					closest_j = j;
					closest_distsq = distsq;
				}
			}

			closest_ob[i] = closest_j;

			// didn't find any matching blobs
			if (closest_j < 0)
				continue;

			if (closest_last_ob[closest_j] != -1) {
				// we are usurping some other blob because we are closer
				closest_ob[closest_last_ob[closest_j]] = -1;
				scan_again++;
			}

			closest_last_ob[closest_j] = i;
			closest_last_ob_distsq[closest_j] = closest_distsq;
		}

		if (scan_times++ > 100) {
			U_LOG_W("blob matching looped excessively. scan_times: %d", scan_times);
		}
	}

	/* Copy blobs that found a closest match */
	for (i = 0; i < ob->num_blobs; i++) {
		if (closest_ob[i] < 0)
			continue; // no match

		struct blob *b2 = &ob->blobs[i];
		struct blob *b1 = &last_ob->blobs[closest_ob[i]];

		if (b1->track_index >= 0 && ob->tracked[b1->track_index] == 0) {
			/* Only overwrite tracks that are not already set */
			b2->track_index = b1->track_index;
			ob->tracked[b2->track_index] = i + 1;
		}
		copy_matching_blob(b2, b1);
	}

	/*
	 * Clear the tracking array where blobs have gone missing.
	 */
	for (i = 0; i < MAX_BLOBS_PER_FRAME; i++) {
		int t = ob->tracked[i];
		if (t > 0 && ob->blobs[t - 1].track_index != i)
			ob->tracked[i] = 0;
	}

	/*
	 * Associate newly tracked blobs with a free space in the
	 * tracking array.
	 */
	for (i = 0; i < ob->num_blobs; i++) {
		struct blob *b2 = &ob->blobs[i];

		if (b2->age > 0 && b2->track_index < 0)
			b2->track_index = find_free_track(ob->tracked);
		if (b2->track_index >= 0)
			ob->tracked[b2->track_index] = i + 1;
	}

#if CONSISTENCY_CHECKS
	/* Check blob <-> tracked array links for consistency */
	for (i = 0; i < ob->num_blobs; i++) {
		struct blob *b = &ob->blobs[i];

		if (b->track_index >= 0 && ob->tracked[b->track_index] != i + 1) {
			U_LOG_W("Inconsistency! %d != %d", ob->tracked[b->track_index], i + 1);
		}
	}
#endif

	bw->last_observation = ob;
}

struct blob *
blobwatch_find_blob_at(blobwatch *bw, int x, int y)
{
	blobservation *ob = bw->last_observation;
	int i;

	if (ob == NULL) {
		/* No blobs to match against yet */
		return NULL;
	}

	for (i = 0; i < ob->num_blobs; i++) {
		struct blob *b = ob->blobs + i;
		int dx = abs(x - b->x);
		int dy = abs(y - b->y);

		/* Check if the target is outside the bounding box */
		if (2 * dx > b->width || 2 * dy > b->height)
			continue;
		return b;
	}

	return NULL;
}

void
blobwatch_update_labels(blobwatch *bw, blobservation *ob, uint8_t device_id)
{
	/* Take the observation in ob and replace any labels for the given device in
	 * the most recent observation with labels from this observation */
	/* FIXME: This is an n^2 match for simplicity. Filtering out blobs with no LED
	 * label and sorting the blobs by ID might make things quicker for larger numbers
	 * of blobs - needs testing. */
	blobservation *last_ob = bw->last_observation;
	int i, l;

	if (last_ob == NULL || last_ob == ob) {
		/* No label transfers needed, increment the ID age */
		for (i = 0; i < ob->num_blobs; i++) {
			struct blob *b = ob->blobs + i;
			if (b->led_id != LED_INVALID_ID && b->led_id == b->prev_led_id)
				b->id_age++;
			else
				b->id_age = 0;
		}
		return;
	}

	/* Clear all labels for the indicated device */
	for (l = 0; l < last_ob->num_blobs; l++) {
		struct blob *new_b = last_ob->blobs + l;
		if (LED_OBJECT_ID(new_b->led_id) == device_id) {
			new_b->prev_led_id = new_b->led_id;
			new_b->led_id = LED_INVALID_ID;
		}
	}

	/* Transfer all labels for matching blob ids */
	for (i = 0; i < ob->num_blobs; i++) {
		struct blob *b = ob->blobs + i;
		if (LED_OBJECT_ID(b->led_id) != device_id)
			continue; /* Not for this device */

		for (l = 0; l < last_ob->num_blobs; l++) {
			struct blob *new_b = last_ob->blobs + l;
			if (new_b->blob_id == b->blob_id) {
				if (bw->debug) {
					U_LOG_D("Found matching blob %u - labelled with LED id %x\n", b->blob_id,
					        b->led_id);
				}
				new_b->led_id = b->led_id;

				if (new_b->led_id == new_b->prev_led_id) {
					new_b->id_age++;
				} else {
					new_b->id_age = 0;
				}
			}
		}
	}
}

void
blobwatch_release_observation(blobwatch *bw, blobservation *ob)
{
	PUSH_QUEUE(&bw->observation_q, ob);
}
