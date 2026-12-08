/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2014 Bert Vermeulen <bert@biot.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <config.h>
#include <string.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

/** @cond PRIVATE */
#define LOG_PREFIX "soft-trigger"
/** @endcond */

SR_PRIV int logic_channel_unitsize(GSList *channels)
{
	int number = 0;
	struct sr_channel *channel;
	GSList *l;

	for (l = channels; l; l = l->next) {
		channel = l->data;
		if (channel->type == SR_CHANNEL_LOGIC)
			number++;
	}

	return (number + 7) / 8;
}

/*
 * Compile the trigger stages into bit masks. Returns FALSE when a stage
 * has no matches (client error) or a match cannot be expressed as masks.
 */
static gboolean compile_stage_masks(struct soft_trigger_logic *stl)
{
	struct sr_trigger_stage *stage;
	struct sr_trigger_match *match;
	struct soft_trigger_stage_masks *m;
	GSList *l, *ml;
	uint64_t bit;
	int i;

	stl->num_stages = g_slist_length(stl->trigger->stages);
	stl->stage_masks = g_malloc0_n(stl->num_stages, sizeof(*stl->stage_masks));

	for (l = stl->trigger->stages, i = 0; l; l = l->next, i++) {
		stage = l->data;
		if (!stage->matches)
			return FALSE;
		m = &stl->stage_masks[i];
		for (ml = stage->matches; ml; ml = ml->next) {
			match = ml->data;
			if (!match->channel->enabled)
				/* Ignore disabled channels with a trigger. */
				continue;
			if (match->channel->index < 0 ||
					match->channel->index >= stl->unitsize * 8)
				return FALSE;
			bit = UINT64_C(1) << match->channel->index;
			switch (match->match) {
			case SR_TRIGGER_ZERO:
				m->zero |= bit;
				break;
			case SR_TRIGGER_ONE:
				m->one |= bit;
				break;
			case SR_TRIGGER_RISING:
				m->rising |= bit;
				break;
			case SR_TRIGGER_FALLING:
				m->falling |= bit;
				break;
			case SR_TRIGGER_EDGE:
				m->edge |= bit;
				break;
			default:
				return FALSE;
			}
		}
	}

	return TRUE;
}

/*
 * Like soft_trigger_logic_new(), for drivers whose sample width depends on
 * the enabled channels: unitsize is the size in bytes of the samples that
 * are passed to soft_trigger_logic_check() and sent to the session.
 */
SR_PRIV struct soft_trigger_logic *soft_trigger_logic_new_unitsize(
		const struct sr_dev_inst *sdi, struct sr_trigger *trigger,
		int pre_trigger_samples, int unitsize)
{
	struct soft_trigger_logic *stl;

	stl = g_malloc0(sizeof(struct soft_trigger_logic));
	stl->sdi = sdi;
	stl->trigger = trigger;
	stl->unitsize = unitsize;
	stl->prev_sample = g_malloc0(stl->unitsize);
	stl->pre_trigger_size = stl->unitsize * pre_trigger_samples;
	stl->pre_trigger_buffer = g_try_malloc(stl->pre_trigger_size);
	if (pre_trigger_samples > 0 && !stl->pre_trigger_buffer) {
		/*
		 * Error out if g_try_malloc() failed (or was invoked as
		 * g_try_malloc(0)) *and* more than 0 pretrigger samples
		 * were requested.
		 */
		soft_trigger_logic_free(stl);
		return NULL;
	}
	stl->pre_trigger_head = stl->pre_trigger_buffer;

	if (stl->pre_trigger_size > 0 && !stl->pre_trigger_buffer) {
		soft_trigger_logic_free(stl);
		return NULL;
	}

	if (stl->unitsize <= (int)sizeof(uint64_t) &&
			!compile_stage_masks(stl)) {
		/* Fall back to the generic per-match path. */
		g_free(stl->stage_masks);
		stl->stage_masks = NULL;
		stl->num_stages = 0;
	}

	return stl;
}

SR_PRIV struct soft_trigger_logic *soft_trigger_logic_new(
		const struct sr_dev_inst *sdi, struct sr_trigger *trigger,
		int pre_trigger_samples)
{
	return soft_trigger_logic_new_unitsize(sdi, trigger,
		pre_trigger_samples, logic_channel_unitsize(sdi->channels));
}

/*
 * Only start matching once the pre-trigger window is full. Otherwise an
 * edge trigger fires on the first edge after the start and the capture
 * has less pre-trigger data than requested, often none.
 */
SR_PRIV void soft_trigger_logic_arm_when_full(struct soft_trigger_logic *stl)
{
	stl->arm_after_samples = stl->pre_trigger_size / stl->unitsize;
	stl->samples_until_armed = stl->arm_after_samples;
}

/*
 * Start over for a new frame: forget the pre-trigger data, the stage and
 * the previous sample, so that the next trigger does not match on the
 * previous frame's data.
 */
SR_PRIV void soft_trigger_logic_reset(struct soft_trigger_logic *stl)
{
	if (!stl)
		return;

	stl->cur_stage = 0;
	stl->count = 0;
	stl->pre_trigger_fill = 0;
	stl->pre_trigger_head = stl->pre_trigger_buffer;
	stl->samples_until_armed = stl->arm_after_samples;
	memset(stl->prev_sample, 0, stl->unitsize);
}

SR_PRIV void soft_trigger_logic_free(struct soft_trigger_logic *stl)
{
	g_free(stl->stage_masks);
	g_free(stl->pre_trigger_buffer);
	g_free(stl->prev_sample);
	g_free(stl);
}

static void pre_trigger_append(struct soft_trigger_logic *stl,
		uint8_t *buf, int len)
{
	/* Avoid uselessly copying more than the pre-trigger size. */
	if (len > stl->pre_trigger_size) {
		buf += len - stl->pre_trigger_size;
		len = stl->pre_trigger_size;
	}

	/* Update the filling level of the pre-trigger circular buffer. */
	stl->pre_trigger_fill = MIN(stl->pre_trigger_fill + len,
	                            stl->pre_trigger_size);

	/* Actually copy data to the pre-trigger circular buffer. */
	while (len > 0) {
		size_t size = MIN(stl->pre_trigger_buffer + stl->pre_trigger_size
		                  - stl->pre_trigger_head, len);
		memcpy(stl->pre_trigger_head, buf, size);
		stl->pre_trigger_head += size;
		if (stl->pre_trigger_head >= stl->pre_trigger_buffer
		                             + stl->pre_trigger_size)
			stl->pre_trigger_head = stl->pre_trigger_buffer;
		buf += size;
		len -= size;
	}
}

static void pre_trigger_send(struct soft_trigger_logic *stl,
		int *pre_trigger_samples)
{
	struct sr_datafeed_packet packet;
	struct sr_datafeed_logic logic;

	memset(&packet, 0, sizeof(packet));
	packet.type = SR_DF_LOGIC;
	packet.payload = &logic;
	logic.unitsize = stl->unitsize;

	if (pre_trigger_samples)
		*pre_trigger_samples = 0;

	/* If pre-trigger buffer not full, rewind head to the first valid sample. */
	if (stl->pre_trigger_fill < stl->pre_trigger_size)
		stl->pre_trigger_head = stl->pre_trigger_buffer;

	/* Send logic packets for the pre-trigger circular buffer content. */
	while (stl->pre_trigger_fill > 0) {
		size_t size = MIN(stl->pre_trigger_buffer + stl->pre_trigger_size
		                  - stl->pre_trigger_head, stl->pre_trigger_fill);
		if (stl->pre_trigger_send_cb) {
			stl->pre_trigger_send_cb(stl->sdi,
				stl->pre_trigger_head, size);
		} else {
			logic.length = size;
			logic.data = stl->pre_trigger_head;
			sr_session_send(stl->sdi, &packet);
		}
		stl->pre_trigger_head = stl->pre_trigger_buffer;
		stl->pre_trigger_fill -= size;
		if (pre_trigger_samples)
			*pre_trigger_samples += size / stl->unitsize;
	}
}

static gboolean logic_check_match(struct soft_trigger_logic *stl,
		uint8_t *sample, struct sr_trigger_match *match)
{
	int bit, prev_bit;
	gboolean result;

	stl->count++;
	result = FALSE;
	bit = *(sample + match->channel->index / 8)
			& (1 << (match->channel->index % 8));
	if (match->match == SR_TRIGGER_ZERO)
		result = bit == 0;
	else if (match->match == SR_TRIGGER_ONE)
		result = bit != 0;
	else {
		/* Edge matches. */
		if (stl->count == 1)
			/* First sample, don't have enough for an edge match yet. */
			return FALSE;
		prev_bit = *(stl->prev_sample + match->channel->index / 8)
				& (1 << (match->channel->index % 8));
		if (match->match == SR_TRIGGER_RISING)
			result = prev_bit == 0 && bit != 0;
		else if (match->match == SR_TRIGGER_FALLING)
			result = prev_bit != 0 && bit == 0;
		else if (match->match == SR_TRIGGER_EDGE)
			result = prev_bit != bit;
	}

	return result;
}

static inline uint64_t load_sample(const uint8_t *p, int unitsize)
{
	uint64_t v;
	int i;

	switch (unitsize) {
	case 1:
		return p[0];
	case 2:
		return RL16(p);
	case 4:
		return RL32(p);
	default:
		v = 0;
		for (i = 0; i < unitsize; i++)
			v |= (uint64_t)p[i] << (8 * i);
		return v;
	}
}

static inline gboolean stage_masks_match(const struct soft_trigger_stage_masks *m,
		uint64_t cur, uint64_t prev, gboolean have_prev)
{
	if ((cur & m->one) != m->one || (cur & m->zero) != 0)
		return FALSE;
	if (!(m->rising | m->falling | m->edge))
		return TRUE;
	if (!have_prev)
		/* First sample, don't have enough for an edge match yet. */
		return FALSE;

	return (~prev & cur & m->rising) == m->rising &&
		(prev & ~cur & m->falling) == m->falling &&
		((prev ^ cur) & m->edge) == m->edge;
}

static int soft_trigger_logic_check_masks(struct soft_trigger_logic *stl,
		uint8_t *buf, int len, int *pre_trigger_samples)
{
	const int unitsize = stl->unitsize;
	uint64_t cur, prev, prev_buf;
	gboolean have_prev, have_prev_buf;
	int offset, i;

	offset = -1;
	/* Last sample of the previous buffer, if any. */
	have_prev_buf = stl->count > 0;
	prev_buf = load_sample(stl->prev_sample, unitsize);
	have_prev = have_prev_buf;
	prev = prev_buf;

	for (i = 0; i < len; i += unitsize) {
		cur = load_sample(buf + i, unitsize);
		if (stage_masks_match(&stl->stage_masks[stl->cur_stage],
				cur, prev, have_prev)) {
			if (stl->cur_stage + 1 < stl->num_stages) {
				/* Advance to next stage. */
				stl->cur_stage++;
			} else {
				/* Matched on last stage, send pre-trigger data. */
				pre_trigger_append(stl, buf, i);
				pre_trigger_send(stl, pre_trigger_samples);

				/* Fire trigger. */
				offset = i / unitsize;

				std_session_send_df_trigger(stl->sdi);
				memcpy(stl->prev_sample, buf + i, unitsize);
				stl->count++;
				return offset;
			}
		} else if (stl->cur_stage > 0) {
			/*
			 * Go back to stage 0 at the sample after the one that
			 * matched stage 0, see soft_trigger_logic_check().
			 */
			i -= stl->cur_stage * unitsize;
			if (i < -unitsize)
				i = -unitsize; /* Went back past this buffer. */
			stl->cur_stage = 0;
			if (i < 0) {
				prev = prev_buf;
				have_prev = have_prev_buf;
				continue;
			}
			cur = load_sample(buf + i, unitsize);
		}
		prev = cur;
		have_prev = TRUE;
	}

	if (len >= unitsize) {
		memcpy(stl->prev_sample, buf + len - unitsize, unitsize);
		stl->count++;
	}
	pre_trigger_append(stl, buf, len);

	return offset;
}

static int soft_trigger_logic_check_armed(struct soft_trigger_logic *stl,
		uint8_t *buf, int len, int *pre_trigger_samples);

/* Returns the offset (in samples) within buf of where the trigger
 * occurred, or -1 if not triggered. */
SR_PRIV int soft_trigger_logic_check(struct soft_trigger_logic *stl,
		uint8_t *buf, int len, int *pre_trigger_samples)
{
	uint64_t avail;
	int fill, offset;

	if (!stl->samples_until_armed)
		return soft_trigger_logic_check_armed(stl, buf, len,
			pre_trigger_samples);

	/* Collect samples until the pre-trigger window is full. */
	avail = len / stl->unitsize;
	fill = (avail <= stl->samples_until_armed) ? len :
		(int)(stl->samples_until_armed * stl->unitsize);
	pre_trigger_append(stl, buf, fill);
	stl->samples_until_armed -= fill / stl->unitsize;
	if (fill >= stl->unitsize) {
		/* The last collected sample is the reference for edges. */
		memcpy(stl->prev_sample, buf + fill - stl->unitsize,
			stl->unitsize);
		stl->count = MAX(stl->count, 1);
	}
	if (fill >= len)
		return -1;

	offset = soft_trigger_logic_check_armed(stl, buf + fill, len - fill,
		pre_trigger_samples);

	return (offset >= 0) ? offset + fill / stl->unitsize : offset;
}

static int soft_trigger_logic_check_armed(struct soft_trigger_logic *stl,
		uint8_t *buf, int len, int *pre_trigger_samples)
{
	struct sr_trigger_stage *stage;
	struct sr_trigger_match *match;
	GSList *l, *l_stage;
	int offset;
	int i;
	gboolean match_found;

	if (stl->stage_masks)
		return soft_trigger_logic_check_masks(stl, buf, len,
			pre_trigger_samples);

	offset = -1;
	for (i = 0; i < len; i += stl->unitsize) {
		l_stage = g_slist_nth(stl->trigger->stages, stl->cur_stage);
		stage = l_stage->data;
		if (!stage->matches)
			/* No matches supplied, client error. */
			return SR_ERR_ARG;

		match_found = TRUE;
		for (l = stage->matches; l; l = l->next) {
			match = l->data;
			if (!match->channel->enabled)
				/* Ignore disabled channels with a trigger. */
				continue;
			if (!logic_check_match(stl, buf + i, match)) {
				match_found = FALSE;
				break;
			}
		}
		memcpy(stl->prev_sample, buf + i, stl->unitsize);
		if (match_found) {
			/* Matched on the current stage. */
			if (l_stage->next) {
				/* Advance to next stage. */
				stl->cur_stage++;
			} else {
				/* Matched on last stage, send pre-trigger data. */
				pre_trigger_append(stl, buf, i);
				pre_trigger_send(stl, pre_trigger_samples);

				/* Fire trigger. */
				offset = i / stl->unitsize;

				std_session_send_df_trigger(stl->sdi);
				break;
			}
		} else if (stl->cur_stage > 0) {
			/*
			 * We had a match at an earlier stage, but failed on the
			 * current stage. However, we may have a match on this
			 * stage in the next bit -- trigger on 0001 will fail on
			 * seeing 00001, so we need to go back to stage 0 -- but
			 * at the next sample from the one that matched originally,
			 * which the counter increment at the end of the loop
			 * takes care of.
			 */
			i -= stl->cur_stage * stl->unitsize;
			if (i < -stl->unitsize)
				i = -stl->unitsize; /* Oops, went back past this buffer. */
			/* Reset trigger stage. */
			stl->cur_stage = 0;
		}
	}

	if (offset == -1)
		pre_trigger_append(stl, buf, len);

	return offset;
}
