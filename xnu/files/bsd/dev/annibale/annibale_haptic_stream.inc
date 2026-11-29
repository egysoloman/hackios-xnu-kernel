/*
 * annibale_haptic_stream.inc -- what iOS plays on its actuator, turned into what the haptics FIFO
 * plays. Arithmetic and a queue only: no register is touched here (annibale_haptic.c moves the
 * queue into the FIFO), so the host tests compile this file as it is.
 *
 * iOS plays its haptics as the drive waveform of its Taptic Engine: the 'vzzz' device's
 * actuator_general chain renders CoreHaptics' events into samples that go to the actuator's
 * amplifier as they are. The vendor does the same with this motor for its streamed effects: the
 * Android HAL's effect streams are PCM (one ~170 Hz sine cycle at 8 kHz for a click,
 * vendor/qcom/opensource/vibrator effect/effect.cpp), uploaded as a custom FF_PERIODIC effect that
 * qcom-hv-haptics.c plays from the FIFO at the stream's rate with VMAX = custom_vmax_mv times the
 * strength (haptics_load_custom_effect). So the samples become the FIFO's: 48 kHz mono 16-bit from
 * the HAL plug-in, averaged over six into 8 kHz (the vendor HAL's F_8KHZ), two's complement 8-bit
 * where 127 is the FIFO's VMAX.
 *
 * iOS's waveforms are made for Apple's actuator, so what reaches this one is shaped and bounded the
 * way the vendor plays its own effects on it. For the first TRANSIENT_US of a burst -- six motor
 * periods, the longest effect_N of the device tree, played at wf-vmax-mv -- a burst's strength
 * follows strength_curve (iOS's intensities put at the Android HAL's STRONG/MEDIUM/LIGHT ratios),
 * up to the FIFO's VMAX; after it the gain falls back to the waveform's own and the drive is held
 * to vmax-mv, DIRECT_PLAY's level for Android's constant vibration. The gain comes from the
 * input's envelope STREAM_LOOKAHEAD_US ahead and falls slowly, so it stays the same across a tap
 * and the sine keeps its shape; a hard bound at the ceiling is the last step.
 */

#define STREAM_DECIMATE         (ANNIBALE_AUDIO_RATE / STREAM_RATE_HZ)
_Static_assert(ANNIBALE_AUDIO_RATE % STREAM_RATE_HZ == 0, "the plug-in's rate is a multiple of the FIFO's");
#define STREAM_SAMPLES(us)      ((uint32_t)((uint64_t)(us) * STREAM_RATE_HZ / 1000000))
#define STREAM_FULL_Q8          (127 << 8)              /* the FIFO's full scale, in 1/256 of a FIFO step */
#define STREAM_UNITY            32768u                  /* a gain of 1, Q15 */
#define STREAM_AHEAD            STREAM_SAMPLES(STREAM_LOOKAHEAD_US)
#define STREAM_ENV_SHIFT        9                       /* the envelope falls by 1/512 a sample: 64 ms */
#define STREAM_SLEW_SHIFT       3                       /* the gain moves 1/8 of the way to its target a sample */
#define STREAM_UNBOOST_SHIFT    6                       /* after the window the curve's boost fades by 1/64 a sample */

struct haptic_stream {
	int8_t          ring[STREAM_RING];
	uint32_t        head, tail;                     /* samples queued and taken, counting on (unsigned wrap) */
	int32_t         sum;                            /* the 48 kHz samples summed toward the next 8 kHz one */
	uint32_t        summed;
	bool            burst;                          /* samples are queued (silence before a burst is not) */
	uint32_t        quiet;                          /* samples of silence in a row, as they come */
	struct {
		int32_t y_q8;                           /* in 1/256 of a FIFO step, before any gain */
		bool    silent;
	} ahead[STREAM_AHEAD + 1];                      /* come, not yet shaped: the oldest is shaped with the rest in view */
	uint32_t        ahead_first, ahead_n;
	uint32_t        age;                            /* samples shaped since the burst began */
	uint32_t        hold_q8;                        /* what the drive may keep after the transient window */
	uint32_t        env_q8;                         /* the input's envelope: the peak ahead, falling slowly */
	uint32_t        boost, gain;                    /* the curve's gain and the one applied, Q15 */
	int8_t          sign;                           /* the last voiced sample's sign: crossings of voiced samples, for the frequency */
	struct haptic_told {                            /* since annibale_haptic.c last took them */
		uint32_t peak_in;                       /* of 32768 */
		uint32_t peak_out;                      /* of 127 */
		uint32_t voiced, crossings, limited, dropped, bursts;
	} told;
};

static void
stream_init(struct haptic_stream *s, uint32_t full_scale_mv)
{
	memset(s, 0, sizeof(*s));
	s->hold_q8 = (127u * VMAX_MV / full_scale_mv) << 8;     /* whole steps: rounding stays under vmax-mv */
}

/* everything queued and half summed thrown away (the ceiling kept), as after a cut */
static void
stream_flush(struct haptic_stream *s)
{
	s->tail = s->head;
	s->sum = 0;
	s->summed = 0;
	s->burst = false;
	s->ahead_n = 0;
}

static uint32_t
stream_queued(const struct haptic_stream *s)
{
	return s->head - s->tail;
}

static uint32_t
stream_take(struct haptic_stream *s, int8_t *out, uint32_t most)
{
	uint32_t n = stream_queued(s);

	n = n < most ? n : most;
	for (uint32_t i = 0; i < n; i++) {
		out[i] = s->ring[(s->tail + i) % STREAM_RING];
	}
	s->tail += n;
	return n;
}

/* strength_curve's gain for an envelope, Q15: out/in of full scale */
static uint32_t
stream_curve_gain(uint32_t env_q8)
{
	uint32_t u = (uint32_t)((uint64_t)env_q8 * 65536 / STREAM_FULL_Q8), k = u >> 11, frac = u & 2047, curve;

	if (env_q8 == 0) {
		return STREAM_UNITY;
	}
	curve = k >= 32 ? strength_curve[32] :
	    strength_curve[k] + (uint32_t)(((uint64_t)(strength_curve[k + 1] - strength_curve[k]) * frac) >> 11);
	return (uint32_t)((uint64_t)curve * STREAM_FULL_Q8 / 65535 * STREAM_UNITY / env_q8);
}

/* The oldest sample come, shaped with the STREAM_AHEAD after it in view, bounded and queued. */
static void
stream_shape(struct haptic_stream *s)
{
	uint32_t at = s->ahead_first, peak = 0, ceiling, target;
	int32_t y_q8 = s->ahead[at].y_q8, out;
	bool silent = s->ahead[at].silent;

	for (uint32_t i = 0; i < s->ahead_n; i++) {
		int32_t y = s->ahead[(at + i) % (STREAM_AHEAD + 1)].y_q8;
		uint32_t magnitude = (uint32_t)(y < 0 ? -y : y);

		peak = magnitude > peak ? magnitude : peak;
	}
	s->env_q8 = peak > s->env_q8 - (s->env_q8 >> STREAM_ENV_SHIFT) ? peak : s->env_q8 - (s->env_q8 >> STREAM_ENV_SHIFT);
	if (s->age < STREAM_SAMPLES(TRANSIENT_US)) {
		ceiling = (uint32_t)STREAM_FULL_Q8;
		s->boost = stream_curve_gain(s->env_q8);
	} else {
		ceiling = s->hold_q8;
		s->boost = s->boost > STREAM_UNITY ? s->boost - ((s->boost - STREAM_UNITY) >> STREAM_UNBOOST_SHIFT) : STREAM_UNITY;
	}
	target = s->boost;
	if ((uint64_t)s->env_q8 * target > (uint64_t)ceiling * STREAM_UNITY) {
		target = (uint32_t)((uint64_t)ceiling * STREAM_UNITY / s->env_q8);
		s->told.limited += silent ? 0 : 1;
	}
	s->gain = s->age == 0 ? target : (uint32_t)((int32_t)s->gain + (((int32_t)target - (int32_t)s->gain) >> STREAM_SLEW_SHIFT));
	out = (int32_t)(((int64_t)y_q8 * s->gain) / STREAM_UNITY);
	out = out > (int32_t)ceiling ? (int32_t)ceiling : out < -(int32_t)ceiling ? -(int32_t)ceiling : out;
	out = (out + (out < 0 ? -128 : 128)) / 256;
	if (!silent) {
		int8_t sign = out < 0 ? -1 : out > 0 ? 1 : 0;

		if (sign != 0 && s->sign != 0 && sign != s->sign) {
			s->told.crossings++;
		}
		s->sign = sign != 0 ? sign : s->sign;
		s->told.voiced++;
	}
	if ((uint32_t)(out < 0 ? -out : out) > s->told.peak_out) {
		s->told.peak_out = (uint32_t)(out < 0 ? -out : out);
	}
	if (stream_queued(s) < STREAM_RING) {
		s->ring[s->head % STREAM_RING] = (int8_t)out;
		s->head++;
	} else {
		s->told.dropped++;
	}
	s->ahead_first = (at + 1) % (STREAM_AHEAD + 1);
	s->ahead_n--;
	s->age++;
}

/* A burst over: what is still ahead shaped and queued (its silence, or iOS stopped writing). */
static void
stream_end(struct haptic_stream *s)
{
	while (s->ahead_n > 0) {
		stream_shape(s);
	}
	s->burst = false;
}

/* One 8 kHz sample, in 1/256 of a FIFO step: into the lookahead if in a burst. */
static void
stream_put(struct haptic_stream *s, int32_t y_q8, bool silent)
{
	if (!s->burst) {
		if (silent) {
			return;
		}
		s->burst = true;
		s->quiet = 0;
		s->age = 0;
		s->env_q8 = 0;
		s->boost = s->gain = STREAM_UNITY;
		s->told.bursts++;
	}
	s->ahead[(s->ahead_first + s->ahead_n) % (STREAM_AHEAD + 1)].y_q8 = y_q8;
	s->ahead[(s->ahead_first + s->ahead_n) % (STREAM_AHEAD + 1)].silent = silent;
	s->ahead_n++;
	if (s->ahead_n > STREAM_AHEAD) {
		stream_shape(s);
	}
	s->quiet = silent ? s->quiet + 1 : 0;
	if (s->quiet >= STREAM_SAMPLES(STREAM_GAP_US)) {
		stream_end(s);
	}
}

/* What the plug-in wrote: 48 kHz mono, any number of samples (the average carries over writes). */
static void
stream_push_pcm(struct haptic_stream *s, const int16_t *pcm, uint32_t count)
{
	for (uint32_t i = 0; i < count; i++) {
		int32_t average;
		uint32_t magnitude;

		s->sum += pcm[i];
		if (++s->summed < STREAM_DECIMATE) {
			continue;
		}
		average = s->sum / (int32_t)STREAM_DECIMATE;
		s->sum = 0;
		s->summed = 0;
		magnitude = (uint32_t)(average < 0 ? -average : average);
		if (magnitude > s->told.peak_in) {
			s->told.peak_in = magnitude;
		}
		stream_put(s, (int32_t)((int64_t)average * STREAM_FULL_Q8 / 32767), magnitude <= SILENT_BELOW);
	}
}

/* sin(pi * x / span) for 0 <= x <= span, in 1/65536: Bhaskara I's approximation, within 0.2% */
static uint32_t
stream_half_sine(uint32_t x, uint32_t span)
{
	uint64_t u = (uint64_t)x * (span - x) * 65536 / ((uint64_t)span * span);       /* x(1 - x) of a unit span, Q16 */

	return (uint32_t)(16 * u * 65536 / (5 * 65536 - 4 * u));
}

/*
 * A click for a test from the shell (`echo 7 > /dev/annibale-haptic'): one cycle at the
 * calibrated f0, at strength/9 of the FIFO's full scale before strength_curve, as the vendor HAL's
 * click stream is one cycle of its motor's sine; then the silence that ends the burst.
 */
static void
stream_push_click(struct haptic_stream *s, uint32_t strength)
{
	uint32_t cycle = (STREAM_RATE_HZ * 10 + VIB_CAL_F0_DECIDHZ / 2) / VIB_CAL_F0_DECIDHZ, half = cycle / 2;

	for (uint32_t n = 0; n < cycle; n++) {
		int64_t peak = (int64_t)STREAM_FULL_Q8 * strength / 9;
		int64_t y = n < half ? peak * stream_half_sine(n, half) / 65536 :
		    -peak * stream_half_sine(n - half, cycle - half) / 65536;

		stream_put(s, (int32_t)y, false);
	}
	for (uint32_t n = 0; s->burst && n < STREAM_SAMPLES(STREAM_GAP_US); n++) {
		stream_put(s, 0, true);
	}
}
