// SPDX-License-Identifier: GPL-2.0
/*
 * Software ISP relay for the XPS 13 7390 2-in-1 front camera.
 *
 * Reads SBGGR10P (packed RAW10 Bayer) 1280x800 frames at 60 fps from the
 * IPU4P capture node and writes 1280x720 YUYV to a v4l2loopback device.
 *
 * Pipeline:
 *  - padded (truncated) captures are dropped
 *  - black level subtraction
 *  - motion-adaptive temporal noise reduction on the Bayer data at 60 fps,
 *    with the noise level measured from the frames themselves
 *  - white balance, defect pixel correction, Malvar-He-Cutler demosaic
 *  - gamma and contrast curve, BT.601 luma, edge-preserving smoothing
 *    (guided filter scaled to the measured noise), cored unsharp mask
 *  - chroma averaged over 2x2 pixels and smoothed over 6x6 (low colour
 *    noise), saturation
 *  - auto exposure (exposure lines with 50/60 Hz anti-flicker, then
 *    analogue gain) and white balance weighted towards bright surfaces
 *
 * The sensor frame is always 896 lines: any longer frame (vertical
 * blanking above 96 lines) makes the IPU4P return a large share of
 * buffers that hold only a few rows followed by 0xff padding. For 30 fps
 * the line length is doubled instead, as the Windows driver does, which
 * doubles the longest exposure. If that mode gives truncated frames the
 * sensor falls back to 60 fps (short lines).
 *
 * The sensor only streams while an application is consuming the loopback
 * device. v4l2loopback (>= 0.13) sends a private "client usage" event when
 * a reader starts or stops streaming; we start the IPU4P capture on 1 and
 * tear it down completely on 0, which powers the sensor off and turns the
 * privacy LED off. One black frame is written at startup so that, with
 * exclusive_caps=1, the device is announced as a capture device (and is
 * listed by browsers) while the sensor is idle.
 *
 * If the loopback module does not support the event, the camera streams
 * continuously.
 *
 * Image settings are read from /etc/xps7390-webcam.conf (or the file named
 * by SOFTISP_CONFIG) each time the camera turns on.
 *
 * Usage: ipu4-softisp <raw-capture-dev> <loopback-dev>
 *        ipu4-softisp <raw-capture-dev> -    (raw YUYV 1280x720 on stdout)
 * Environment:
 *   SOFTISP_CONFIG     settings file path
 *   SOFTISP_ALWAYS_ON  stream continuously, ignore client usage
 *   SOFTISP_DEBUG      print metering, exposure and timing every 30 frames
 *   SOFTISP_NO_AE      disable auto exposure
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <dirent.h>
#include <time.h>

#define IN_W 1280
#define IN_H 800
#define IN_STRIDE 1600		/* 1280 * 10 / 8 */
#define OUT_W 1280
#define OUT_H 720
#define CROP_Y ((IN_H - OUT_H) / 2)	/* even: keeps the Bayer phase */
#define N_BUFS 4
#define BAD_FRAME_LIMIT 12

/* sensor timing: pixel_rate 80 MHz, frame of 896 lines */
#define PIXEL_RATE 80000000.0
#define VBLANK 96		/* see the header comment */
#define HBLANK_60 208		/* 1488-pixel lines: 60 fps */
#define HBLANK_30 1696		/* 2976-pixel lines: 30 fps (Windows mode) */
#define SLOW_PADDED_LIMIT 3	/* truncated frames before giving up on 30 */
#define EXP_MARGIN 8		/* exposure <= frame length - margin */
#define EXP_MIN 4		/* exposure lines */
#define EXP_MAX (IN_H + VBLANK - EXP_MARGIN)
#define GAIN_MIN 256		/* analogue gain 1x */
#define GAIN_HW_MAX 4095	/* 16x; larger values wrap on this sensor */

#define LIN_MAX 16383		/* normalised linear scale after black level */
#define AE_TOL 0.12		/* relative dead zone */
#define AE_LATENCY 4		/* sensor frames before a change is visible */
#define AE_MID_GREY 0.18	/* linear target at brightness = 1 */
#define SETTLE_MAX 20		/* output frames to wait for exposure to settle */
#define WB_R_MIN 1.0		/* plausible white balance gains for this sensor */
#define WB_R_MAX 2.6
#define WB_B_MIN 1.0
#define WB_B_MAX 3.2

#define CONFIG_PATH "/etc/xps7390-webcam.conf"

#define FRAME_TIMEOUT_MS 2000	/* no frame for this long: restart capture */
#define RETRY_MS 1000		/* delay before retrying a failed start */

/* from v4l2loopback.c (not exported in a uapi header) */
#define V4L2_EVENT_PRI_CLIENT_USAGE \
	(V4L2_EVENT_PRIVATE_START + 0x08E00000 + 1)

static int xioctl(int fd, unsigned long req, void *arg)
{
	int r;

	do {
		r = ioctl(fd, req, arg);
	} while (r == -1 && errno == EINTR);
	return r;
}

/* find the sensor subdev that exposes analogue gain */
static int open_sensor_subdev(void)
{
	char path[64];
	int i, fd;

	for (i = 0; i < 32; i++) {
		struct v4l2_queryctrl qc = { .id = V4L2_CID_ANALOGUE_GAIN };

		snprintf(path, sizeof(path), "/dev/v4l-subdev%d", i);
		fd = open(path, O_RDWR);
		if (fd < 0)
			continue;
		if (xioctl(fd, VIDIOC_QUERYCTRL, &qc) == 0)
			return fd;
		close(fd);
	}
	return -1;
}

static int set_ctrl(int fd, unsigned int id, int value)
{
	struct v4l2_control c = { .id = id, .value = value };

	return xioctl(fd, VIDIOC_S_CTRL, &c);
}

struct buf {
	void *start;
	size_t length;
};

/* one streaming session on the IPU4P raw capture node */
struct capture {
	int fd;
	unsigned int nbufs;
	struct buf bufs[N_BUFS];
};

static void capture_stop(struct capture *c)
{
	int t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	unsigned int i;

	if (c->fd < 0)
		return;
	xioctl(c->fd, VIDIOC_STREAMOFF, &t);
	for (i = 0; i < c->nbufs; i++)
		munmap(c->bufs[i].start, c->bufs[i].length);
	c->nbufs = 0;
	close(c->fd);
	c->fd = -1;
}

static int capture_start(struct capture *c, const char *in_name)
{
	struct v4l2_format f = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
	};
	struct v4l2_requestbuffers rb = {
		.count = N_BUFS,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.memory = V4L2_MEMORY_MMAP,
	};
	int t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	unsigned int i;

	c->nbufs = 0;
	c->fd = open(in_name, O_RDWR);
	if (c->fd < 0) {
		/* EIO here means ISYS is waiting for its power cycle */
		perror(in_name);
		return -1;
	}

	f.fmt.pix.width = IN_W;
	f.fmt.pix.height = IN_H;
	f.fmt.pix.pixelformat = v4l2_fourcc('p', 'B', 'A', 'A');
	f.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(c->fd, VIDIOC_S_FMT, &f) < 0) {
		perror("input S_FMT");
		goto fail;
	}

	if (xioctl(c->fd, VIDIOC_REQBUFS, &rb) < 0) {
		perror("REQBUFS");
		goto fail;
	}
	if (rb.count > N_BUFS)
		rb.count = N_BUFS;
	for (i = 0; i < rb.count; i++) {
		struct v4l2_buffer b = {
			.index = i,
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
			.memory = V4L2_MEMORY_MMAP,
		};

		if (xioctl(c->fd, VIDIOC_QUERYBUF, &b) < 0) {
			perror("QUERYBUF");
			goto fail;
		}
		c->bufs[i].length = b.length;
		c->bufs[i].start = mmap(NULL, b.length,
					PROT_READ | PROT_WRITE,
					MAP_SHARED, c->fd, b.m.offset);
		if (c->bufs[i].start == MAP_FAILED) {
			perror("mmap");
			goto fail;
		}
		c->nbufs++;
		if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0) {
			perror("QBUF");
			goto fail;
		}
	}

	if (xioctl(c->fd, VIDIOC_STREAMON, &t) < 0) {
		perror("STREAMON");
		goto fail;
	}
	return 0;

fail:
	capture_stop(c);
	return -1;
}

static uint8_t black[OUT_H][OUT_W * 2];

static int loopback_open(const char *out_name, int *have_events)
{
	struct v4l2_format f = {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
	};
	struct v4l2_event_subscription sub = {
		.type = V4L2_EVENT_PRI_CLIENT_USAGE,
		.flags = V4L2_EVENT_SUB_FL_SEND_INITIAL,
	};
	unsigned int i;
	int fd;

	/* "-": raw YUYV frames on stdout, for testing without v4l2loopback */
	if (!strcmp(out_name, "-")) {
		*have_events = 0;
		return STDOUT_FILENO;
	}

	fd = open(out_name, O_WRONLY);
	if (fd < 0) {
		perror(out_name);
		return -1;
	}

	f.fmt.pix.width = OUT_W;
	f.fmt.pix.height = OUT_H;
	f.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
	f.fmt.pix.field = V4L2_FIELD_NONE;
	f.fmt.pix.bytesperline = OUT_W * 2;
	f.fmt.pix.sizeimage = OUT_W * 2 * OUT_H;
	if (xioctl(fd, VIDIOC_S_FMT, &f) < 0) {
		perror("output S_FMT");
		close(fd);
		return -1;
	}

	*have_events = xioctl(fd, VIDIOC_SUBSCRIBE_EVENT, &sub) == 0;

	/*
	 * Claim the writer side with one black frame. While we hold it,
	 * exclusive_caps announces the device as a capture device and
	 * readers may start streaming, which is what produces the event.
	 */
	for (i = 0; i < sizeof(black); i += 4) {
		uint8_t *p = &black[0][0] + i;

		p[0] = 16; p[1] = 128; p[2] = 16; p[3] = 128;
	}
	if (write(fd, black, sizeof(black)) < 0) {
		perror("loopback write");
		close(fd);
		return -1;
	}
	return fd;
}

/* drain pending client-usage events; returns the latest count or -1 */
static int read_client_usage(int fd)
{
	struct v4l2_event ev;
	int count = -1;

	for (;;) {
		memset(&ev, 0, sizeof(ev));
		if (xioctl(fd, VIDIOC_DQEVENT, &ev) < 0)
			break;
		if (ev.type == V4L2_EVENT_PRI_CLIENT_USAGE) {
			uint32_t c;

			memcpy(&c, ev.u.data, sizeof(c));
			count = c;
		}
		if (!ev.pending)
			break;
	}
	return count;
}

/* user settings, see xps7390-webcam.conf */
struct config {
	double brightness;	/* multiplier on the auto exposure target */
	double fps;		/* output rate: every 60/fps sensor frames */
	double denoise;		/* temporal noise reduction strength, 0..0.95 */
	double sensor_fps;	/* 30 (long exposure) or 60 */
	double spatial_denoise;	/* edge-preserving smoothing, x noise level */
	double max_gain;	/* analogue gain ceiling, 1..16 (x) */
	double gamma;
	double contrast;	/* 0 = plain gamma, 1 = strong S-curve */
	double saturation;
	double sharpness;	/* unsharp mask amount */
	int black_level;	/* sensor black level, 10-bit */
	int flicker;		/* mains frequency for anti-flicker, 0 = off */
};

static void config_defaults(struct config *c)
{
	c->brightness = 1.0;
	c->fps = 30;
	c->denoise = 0.75;
	c->sensor_fps = 30;
	c->spatial_denoise = 3.0;
	c->max_gain = 16;
	c->gamma = 2.2;
	c->contrast = 0.3;
	c->saturation = 1.3;
	c->sharpness = 0.6;
	c->black_level = 64;
	c->flicker = 50;
}

static double clampd(double v, double lo, double hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

static void config_load(struct config *c, const char *path)
{
	char line[256], key[64];
	double v;
	FILE *f;

	config_defaults(c);
	f = fopen(path, "r");
	if (!f) {
		if (errno != ENOENT)
			perror(path);
		return;
	}
	while (fgets(line, sizeof(line), f)) {
		char *p = line + strspn(line, " \t");

		if (*p == '#' || *p == '\n' || *p == '\0')
			continue;
		if (sscanf(p, "%63[a-z_] = %lf", key, &v) != 2) {
			fprintf(stderr, "%s: ignoring line: %s", path, p);
			continue;
		}
		if (!strcmp(key, "brightness"))
			c->brightness = clampd(v, 0.1, 8);
		else if (!strcmp(key, "fps"))
			c->fps = clampd(v, 15, 60);
		else if (!strcmp(key, "sensor_fps"))
			c->sensor_fps = v < 45 ? 30 : 60;
		else if (!strcmp(key, "spatial_denoise"))
			c->spatial_denoise = clampd(v, 0, 6);
		else if (!strcmp(key, "denoise"))
			c->denoise = clampd(v, 0, 0.95);
		else if (!strcmp(key, "max_gain"))
			c->max_gain = clampd(v, 1, 16);
		else if (!strcmp(key, "gamma"))
			c->gamma = clampd(v, 1, 3);
		else if (!strcmp(key, "contrast"))
			c->contrast = clampd(v, 0, 1);
		else if (!strcmp(key, "saturation"))
			c->saturation = clampd(v, 0, 3);
		else if (!strcmp(key, "sharpness"))
			c->sharpness = clampd(v, 0, 3);
		else if (!strcmp(key, "black_level"))
			c->black_level = (int)clampd(v, 0, 256);
		else if (!strcmp(key, "flicker"))
			c->flicker = (v == 50 || v == 60) ? (int)v : 0;
		else
			fprintf(stderr, "%s: unknown setting %s\n", path, key);
	}
	fclose(f);
}

/* image processing state; persists across camera sessions */
struct isp {
	int sd_fd;
	struct config cfg;
	int render_every;	/* sensor frames per output frame */
	int hblank;		/* current sensor line blanking */
	int slow_ok;		/* 30 fps sensor mode: -1 untested, 0 broken */
	unsigned int session_padded;	/* truncated after a good frame */
	unsigned int session_good;
	double line_rate;	/* sensor lines per second */
	double sensor_fps;
	unsigned int since_render;
	double wb_r, wb_b;
	int gain, expo, gain_max;
	unsigned int since_ae;	/* sensor frames since the last change */
	unsigned int settle;	/* output frames since the session started */
	int settled;		/* exposure reached the target once */
	unsigned long frame;	/* output frames */
	unsigned int bad_frames;
	double metered;		/* exposure metering of the last sensor frame */
	double ysig;		/* luma noise estimate, 8-bit levels */

	/* temporal noise reduction */
	int nr_valid;		/* flt holds a frame of this session */
	double nr_a, nr_b;	/* quad difference variance = a * level + b */
	int nr_amin;		/* strongest blend factor, Q8 */
	uint32_t nr_lo[32], nr_inv[32];	/* per level bin: threshold, slope */

	uint8_t lut_c[LIN_MAX + 1];	/* linear -> full-range component */
};

/*
 * Fixed-point scale of the filtered Bayer frame: (raw - black) * NR_Q.
 * The quad sum of four such values is below 2^16.
 */
#define NR_Q 16
#define NR_BINS 32		/* level bins, by quad mean >> 9 */
#define NR_HIST 256		/* |quad difference| >> 3 buckets */
#define NR_Y0 (CROP_Y - 2)	/* rows needed by the 5x5 demosaic */
#define NR_Y1 (CROP_Y + OUT_H + 2)
#define CORE 3			/* sharpening ignores differences below this */

static uint16_t flt[IN_H][IN_W];	/* temporally filtered Bayer frame */
static uint16_t lin[IN_H][IN_W + 4];	/* WB applied, 2 mirrored columns
					   on each side, 0..LIN_MAX */
static uint8_t ybuf[OUT_H][OUT_W];	/* luma before sharpening */
static int16_t cbuf[2][OUT_H / 2][OUT_W / 2];	/* U, V per 2x2 quad */
static uint32_t nhist[NR_BINS][NR_HIST];

static double tone(const struct config *c, double x)
{
	/* linear toe below this level keeps dark noise from being amplified */
	const double toe = 0.005, inv_g = 1.0 / c->gamma;
	double g;

	x = clampd(x, 0, 1);
	g = x < toe ? x * pow(toe, inv_g) / toe : pow(x, inv_g);
	/* blend towards a smoothstep S-curve for contrast */
	return g + c->contrast * (g * g * (3 - 2 * g) - g);
}

static void build_luts(struct isp *st)
{
	unsigned int v;

	for (v = 0; v <= LIN_MAX; v++)
		st->lut_c[v] = (uint8_t)lround(255 *
					tone(&st->cfg, (double)v / LIN_MAX));
}

/* noise thresholds per level bin from the variance model */
static void nr_thresholds(struct isp *st)
{
	unsigned int i;

	for (i = 0; i < NR_BINS; i++) {
		double level = (i + 0.5) * 512 * 4;	/* quad sum */
		double var = st->nr_a * level + st->nr_b;
		double sd = var > 1 ? sqrt(var) : 1;
		/* blend fully below 2 sigma, not at all above 4.5 sigma */
		uint32_t lo = (uint32_t)(2.0 * sd);
		uint32_t hi = (uint32_t)(4.5 * sd) + 1;

		st->nr_lo[i] = lo;
		st->nr_inv[i] = (uint32_t)((256 - st->nr_amin) * 65536.0 /
					   (hi - lo));
	}
}

/*
 * Configure the sensor and the pipeline from the settings. Called while
 * the sensor is idle; control values apply at the next stream start.
 */
static int hblank_writable(int fd)
{
	struct v4l2_queryctrl qc = { .id = V4L2_CID_HBLANK };

	return fd >= 0 && xioctl(fd, VIDIOC_QUERYCTRL, &qc) == 0 &&
	       !(qc.flags & V4L2_CTRL_FLAG_READ_ONLY) &&
	       qc.maximum >= HBLANK_30;
}

static void isp_session_setup(struct isp *st)
{
	/*
	 * 30 fps by doubling the line length, as the Windows driver does:
	 * the same exposure in lines then collects twice the light. Needs a
	 * sensor driver with a writable HBLANK control.
	 */
	st->hblank = HBLANK_60;
	if (st->cfg.sensor_fps < 45 && st->slow_ok != 0 &&
	    hblank_writable(st->sd_fd))
		st->hblank = HBLANK_30;
	st->line_rate = PIXEL_RATE / (IN_W + st->hblank);
	st->sensor_fps = st->line_rate / (IN_H + VBLANK);
	st->session_padded = 0;
	st->session_good = 0;

	st->render_every = (int)lround(st->sensor_fps / st->cfg.fps);
	if (st->render_every < 1)
		st->render_every = 1;
	if (st->render_every > 4)
		st->render_every = 4;
	st->gain_max = (int)(st->cfg.max_gain * GAIN_MIN);
	if (st->gain_max > GAIN_HW_MAX)
		st->gain_max = GAIN_HW_MAX;
	if (st->expo > EXP_MAX)
		st->expo = EXP_MAX;
	if (st->expo < EXP_MIN)
		st->expo = EXP_MIN;
	if (st->gain > st->gain_max)
		st->gain = st->gain_max;
	if (st->gain < GAIN_MIN)
		st->gain = GAIN_MIN;
	st->since_render = 0;
	st->since_ae = 0;
	st->settle = 0;
	st->settled = 0;
	st->bad_frames = 0;
	st->nr_valid = 0;
	st->nr_amin = (int)lround(256 * (1.0 - st->cfg.denoise));
	if (st->nr_amin < 12)
		st->nr_amin = 12;
	nr_thresholds(st);
	build_luts(st);

	if (st->sd_fd < 0)
		return;
	/* frame length first: it sets the exposure range */
	if (hblank_writable(st->sd_fd) &&
	    set_ctrl(st->sd_fd, V4L2_CID_HBLANK, st->hblank) < 0)
		perror("set hblank");
	if (set_ctrl(st->sd_fd, V4L2_CID_VBLANK, VBLANK) < 0)
		perror("set vblank");
	set_ctrl(st->sd_fd, V4L2_CID_EXPOSURE, st->expo);
	set_ctrl(st->sd_fd, V4L2_CID_ANALOGUE_GAIN, st->gain);
}

/* returns 1 when the metered level is within tolerance of the target */
static int auto_exposure(struct isp *st, double metered)
{
	double target = AE_MID_GREY * st->cfg.brightness * LIN_MAX;
	double err = metered > 0.5 ? target / metered : 4.0;
	double step, want, period;
	int ne, ng;

	if (err < 1.0 + AE_TOL && err > 1.0 - AE_TOL)
		return 1;
	if (st->sd_fd < 0 || getenv("SOFTISP_NO_AE"))
		return 0;
	/* wait until the previous change shows in the frames */
	if (st->since_ae < AE_LATENCY)
		return 0;

	step = clampd(pow(err, 0.7), 0.25, 4.0);
	want = (double)st->expo * st->gain * step;

	/* longest exposure first (least noise), then gain */
	ne = (int)(want / GAIN_MIN);
	if (ne > EXP_MAX)
		ne = EXP_MAX;
	/* under mains lighting use whole flicker periods to avoid banding */
	period = st->cfg.flicker ? st->line_rate / (2.0 * st->cfg.flicker) : 0;
	if (period > 0 && ne >= period)
		ne = (int)(floor(ne / period) * period);
	if (ne < EXP_MIN)
		ne = EXP_MIN;
	ng = (int)lround(want / ne);
	if (ng < GAIN_MIN)
		ng = GAIN_MIN;
	if (ng > st->gain_max)
		ng = st->gain_max;

	/*
	 * Change one control per update. The driver wraps each control in
	 * its own sensor group hold, and a second group written before the
	 * next frame boundary replaces the first: changing exposure and
	 * gain together silently drops the exposure change. When both must
	 * move, apply the darkening change first so the intermediate frames
	 * are never too bright.
	 */
	if (ne != st->expo && ng != st->gain) {
		if (ng < st->gain)
			ne = st->expo;
		else
			ng = st->gain;
	}

	if (ne != st->expo) {
		st->expo = ne;
		if (set_ctrl(st->sd_fd, V4L2_CID_EXPOSURE, ne) < 0)
			fprintf(stderr, "set exposure %d: %s\n", ne,
				strerror(errno));
		st->since_ae = 0;
	}
	if (ng != st->gain) {
		st->gain = ng;
		if (set_ctrl(st->sd_fd, V4L2_CID_ANALOGUE_GAIN, ng) < 0)
			fprintf(stderr, "set gain %d: %s\n", ng,
				strerror(errno));
		st->since_ae = 0;
	}
	return 0;
}

/*
 * A failed capture holds a few valid rows followed by 0xff padding.
 * Check the bottom rows: real images do not end in rows of exact 1023.
 */
static int frame_is_padded(const uint8_t *raw)
{
	const uint8_t *p = raw + (size_t)(IN_H - 16) * IN_STRIDE;
	unsigned int ff = 0, n = 0;
	size_t off;

	for (off = 0; off < (size_t)16 * IN_STRIDE; off += 7) {
		ff += p[off] == 0xff;
		n++;
	}
	return ff * 100 > n * 98;
}

/* unpack one RAW10 row, subtract black level, scale by NR_Q */
static void unpack_row(const uint8_t *l, int bl, int *o)
{
	unsigned int x;

	for (x = 0; x < IN_W; x += 4, l += 5) {
		int v0 = ((l[0] << 2) | (l[4] & 3)) - bl;
		int v1 = ((l[1] << 2) | ((l[4] >> 2) & 3)) - bl;
		int v2 = ((l[2] << 2) | ((l[4] >> 4) & 3)) - bl;
		int v3 = ((l[3] << 2) | ((l[4] >> 6) & 3)) - bl;

		o[x + 0] = (v0 > 0 ? v0 : 0) * NR_Q;
		o[x + 1] = (v1 > 0 ? v1 : 0) * NR_Q;
		o[x + 2] = (v2 > 0 ? v2 : 0) * NR_Q;
		o[x + 3] = (v3 > 0 ? v3 : 0) * NR_Q;
	}
}

/*
 * Fit the quad difference variance against level from the per-bin
 * histograms (median absolute difference), and smooth it over time.
 */
static void nr_update_model(struct isp *st)
{
	double sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, a, b;
	unsigned int i, j;

	for (i = 0; i < NR_BINS; i++) {
		uint32_t total = 0, half, run = 0;
		double sd, x, w;

		for (j = 0; j < NR_HIST; j++)
			total += nhist[i][j];
		if (total < 200)
			continue;
		half = total / 2;
		for (j = 0; j < NR_HIST; j++) {
			run += nhist[i][j];
			if (run >= half)
				break;
		}
		sd = 1.4826 * (j + 0.5) * 8;	/* MAD -> sigma */
		x = (i + 0.5) * 512 * 4;
		w = total;
		sw += w;
		sx += w * x;
		sy += w * sd * sd;
		sxx += w * x * x;
		sxy += w * x * sd * sd;
	}
	if (sw == 0)
		return;
	if (sw * sxx - sx * sx > 1e-9 * sw * sxx) {
		a = (sw * sxy - sx * sy) / (sw * sxx - sx * sx);
		b = (sy - a * sx) / sw;
	} else {
		a = 0;
		b = sy / sw;
	}
	if (a < 0) {
		a = 0;
		b = sy / sw;
	}
	if (b < 0)
		b = 0;
	st->nr_a += 0.3 * (a - st->nr_a);
	st->nr_b += 0.3 * (b - st->nr_b);
	nr_thresholds(st);
}

/*
 * Temporal noise reduction on the Bayer frame, plus exposure and white
 * balance statistics from the new (unfiltered) data.
 *
 * Each 2x2 quad compares the new frame with the filtered one. Where the
 * difference is within the measured noise, the new frame is blended in
 * with a small weight (long averaging); where it is clearly larger
 * (motion, light change), the new frame replaces the old one.
 */
static void nr_feed(struct isp *st, const uint8_t *raw)
{
	static int ne[IN_W], no[IN_W];
	const int bl = st->cfg.black_level;
	const int clip = (1000 - bl) * NR_Q;
	const int amin = st->nr_amin;
	const int valid = st->nr_valid;
	double sr = 0, sg = 0, sb = 0, ae = 0, aew = 0;
	double br[64] = { 0 }, bg[64] = { 0 }, bb[64] = { 0 };
	unsigned int cnt[64] = { 0 }, total = 0;
	const double range = (1023.0 - bl) * NR_Q;
	unsigned int qx, qy;

	if (valid)
		memset(nhist, 0, sizeof(nhist));

	for (qy = NR_Y0 / 2; qy < NR_Y1 / 2; qy++) {
		uint16_t *fe = flt[2 * qy], *fo = flt[2 * qy + 1];
		const int stats = !(qy & 1) && qy >= CROP_Y / 2 &&
				  qy < (CROP_Y + OUT_H) / 2;
		const int cy = qy >= (CROP_Y + OUT_H / 4) / 2 &&
			       qy < (CROP_Y + 3 * OUT_H / 4) / 2;

		unpack_row(raw + (size_t)(2 * qy) * IN_STRIDE, bl, ne);
		unpack_row(raw + (size_t)(2 * qy + 1) * IN_STRIDE, bl, no);

		for (qx = 0; qx < IN_W / 2; qx++) {
			const unsigned int x = 2 * qx;
			/* SBGGR: even row B Gb, odd row Gr R */
			int n0 = ne[x], n1 = ne[x + 1], n2 = no[x], n3 = no[x + 1];

			if (stats && !(qx & 1)) {
				double r = n3, g = (n1 + n2) / 2.0, b = n0;
				double w = (cy && qx >= IN_W / 8 &&
					    qx < 3 * IN_W / 8) ? 4.0 : 1.0;

				ae += w * (0.30 * r * st->wb_r + 0.55 * g +
					   0.15 * b * st->wb_b);
				aew += w;
				if (n0 < clip && n1 < clip && n2 < clip &&
				    n3 < clip) {
					int bin = (int)((r + 2 * g + b) / 4 *
							64 / range);

					if (bin > 63)
						bin = 63;
					sr += r;
					sg += g;
					sb += b;
					br[bin] += r;
					bg[bin] += g;
					bb[bin] += b;
					cnt[bin]++;
					total++;
				}
			}

			if (!valid) {
				fe[x] = n0;
				fe[x + 1] = n1;
				fo[x] = n2;
				fo[x + 1] = n3;
				continue;
			}

			{
				int f0 = fe[x], f1 = fe[x + 1];
				int f2 = fo[x], f3 = fo[x + 1];
				int fs = f0 + f1 + f2 + f3;
				int d = n0 + n1 + n2 + n3 - fs;
				uint32_t ad = d < 0 ? -d : d;
				unsigned int bin = fs >> 11;
				uint32_t lo, a;

				if (bin >= NR_BINS)
					bin = NR_BINS - 1;
				nhist[bin][ad >> 3 < NR_HIST ? ad >> 3 :
					   NR_HIST - 1]++;
				lo = st->nr_lo[bin];
				if (ad <= lo)
					a = amin;
				else {
					a = amin + (((ad - lo) * (uint64_t)
						     st->nr_inv[bin]) >> 16);
					if (a > 256)
						a = 256;
				}
				fe[x] = f0 + (((n0 - f0) * (int)a) >> 8);
				fe[x + 1] = f1 + (((n1 - f1) * (int)a) >> 8);
				fo[x] = f2 + (((n2 - f2) * (int)a) >> 8);
				fo[x + 1] = f3 + (((n3 - f3) * (int)a) >> 8);
			}
		}
	}

	if (valid)
		nr_update_model(st);
	st->nr_valid = 1;

	/*
	 * White balance: average of plain gray-world and gray-world over
	 * the brightest 30% of unclipped pixels (walls, paper), smoothed and
	 * limited to gains that real light sources need on this sensor.
	 */
	if (sr > 1000 && sg > 1000 && sb > 1000) {
		double hr = 0, hg = 0, hb = 0, tr, tb;
		unsigned int got = 0, take = total * 3 / 10, i;

		for (i = 64; i-- > 0 && got < take;) {
			hr += br[i];
			hg += bg[i];
			hb += bb[i];
			got += cnt[i];
		}
		tr = sg / sr;
		tb = sg / sb;
		if (hr > 100 && hb > 100) {
			tr = 0.5 * tr + 0.5 * hg / hr;
			tb = 0.5 * tb + 0.5 * hg / hb;
		}
		tr = clampd(tr, WB_R_MIN, WB_R_MAX);
		tb = clampd(tb, WB_B_MIN, WB_B_MAX);
		st->wb_r += 0.04 * (tr - st->wb_r);
		st->wb_b += 0.04 * (tb - st->wb_b);
	}

	/* metered level on the normalised linear scale */
	st->metered = aew > 0 ? ae / aew * LIN_MAX / range : 0;
}

/*
 * White balance into lin[] for rows y0..y1 inclusive, with two mirrored
 * columns on each side (same colour phase) for the demosaic.
 */
static void linearise(struct isp *st, unsigned int y0, unsigned int y1)
{
	const double range = (1023.0 - st->cfg.black_level) * NR_Q;
	/* Q16 multipliers; product stays below 2^32 for gains <= 3.9 */
	const uint32_t kg = (uint32_t)(LIN_MAX * 65536.0 / range);
	const uint32_t kr = (uint32_t)(st->wb_r * LIN_MAX * 65536.0 / range);
	const uint32_t kb = (uint32_t)(st->wb_b * LIN_MAX * 65536.0 / range);
	unsigned int x, y;

	for (y = y0; y <= y1; y++) {
		const uint16_t *a = flt[y];
		uint16_t *o = lin[y] + 2;
		/* even rows: B Gb; odd rows: Gr R */
		const uint32_t k0 = (y & 1) ? kg : kb;
		const uint32_t k1 = (y & 1) ? kr : kg;

		for (x = 0; x < IN_W; x += 2) {
			uint32_t l0 = (a[x] * k0) >> 16;
			uint32_t l1 = (a[x + 1] * k1) >> 16;

			o[x] = l0 > LIN_MAX ? LIN_MAX : l0;
			o[x + 1] = l1 > LIN_MAX ? LIN_MAX : l1;
		}
		o[-1] = o[1];
		o[-2] = o[2];
		o[IN_W] = o[IN_W - 2];
		o[IN_W + 1] = o[IN_W - 3];
	}
}

static inline int clip_lin(int v)
{
	return v < 0 ? 0 : v > LIN_MAX ? LIN_MAX : v;
}

/*
 * Defect (hot or dead) pixel correction on lin[] rows y0..y1: a pixel
 * far outside the range of its four same-colour neighbours is replaced
 * by their mean. Stuck pixels survive temporal filtering, so this runs
 * after it. The lens spreads real points of light over several pixels,
 * so a lone pixel 1.6x above all four same-colour neighbours (two pixels
 * away) is a defect.
 */
static void correct_defects(unsigned int y0, unsigned int y1)
{
	unsigned int y;
	int x;

	for (y = y0; y <= y1; y++) {
		uint16_t *c = lin[y] + 2;
		const uint16_t *u = lin[y - 2] + 2, *d = lin[y + 2] + 2;

		for (x = 0; x < IN_W; x++) {
			int a = c[x - 2], b = c[x + 2], e = u[x], f = d[x];
			int hi = a > b ? a : b, lo = a < b ? a : b, v = c[x];

			hi = hi > e ? hi : e;
			hi = hi > f ? hi : f;
			lo = lo < e ? lo : e;
			lo = lo < f ? lo : f;
			/* x1.6 plus an offset, in integer arithmetic */
			if (5 * v > 8 * hi + 1500 || 8 * v + 1500 < 5 * lo)
				c[x] = (uint16_t)((a + b + e + f + 2) >> 2);
		}
	}
}

/*
 * Malvar-He-Cutler demosaic of one output row, gamma, luma into ybuf and
 * chroma sums per quad column into qs (R', G', B').
 */
static void demosaic_row(struct isp *st, unsigned int y, uint8_t *yo,
			 int (*qs)[3])
{
	const uint16_t *p0 = lin[y - 2] + 2, *p1 = lin[y - 1] + 2;
	const uint16_t *p2 = lin[y] + 2, *p3 = lin[y + 1] + 2;
	const uint16_t *p4 = lin[y + 2] + 2;
	const uint8_t *lut = st->lut_c;
	int x;	/* signed: x - 2 reaches the mirrored columns */

	for (x = 0; x < IN_W; x += 2) {
		int c, ax, dg, R[2], G[2], B[2], i;

		/* even column: B (even row) or Gr (odd row) */
		c = p2[x];
		ax = p0[x] + p4[x] + p2[x - 2] + p2[x + 2];
		dg = p1[x - 1] + p1[x + 1] + p3[x - 1] + p3[x + 1];
		if (!(y & 1)) {
			B[0] = c;
			G[0] = (4 * c + 2 * (p1[x] + p3[x] + p2[x - 1] +
					     p2[x + 1]) - ax) >> 3;
			R[0] = (12 * c + 4 * dg - 3 * ax) >> 4;
		} else {
			G[0] = c;
			R[0] = (10 * c + 8 * (p2[x - 1] + p2[x + 1]) - 2 * dg -
				2 * (p2[x - 2] + p2[x + 2]) + p0[x] + p4[x]) >> 4;
			B[0] = (10 * c + 8 * (p1[x] + p3[x]) - 2 * dg -
				2 * (p0[x] + p4[x]) + p2[x - 2] + p2[x + 2]) >> 4;
		}

		/* odd column: Gb (even row) or R (odd row) */
		c = p2[x + 1];
		ax = p0[x + 1] + p4[x + 1] + p2[x - 1] + p2[x + 3];
		dg = p1[x] + p1[x + 2] + p3[x] + p3[x + 2];
		if (!(y & 1)) {
			G[1] = c;
			B[1] = (10 * c + 8 * (p2[x] + p2[x + 2]) - 2 * dg -
				2 * (p2[x - 1] + p2[x + 3]) + p0[x + 1] +
				p4[x + 1]) >> 4;
			R[1] = (10 * c + 8 * (p1[x + 1] + p3[x + 1]) - 2 * dg -
				2 * (p0[x + 1] + p4[x + 1]) + p2[x - 1] +
				p2[x + 3]) >> 4;
		} else {
			R[1] = c;
			G[1] = (4 * c + 2 * (p1[x + 1] + p3[x + 1] + p2[x] +
					     p2[x + 2]) - ax) >> 3;
			B[1] = (12 * c + 4 * dg - 3 * ax) >> 4;
		}

		for (i = 0; i < 2; i++) {
			int r = lut[clip_lin(R[i])];
			int g = lut[clip_lin(G[i])];
			int b = lut[clip_lin(B[i])];

			/* BT.601 limited-range luma from full-range RGB */
			yo[x + i] = (uint8_t)(16 + ((16829 * r + 33039 * g +
						    6416 * b + 32768) >> 16));
			qs[x / 2][0] += r;
			qs[x / 2][1] += g;
			qs[x / 2][2] += b;
		}
	}
}

/*
 * Robust luma noise estimate: the Laplacian [1 -2 1; -2 4 -2; 1 -2 1] has
 * a standard deviation of 6 sigma on white noise; its median absolute
 * value is 0.6745 * 6 sigma. Most pixels are flat, so edges do not move
 * the median much. Every fourth row is enough.
 */
static double luma_noise(void)
{
	static uint32_t hist[1024];
	uint32_t n = 0, run = 0;
	unsigned int x, y, i;

	memset(hist, 0, sizeof(hist));
	for (y = 1; y < OUT_H - 1; y += 4) {
		const uint8_t *a = ybuf[y - 1], *b = ybuf[y], *c = ybuf[y + 1];

		for (x = 1; x < OUT_W - 1; x++) {
			int l = a[x - 1] - 2 * a[x] + a[x + 1] -
				2 * b[x - 1] + 4 * b[x] - 2 * b[x + 1] +
				c[x - 1] - 2 * c[x] + c[x + 1];

			l = l < 0 ? -l : l;
			hist[l < 1023 ? l : 1023]++;
			n++;
		}
	}
	for (i = 0; i < 1024; i++) {
		run += hist[i];
		if (run >= n / 2)
			break;
	}
	return (i + 0.5) / (0.6745 * 6);
}

#define GW (OUT_W / 2)
#define GH (OUT_H / 2)
static float gm[GH][GW], gmm[GH][GW], ga[GH][GW], gb[GH][GW], gt[GH][GW];

/* 3x3 mean with clamped edges */
static void box3(float in[GH][GW], float out[GH][GW])
{
	unsigned int x, y;

	for (y = 0; y < GH; y++) {
		const float *r = in[y];
		float *t = gt[y];

		t[0] = (2 * r[0] + r[1]) / 3;
		for (x = 1; x < GW - 1; x++)
			t[x] = (r[x - 1] + r[x] + r[x + 1]) / 3;
		t[GW - 1] = (r[GW - 2] + 2 * r[GW - 1]) / 3;
	}
	for (y = 0; y < GH; y++) {
		const float *a = gt[y ? y - 1 : 0], *b = gt[y];
		const float *c = gt[y + 1 < GH ? y + 1 : y];
		float *o = out[y];

		for (x = 0; x < GW; x++)
			o[x] = (a[x] + b[x] + c[x]) / 3;
	}
}

/*
 * Edge-preserving luma smoothing: a self-guided filter (He et al.) with
 * its coefficients computed at half resolution over 6x6 pixel windows.
 * Where the local variance is near the noise variance the output moves
 * to the local mean; where it is much larger (edges, texture) the pixel
 * is kept.
 */
static void denoise_luma(struct isp *st)
{
	static int ix0[OUT_W], ix1[OUT_W];
	static float wx[OUT_W];
	double sig = luma_noise();
	float eps;
	unsigned int x, y;

	st->ysig = st->ysig > 0 ? st->ysig + 0.2 * (sig - st->ysig) : sig;
	if (st->cfg.spatial_denoise <= 0)
		return;
	eps = (float)(st->cfg.spatial_denoise * st->ysig);
	eps = eps * eps + 1e-3f;

	/* block means of I and I^2 */
	for (y = 0; y < GH; y++) {
		const uint8_t *a = ybuf[2 * y], *b = ybuf[2 * y + 1];

		for (x = 0; x < GW; x++) {
			float p0 = a[2 * x], p1 = a[2 * x + 1];
			float p2 = b[2 * x], p3 = b[2 * x + 1];

			gm[y][x] = (p0 + p1 + p2 + p3) * 0.25f;
			gmm[y][x] = (p0 * p0 + p1 * p1 + p2 * p2 + p3 * p3) *
				    0.25f;
		}
	}
	box3(gm, ga);	/* mean */
	box3(gmm, gb);	/* mean of squares */
	for (y = 0; y < GH; y++)
		for (x = 0; x < GW; x++) {
			float m = ga[y][x], var = gb[y][x] - m * m;
			float a = var > 0 ? var / (var + eps) : 0;

			gm[y][x] = a;
			gmm[y][x] = m - a * m;
		}
	box3(gm, ga);	/* mean of a */
	box3(gmm, gb);	/* mean of b */

	/* bilinear upsampling: block j is centred on pixel 2j + 0.5 */
	for (x = 0; x < OUT_W; x++) {
		float f = (x - 0.5f) / 2;
		int j = f < 0 ? 0 : (int)f;

		ix0[x] = j;
		ix1[x] = j + 1 < GW ? j + 1 : j;
		wx[x] = f < 0 ? 0 : f - j;
	}
	for (y = 0; y < OUT_H; y++) {
		float f = (y - 0.5f) / 2, wy;
		int j = f < 0 ? 0 : (int)f;
		const float *a0 = ga[j], *a1 = ga[j + 1 < GH ? j + 1 : j];
		const float *b0 = gb[j], *b1 = gb[j + 1 < GH ? j + 1 : j];
		uint8_t *row = ybuf[y];

		wy = f < 0 ? 0 : f - j;
		for (x = 0; x < OUT_W; x++) {
			float w = wx[x];
			int i0 = ix0[x], i1 = ix1[x];
			float a = (a0[i0] + (a0[i1] - a0[i0]) * w) * (1 - wy) +
				  (a1[i0] + (a1[i1] - a1[i0]) * w) * wy;
			float b = (b0[i0] + (b0[i1] - b0[i0]) * w) * (1 - wy) +
				  (b1[i0] + (b1[i1] - b1[i0]) * w) * wy;
			int v = (int)(a * row[x] + b + 0.5f);

			row[x] = v < 16 ? 16 : v > 235 ? 235 : v;
		}
	}
}

/* produce the YUYV output frame from flt[] */
static void render(struct isp *st, uint8_t yuyv[OUT_H][OUT_W * 2])
{
	static int qs[OUT_W / 2][3];
	const int sh = (int)lround(st->cfg.sharpness * 256);
	const double sat = st->cfg.saturation;
	/* BT.601 chroma from the sum of four full-range pixels */
	const int ur = (int)lround(-37.797 / 255 / 4 * sat * 65536);
	const int ug = (int)lround(-74.203 / 255 / 4 * sat * 65536);
	const int ub = (int)lround(112.0 / 255 / 4 * sat * 65536);
	const int vr = (int)lround(112.0 / 255 / 4 * sat * 65536);
	const int vg = (int)lround(-93.786 / 255 / 4 * sat * 65536);
	const int vb = (int)lround(-18.214 / 255 / 4 * sat * 65536);
	unsigned int x, oy, qy;

	linearise(st, NR_Y0, NR_Y1 - 1);
	correct_defects(NR_Y0 + 2, NR_Y1 - 3);

	for (oy = 0; oy < OUT_H; oy += 2) {
		memset(qs, 0, sizeof(qs));
		demosaic_row(st, CROP_Y + oy, ybuf[oy], qs);
		demosaic_row(st, CROP_Y + oy + 1, ybuf[oy + 1], qs);
		for (x = 0; x < OUT_W / 2; x++) {
			cbuf[0][oy / 2][x] = (int16_t)((ur * qs[x][0] +
				ug * qs[x][1] + ub * qs[x][2]) >> 16);
			cbuf[1][oy / 2][x] = (int16_t)((vr * qs[x][0] +
				vg * qs[x][1] + vb * qs[x][2]) >> 16);
		}
	}

	denoise_luma(st);

	/* luma: unsharp mask with coring; border rows and columns copied */
	for (oy = 0; oy < OUT_H; oy++) {
		uint8_t *dst = yuyv[oy];
		const uint8_t *y0 = ybuf[oy];

		if (oy == 0 || oy == OUT_H - 1 || sh == 0) {
			for (x = 0; x < OUT_W; x++)
				dst[2 * x] = y0[x];
			continue;
		}
		{
			const uint8_t *ya = ybuf[oy - 1], *yb = ybuf[oy + 1];

			dst[0] = y0[0];
			dst[2 * (OUT_W - 1)] = y0[OUT_W - 1];
			for (x = 1; x < OUT_W - 1; x++) {
				int sum = ya[x - 1] + ya[x] + ya[x + 1] +
					  y0[x - 1] + y0[x] + y0[x + 1] +
					  yb[x - 1] + yb[x] + yb[x + 1];
				int d = 9 * y0[x] - sum, v;

				/* leave noise-sized differences alone */
				if (d > 9 * CORE)
					d -= 9 * CORE;
				else if (d < -9 * CORE)
					d += 9 * CORE;
				else
					d = 0;
				v = y0[x] + d * sh / 2304;
				dst[2 * x] = v < 16 ? 16 : v > 235 ? 235 : v;
			}
		}
	}

	/* chroma: 3x3 box over quads (6x6 pixels) removes colour speckle */
	for (qy = 0; qy < OUT_H / 2; qy++) {
		const unsigned int ya = qy ? qy - 1 : 0;
		const unsigned int yb = qy + 1 < OUT_H / 2 ? qy + 1 : qy;
		uint8_t *d0 = yuyv[2 * qy], *d1 = yuyv[2 * qy + 1];

		for (x = 0; x < OUT_W / 2; x++) {
			const unsigned int xa = x ? x - 1 : 0;
			const unsigned int xb = x + 1 < OUT_W / 2 ? x + 1 : x;
			int k, s[2];

			for (k = 0; k < 2; k++) {
				const int16_t (*c)[OUT_W / 2] = cbuf[k];
				int v = c[ya][xa] + c[ya][x] + c[ya][xb] +
					c[qy][xa] + c[qy][x] + c[qy][xb] +
					c[yb][xa] + c[yb][x] + c[yb][xb];

				v = 128 + v / 9;
				s[k] = v < 16 ? 16 : v > 240 ? 240 : v;
			}
			d0[4 * x + 1] = d1[4 * x + 1] = (uint8_t)s[0];
			d0[4 * x + 3] = d1[4 * x + 3] = (uint8_t)s[1];
		}
	}
}

/*
 * Feed one sensor frame. Returns -1 for a padded capture, 0 when no
 * output is due, 1 when yuyv holds a new output frame.
 */
static int isp_feed(struct isp *st, const uint8_t *raw,
		    uint8_t yuyv[OUT_H][OUT_W * 2])
{
	int ok;

	if (frame_is_padded(raw))
		return -1;
	nr_feed(st, raw);
	st->since_ae++;
	ok = auto_exposure(st, st->metered);
	if (ok)
		st->settled = 1;

	if (++st->since_render < (unsigned int)st->render_every)
		return 0;
	st->since_render = 0;
	render(st, yuyv);
	st->settle++;

	if (getenv("SOFTISP_DEBUG") && st->frame % 30 == 0)
		fprintf(stderr,
			"sensor mode %.0f fps, metered %.0f target %.0f exp %d/%d gain %d/%d wb %.2f %.2f noise a %.1f b %.0f luma sigma %.2f\n",
			st->sensor_fps, st->metered,
			AE_MID_GREY * st->cfg.brightness * LIN_MAX,
			st->expo, EXP_MAX, st->gain, st->gain_max,
			st->wb_r, st->wb_b, st->nr_a, st->nr_b, st->ysig);
	return 1;
}

/*
 * Handle one ready capture buffer. Returns 0 to keep streaming, -1 to
 * restart the capture session.
 */
static int handle_frame(struct capture *c, struct isp *st, int out_fd)
{
	static uint8_t yuyv[OUT_H][OUT_W * 2];
	struct v4l2_buffer b = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.memory = V4L2_MEMORY_MMAP,
	};
	struct timespec t0, t1;
	int r;

	if (xioctl(c->fd, VIDIOC_DQBUF, &b) < 0) {
		perror("DQBUF");
		return -1;
	}
	if (b.index >= c->nbufs) {
		fprintf(stderr, "ipu4-softisp: bad buffer index %u\n", b.index);
		return -1;
	}

	clock_gettime(CLOCK_MONOTONIC, &t0);
	r = isp_feed(st, c->bufs[b.index].start, yuyv);
	clock_gettime(CLOCK_MONOTONIC, &t1);

	if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0) {
		perror("re-QBUF");
		return -1;
	}

	if (getenv("SOFTISP_DEBUG")) {
		/* the IPU4P driver leaves b.sequence at 0: time the frames */
		static struct timespec since;
		static unsigned int n, padded;
		static double busy_ms;

		busy_ms += (t1.tv_sec - t0.tv_sec) * 1e3 +
			   (t1.tv_nsec - t0.tv_nsec) / 1e6;
		padded += r < 0;
		if (n == 0)
			since = t1;
		if (++n == 61) {
			double s = (t1.tv_sec - since.tv_sec) +
				   (t1.tv_nsec - since.tv_nsec) / 1e9;

			fprintf(stderr,
				"sensor %.1f fps, %.1f ms per frame, %u padded\n",
				60 / s, busy_ms / 60, padded);
			busy_ms = 0;
			padded = 0;
			n = 0;
		}
	}

	if (r < 0) {
		/*
		 * A session that is truncated from its first frame is the
		 * occasional failed CSI start (seen in both modes; restarting
		 * fixes it). Truncated frames between good ones are what a
		 * wrong frame timing produces: only those count against the
		 * 30 fps mode.
		 */
		if (st->hblank != HBLANK_60 && st->session_good > 0 &&
		    ++st->session_padded >= SLOW_PADDED_LIMIT) {
			st->slow_ok = 0;
			fprintf(stderr,
				"ipu4-softisp: 30 fps sensor mode gives truncated frames; using 60 fps\n");
			return -1;
		}
		if (++st->bad_frames >= BAD_FRAME_LIMIT) {
			fprintf(stderr,
				"ipu4-softisp: invalid padded frames; restarting stream\n");
			return -1;
		}
		return 0;
	}
	st->bad_frames = 0;
	st->session_good++;
	if (r == 0)
		return 0;

	st->frame++;
	/* hold output until exposure has settled, to avoid a bright flash */
	if (!st->settled && st->settle < SETTLE_MAX)
		return 0;

	if (write(out_fd, yuyv, sizeof(yuyv)) < 0) {
		perror("loopback write");
		/* the loopback side is broken; let systemd restart us */
		exit(1);
	}
	return 0;
}

int main(int argc, char **argv)
{
	const char *in_name = argc > 1 ? argv[1] : "/dev/video-ipu4-raw";
	const char *out_name = argc > 2 ? argv[2] : "/dev/video-ipu4";
	struct capture cap = { .fd = -1 };
	/* static: the lookup tables make it large */
	static struct isp st = {
		/* typical indoor values; adjusted from the first frames */
		.wb_r = 1.45, .wb_b = 2.0,
		.gain = GAIN_MIN, .expo = 537,
		.slow_ok = -1,
	};
	const char *config_path = getenv("SOFTISP_CONFIG") ?
				  getenv("SOFTISP_CONFIG") : CONFIG_PATH;
	unsigned int failures = 0;
	int have_events, wanted, out_fd;

	out_fd = loopback_open(out_name, &have_events);
	if (out_fd < 0)
		return 1;

	if (getenv("SOFTISP_ALWAYS_ON")) {
		have_events = 0;
	} else if (!have_events) {
		fprintf(stderr,
			"ipu4-softisp: v4l2loopback has no client usage events; streaming continuously\n");
	}
	wanted = !have_events;

	st.sd_fd = open_sensor_subdev();

	fprintf(stderr, "ipu4-softisp: %s -> %s, %dx%d YUYV, %s\n",
		in_name, out_name, OUT_W, OUT_H,
		have_events ? "on demand" : "always on");

	for (;;) {
		struct pollfd pfd[2] = {
			{ .fd = out_fd, .events = POLLPRI },
			{ .fd = cap.fd, .events = POLLIN },
		};
		int timeout, r;

		if (!wanted && cap.fd >= 0) {
			capture_stop(&cap);
			/* do not leave the last real frame for the next reader */
			if (write(out_fd, black, sizeof(black)) < 0)
				perror("loopback write");
			fprintf(stderr, "ipu4-softisp: no readers, camera off\n");
		}
		if (wanted && cap.fd < 0) {
			/*
			 * Re-read settings on every start so edits apply
			 * without a restart. Controls set while the sensor is
			 * idle apply at stream start.
			 */
			config_load(&st.cfg, config_path);
			isp_session_setup(&st);
			st.bad_frames = 0;
			if (capture_start(&cap, in_name) == 0) {
				if (failures)
					fprintf(stderr, "ipu4-softisp: capture recovered\n");
				else
					fprintf(stderr, "ipu4-softisp: reader active, camera on\n");
				failures = 0;
			} else if (++failures % 30 == 1) {
				fprintf(stderr,
					"ipu4-softisp: capture start failed (%u), retrying\n",
					failures);
			}
		}

		if (cap.fd >= 0)
			timeout = FRAME_TIMEOUT_MS;
		else
			timeout = wanted ? RETRY_MS : -1;

		pfd[1].fd = cap.fd;
		r = poll(pfd, cap.fd >= 0 ? 2 : 1, timeout);
		if (r < 0) {
			if (errno == EINTR)
				continue;
			perror("poll");
			return 1;
		}

		if (pfd[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
			fprintf(stderr, "ipu4-softisp: loopback device error\n");
			return 1;
		}
		if (have_events && (pfd[0].revents & POLLPRI)) {
			int count = read_client_usage(out_fd);

			if (count >= 0)
				wanted = count > 0;
		}

		if (cap.fd < 0 || !wanted)
			continue;

		if (r == 0) {
			fprintf(stderr, "ipu4-softisp: poll timeout; restarting stream\n");
			capture_stop(&cap);
			failures++;
			continue;
		}
		if (pfd[1].revents & (POLLERR | POLLNVAL)) {
			fprintf(stderr, "ipu4-softisp: capture error; restarting stream\n");
			capture_stop(&cap);
			failures++;
			continue;
		}
		if ((pfd[1].revents & POLLIN) && handle_frame(&cap, &st, out_fd) < 0) {
			capture_stop(&cap);
			failures++;
		}
	}
}
