/* Open Sky Site Watch: hop one RTL-SDR across a few site channels
 * and report whether each carrier is up. The Nano 3 has one tuner, and
 * these channels are many MHz apart, so each hop is tuned to that
 * channel's center. This reports power only. It does not demodulate audio.
 *
 * Build: make
 * Run:   ./site-watch site-watch.conf
 */

#define _GNU_SOURCE

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <netinet/in.h>
#include <rtl-sdr.h>
#include <limits.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

/* Eight frequencies, on the scanner and on the page. */
#define MAX_CH 8
_Static_assert(MAX_CH == 8, "site-watch must hold 8 frequencies");
#define JSON_MAX 8192
#define PI 3.14159265358979323846

struct channel {
	char id[64];
	uint32_t hz;
	int has_threshold;
	double threshold_dbfs;
	double floor_dbfs;
	int floor_valid;
	int glitch;
	double dbfs;
	int have_dbfs;
	int tx;
	int64_t last_above_mono_ms;
	int64_t last_change_wall_ms;
	int error;
};

struct app {
	char bind_addr[64];
	int port;
	char token[68];
	char status_path[384];
	char conf_path[384];
	int device_index;
	int sample_rate;
	int tuner_bw;
	double lpf_hz;
	int gain_auto;
	double gain_db;
	int ppm;
	int settle_ms;
	int dwell_ms;
	int hang_ms;
	double margin_db;
	int levels_ms;
	int verbose;

	struct channel ch[MAX_CH];
	int nchan;

	int device_ok;
	char tuner[16];
	uint64_t seq;
	int sweep_ms;
	int64_t last_sweep_wall_ms;
	pthread_mutex_t mu;
};

static struct app g;
static volatile sig_atomic_t g_stop;
static int g_http_fd = -1;
static pthread_t g_http_thread;
static int g_http_started;

static void on_sig(int sig)
{
	(void)sig;
	g_stop = 1;
}

static int64_t now_ms(clockid_t clk)
{
	struct timespec ts;

	clock_gettime(clk, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void set_defaults(void)
{
	memset(&g, 0, sizeof g);
	snprintf(g.bind_addr, sizeof g.bind_addr, "0.0.0.0");
	g.port = 8090;
	snprintf(g.status_path, sizeof g.status_path, "/tmp/site-watch.json");
	g.sample_rate = 1024000;
	g.tuner_bw = 200000;
	g.lpf_hz = 15000.0;
	g.gain_db = 20.0;
	g.settle_ms = 40;
	g.dwell_ms = 20;
	g.hang_ms = 700;
	g.margin_db = 12.0;
	g.levels_ms = 10000;
	snprintf(g.tuner, sizeof g.tuner, "none");
	pthread_mutex_init(&g.mu, NULL);
}

static int valid_id(const char *s)
{
	size_t i;

	if (s[0] == '\0')
		return 0;
	for (i = 0; s[i] != '\0'; i++) {
		unsigned char c = (unsigned char)s[i];

		if (!(isalnum(c) || c == '_' || c == '-' || c == '.'))
			return 0;
		if (i >= sizeof ((struct channel *)0)->id - 1)
			return 0;
	}
	return 1;
}

static int valid_rate(int rate)
{
	if (rate >= 225001 && rate <= 300000)
		return 1;
	if (rate >= 900001 && rate <= 3200000)
		return 1;
	return 0;
}

static int parse_i(const char *s, long *out)
{
	char *end;
	long v;

	errno = 0;
	v = strtol(s, &end, 10);
	if (errno != 0 || end == s || *end != '\0')
		return -1;
	*out = v;
	return 0;
}

static int load_config(const char *path)
{
	FILE *fp;
	char line[512];
	int lineno = 0;

	set_defaults();
	fp = fopen(path, "r");
	if (fp == NULL) {
		fprintf(stderr, "cannot open %s: %s\n", path, strerror(errno));
		return -1;
	}

	while (fgets(line, sizeof line, fp) != NULL) {
		char *hash;
		char *save = NULL;
		char *key;
		char *a;
		char *b;
		char *c;

		lineno++;
		hash = strchr(line, '#');
		if (hash != NULL)
			*hash = '\0';
		key = strtok_r(line, " \t\r\n", &save);
		if (key == NULL)
			continue;

		a = strtok_r(NULL, " \t\r\n", &save);
		if (a == NULL) {
			fprintf(stderr, "%s:%d: missing value for %s\n", path, lineno, key);
			fclose(fp);
			return -1;
		}

		if (strcmp(key, "bind") == 0) {
			snprintf(g.bind_addr, sizeof g.bind_addr, "%s", a);
		} else if (strcmp(key, "port") == 0) {
			long v;

			if (parse_i(a, &v) != 0 || v < 1 || v > 65535) {
				fprintf(stderr, "%s:%d: bad port\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.port = (int)v;
		} else if (strcmp(key, "token") == 0) {
			if (strlen(a) >= sizeof g.token) {
				fprintf(stderr, "%s:%d: token too long\n", path, lineno);
				fclose(fp);
				return -1;
			}
			snprintf(g.token, sizeof g.token, "%s", a);
		} else if (strcmp(key, "status_path") == 0) {
			if (strcmp(a, "-") == 0)
				g.status_path[0] = '\0';
			else
				snprintf(g.status_path, sizeof g.status_path, "%s", a);
		} else if (strcmp(key, "device") == 0) {
			long v;

			if (parse_i(a, &v) != 0 || v < 0) {
				fprintf(stderr, "%s:%d: bad device\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.device_index = (int)v;
		} else if (strcmp(key, "sample_rate") == 0) {
			long v;

			if (parse_i(a, &v) != 0 || !valid_rate((int)v)) {
				fprintf(stderr, "%s:%d: sample_rate must be 225001-300000 or 900001-3200000\n",
					path, lineno);
				fclose(fp);
				return -1;
			}
			g.sample_rate = (int)v;
		} else if (strcmp(key, "tuner_bw") == 0) {
			long v;

			if (parse_i(a, &v) != 0 || v < 0 || v > 8000000) {
				fprintf(stderr, "%s:%d: bad tuner_bw\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.tuner_bw = (int)v;
		} else if (strcmp(key, "lpf_hz") == 0) {
			char *end;
			double v = strtod(a, &end);

			if (end == a || *end != '\0' || v < 1000.0 || v > 200000.0) {
				fprintf(stderr, "%s:%d: bad lpf_hz\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.lpf_hz = v;
		} else if (strcmp(key, "gain") == 0) {
			if (strcmp(a, "auto") == 0) {
				g.gain_auto = 1;
			} else {
				char *end;
				double v = strtod(a, &end);

				if (end == a || *end != '\0' || v < 0.0 || v > 60.0) {
					fprintf(stderr, "%s:%d: bad gain\n", path, lineno);
					fclose(fp);
					return -1;
				}
				g.gain_auto = 0;
				g.gain_db = v;
			}
		} else if (strcmp(key, "ppm") == 0) {
			long v;

			if (parse_i(a, &v) != 0 || v < -200 || v > 200) {
				fprintf(stderr, "%s:%d: bad ppm\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.ppm = (int)v;
		} else if (strcmp(key, "settle_ms") == 0 || strcmp(key, "dwell_ms") == 0 ||
			   strcmp(key, "hang_ms") == 0 || strcmp(key, "levels_ms") == 0) {
			long v;
			int maxv = strcmp(key, "hang_ms") == 0 || strcmp(key, "levels_ms") == 0 ? 60000 : 100;
			int minv = strcmp(key, "levels_ms") == 0 ? 0 : (strcmp(key, "hang_ms") == 0 ? 0 : 8);

			if (parse_i(a, &v) != 0 || v < minv || v > maxv) {
				fprintf(stderr, "%s:%d: bad %s\n", path, lineno, key);
				fclose(fp);
				return -1;
			}
			if (strcmp(key, "settle_ms") == 0)
				g.settle_ms = (int)v;
			else if (strcmp(key, "dwell_ms") == 0)
				g.dwell_ms = (int)v;
			else if (strcmp(key, "hang_ms") == 0)
				g.hang_ms = (int)v;
			else
				g.levels_ms = (int)v;
		} else if (strcmp(key, "margin_db") == 0) {
			char *end;
			double v = strtod(a, &end);

			if (end == a || *end != '\0' || v < 3.0 || v > 60.0) {
				fprintf(stderr, "%s:%d: bad margin_db\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.margin_db = v;
		} else if (strcmp(key, "verbose") == 0) {
			long v;

			if (parse_i(a, &v) != 0 || (v != 0 && v != 1)) {
				fprintf(stderr, "%s:%d: verbose is 0 or 1\n", path, lineno);
				fclose(fp);
				return -1;
			}
			g.verbose = (int)v;
		} else if (strcmp(key, "channel") == 0) {
			char *end;
			unsigned long hz;
			struct channel *ch;

			b = strtok_r(NULL, " \t\r\n", &save);
			c = strtok_r(NULL, " \t\r\n", &save);
			if (b == NULL) {
				fprintf(stderr, "%s:%d: channel needs an id and a frequency in Hz\n",
					path, lineno);
				fclose(fp);
				return -1;
			}
			if (g.nchan >= MAX_CH) {
				fprintf(stderr, "%s:%d: too many channels (max %d)\n", path, lineno, MAX_CH);
				fclose(fp);
				return -1;
			}
			if (!valid_id(a)) {
				fprintf(stderr, "%s:%d: channel name must be 1-63 of letters, digits, . _ -\n",
					path, lineno);
				fclose(fp);
				return -1;
			}
			errno = 0;
			hz = strtoul(b, &end, 10);
			if (errno != 0 || end == b || *end != '\0' || hz < 1000000UL || hz > 2000000000UL) {
				fprintf(stderr, "%s:%d: bad frequency\n", path, lineno);
				fclose(fp);
				return -1;
			}
			ch = &g.ch[g.nchan];
			memset(ch, 0, sizeof *ch);
			snprintf(ch->id, sizeof ch->id, "%s", a);
			ch->hz = (uint32_t)hz;
			if (c != NULL && strcmp(c, "auto") != 0) {
				double th = strtod(c, &end);

				if (end == c || *end != '\0' || th < -140.0 || th > 10.0) {
					fprintf(stderr, "%s:%d: bad threshold\n", path, lineno);
					fclose(fp);
					return -1;
				}
				ch->has_threshold = 1;
				ch->threshold_dbfs = th;
			}
			g.nchan++;
		} else {
			fprintf(stderr, "%s:%d: unknown key %s\n", path, lineno, key);
			fclose(fp);
			return -1;
		}
	}

	fclose(fp);
	if (g.nchan < 1) {
		fprintf(stderr, "%s: add at least one channel line\n", path);
		return -1;
	}
	if (inet_pton(AF_INET, g.bind_addr, &(struct in_addr){0}) != 1) {
		fprintf(stderr, "bind must be an IPv4 address, got %s\n", g.bind_addr);
		return -1;
	}
	if (g.lpf_hz >= g.sample_rate / 2.0) {
		fprintf(stderr, "lpf_hz must be below half the sample rate\n");
		return -1;
	}
	return 0;
}

/* Power in the channel, in dBFS. Mean removal kills the RTL DC spur at the
 * tuned center, then a two-pole lowpass keeps energy outside the channel
 * out of the reading. Full scale is 0 dB. This is not dBm.
 */
static double iq_dbfs(const uint8_t *buf, int nbytes, double fs, double lpf_hz)
{
	int ns = nbytes / 2;
	int skip;
	int n;
	int count = 0;
	float a;
	float y1_i = 0.f, y1_q = 0.f, y2_i = 0.f, y2_q = 0.f;
	double sum_i = 0.0, sum_q = 0.0;
	double mean_i, mean_q;
	double acc = 0.0;

	if (ns < 16 || fs <= 0.0 || lpf_hz <= 0.0)
		return -200.0;

	for (n = 0; n < ns; n++) {
		sum_i += (double)buf[2 * n] - 127.5;
		sum_q += (double)buf[2 * n + 1] - 127.5;
	}
	mean_i = sum_i / (double)ns;
	mean_q = sum_q / (double)ns;

	a = 1.f - expf((float)(-2.0 * PI * lpf_hz / fs));
	skip = (int)(fs * 0.001);
	if (skip > ns / 2)
		skip = ns / 2;

	for (n = 0; n < ns; n++) {
		float i = ((float)buf[2 * n] - 127.5f) - (float)mean_i;
		float q = ((float)buf[2 * n + 1] - 127.5f) - (float)mean_q;

		y1_i += a * (i - y1_i);
		y1_q += a * (q - y1_q);
		y2_i += a * (y1_i - y2_i);
		y2_q += a * (y1_q - y2_q);
		if (n < skip)
			continue;
		acc += (double)y2_i * (double)y2_i + (double)y2_q * (double)y2_q;
		count++;
	}

	if (count < 1)
		return -200.0;
	return 10.0 * log10(acc / (double)count / (127.5 * 127.5) + 1e-20);
}

/* Returns 1 when tx state changes. A fixed threshold is the tower case:
 * set it between the idle level and the keyed level. With no threshold,
 * the floor is learned from quiet samples. A carrier that is already up
 * when the program starts looks like the floor until it drops once.
 */
static int update_channel(struct channel *ch, double dbfs, int64_t mono_ms,
			  int64_t wall_ms, double margin_db, int hang_ms)
{
	int above;
	int tx;

	ch->dbfs = dbfs;
	ch->have_dbfs = 1;
	ch->error = 0;

	if (ch->has_threshold) {
		above = dbfs >= ch->threshold_dbfs;
		if (!ch->floor_valid) {
			ch->floor_dbfs = dbfs;
			ch->floor_valid = 1;
		} else if (dbfs < ch->threshold_dbfs) {
			ch->floor_dbfs = ch->floor_dbfs * 0.9 + dbfs * 0.1;
		}
	} else if (!ch->floor_valid) {
		ch->floor_dbfs = dbfs;
		ch->floor_valid = 1;
		above = 0;
	} else {
		above = dbfs >= ch->floor_dbfs + margin_db;
		if (!above) {
			if (dbfs < ch->floor_dbfs - 15.0) {
				ch->glitch++;
				if (ch->glitch >= 3)
					ch->floor_dbfs = dbfs;
			} else {
				ch->glitch = 0;
				ch->floor_dbfs = ch->floor_dbfs * 0.9 + dbfs * 0.1;
			}
		} else {
			ch->glitch = 0;
		}
	}

	if (above)
		ch->last_above_mono_ms = mono_ms;

	tx = ch->last_above_mono_ms > 0 &&
	     (mono_ms - ch->last_above_mono_ms) <= (int64_t)hang_ms;
	if (tx == ch->tx)
		return 0;
	ch->tx = tx;
	ch->last_change_wall_ms = wall_ms;
	return 1;
}

struct snap {
	double ts;
	uint64_t seq;
	int ok;
	int stale;
	int64_t age_ms;
	double sweep_hz;
	int sweep_ms;
	int sample_rate;
	int gain_auto;
	double gain_db;
	double margin_db;
	int hang_ms;
	char tuner[16];
	int nchan;
	struct channel ch[MAX_CH];
};

static void take_snap(struct snap *s)
{
	int64_t wall = now_ms(CLOCK_REALTIME);
	int age_limit;

	memset(s, 0, sizeof *s);
	pthread_mutex_lock(&g.mu);
	s->ts = wall / 1000.0;
	s->seq = g.seq;
	s->ok = g.device_ok;
	s->sweep_ms = g.sweep_ms;
	s->sweep_hz = g.sweep_ms > 0 ? 1000.0 / (double)g.sweep_ms : 0.0;
	s->sample_rate = g.sample_rate;
	s->gain_auto = g.gain_auto;
	s->gain_db = g.gain_db;
	s->margin_db = g.margin_db;
	s->hang_ms = g.hang_ms;
	snprintf(s->tuner, sizeof s->tuner, "%s", g.tuner);
	s->nchan = g.nchan;
	memcpy(s->ch, g.ch, sizeof s->ch);
	if (g.last_sweep_wall_ms == 0)
		s->age_ms = -1;
	else
		s->age_ms = wall - g.last_sweep_wall_ms;
	pthread_mutex_unlock(&g.mu);

	age_limit = 3000;
	if (s->sweep_ms > 0 && s->sweep_ms * 4 > age_limit)
		age_limit = s->sweep_ms * 4;
	s->stale = !s->ok || s->age_ms < 0 || s->age_ms > age_limit;
}

static int appendf(char **p, char *end, const char *fmt, ...)
{
	va_list ap;
	int left;
	int n;

	left = (int)(end - *p);
	if (left <= 0)
		return -1;
	va_start(ap, fmt);
	n = vsnprintf(*p, (size_t)left, fmt, ap);
	va_end(ap);
	if (n < 0 || n >= left)
		return -1;
	*p += n;
	return 0;
}

static int format_json(const struct snap *s, char *dst, size_t dst_n)
{
	char *p = dst;
	char *end = dst + dst_n;
	int i;

	if (appendf(&p, end,
		    "{\n"
		    "  \"ts\": %.3f,\n"
		    "  \"seq\": %llu,\n"
		    "  \"ok\": %s,\n"
		    "  \"stale\": %s,\n"
		    "  \"age_ms\": %lld,\n"
		    "  \"sweep_hz\": %.2f,\n"
		    "  \"sweep_ms\": %d,\n"
		    "  \"sample_rate\": %d,\n"
		    "  \"gain_mode\": \"%s\",\n",
		    s->ts,
		    (unsigned long long)s->seq,
		    s->ok ? "true" : "false",
		    s->stale ? "true" : "false",
		    (long long)s->age_ms,
		    s->sweep_hz,
		    s->sweep_ms,
		    s->sample_rate,
		    s->gain_auto ? "auto" : "manual") != 0)
		return -1;

	if (s->gain_auto) {
		if (appendf(&p, end, "  \"gain_db\": null,\n") != 0)
			return -1;
	} else if (appendf(&p, end, "  \"gain_db\": %.1f,\n", s->gain_db) != 0) {
		return -1;
	}

	if (appendf(&p, end,
		    "  \"tuner\": \"%s\",\n"
		    "  \"margin_db\": %.1f,\n"
		    "  \"hang_ms\": %d,\n"
		    "  \"channels\": [\n",
		    s->tuner, s->margin_db, s->hang_ms) != 0)
		return -1;

	for (i = 0; i < s->nchan; i++) {
		const struct channel *ch = &s->ch[i];

		if (appendf(&p, end,
			    "    {\"id\": \"%s\", \"hz\": %u, \"tx\": %s, ",
			    ch->id, ch->hz, ch->tx ? "true" : "false") != 0)
			return -1;
		if (!ch->have_dbfs) {
			if (appendf(&p, end, "\"dbfs\": null, ") != 0)
				return -1;
		} else if (appendf(&p, end, "\"dbfs\": %.1f, ", ch->dbfs) != 0) {
			return -1;
		}
		if (!ch->floor_valid) {
			if (appendf(&p, end, "\"floor_dbfs\": null, ") != 0)
				return -1;
		} else if (appendf(&p, end, "\"floor_dbfs\": %.1f, ", ch->floor_dbfs) != 0) {
			return -1;
		}
		if (!ch->has_threshold) {
			if (appendf(&p, end, "\"threshold_dbfs\": null, ") != 0)
				return -1;
		} else if (appendf(&p, end, "\"threshold_dbfs\": %.1f, ", ch->threshold_dbfs) != 0) {
			return -1;
		}
		if (appendf(&p, end,
			    "\"error\": %s, \"last_change\": %.3f}%s\n",
			    ch->error ? "true" : "false",
			    ch->last_change_wall_ms / 1000.0,
			    (i + 1 < s->nchan) ? "," : "") != 0)
			return -1;
	}

	if (appendf(&p, end, "  ]\n}\n") != 0)
		return -1;
	return 0;
}

static void write_status_file(void)
{
	struct snap s;
	char json[JSON_MAX];
	char tmp[420];
	FILE *fp;

	if (g.status_path[0] == '\0')
		return;
	take_snap(&s);
	if (format_json(&s, json, sizeof json) != 0)
		return;

	snprintf(tmp, sizeof tmp, "%s.tmp.%d", g.status_path, (int)getpid());
	fp = fopen(tmp, "w");
	if (fp == NULL) {
		fprintf(stderr, "cannot write %s: %s\n", tmp, strerror(errno));
		return;
	}
	if (fputs(json, fp) < 0) {
		fclose(fp);
		unlink(tmp);
		return;
	}
	if (fclose(fp) != 0) {
		unlink(tmp);
		return;
	}
	if (rename(tmp, g.status_path) != 0) {
		fprintf(stderr, "cannot replace %s: %s\n", g.status_path, strerror(errno));
		unlink(tmp);
	}
}

static int query_has_token(const char *query, const char *token)
{
	size_t n = strlen(token);
	const char *s = query;

	while (s != NULL && *s != '\0') {
		if (strncmp(s, "token=", 6) == 0) {
			s += 6;
			return strncmp(s, token, n) == 0 && (s[n] == '\0' || s[n] == '&');
		}
		s = strchr(s, '&');
		if (s != NULL)
			s++;
	}
	return 0;
}

static int header_has_token(const char *req, const char *token)
{
	const char *p = req;
	size_t n = strlen(token);

	while ((p = strchr(p, '\n')) != NULL) {
		p++;
		if (strncasecmp(p, "Authorization:", 14) != 0)
			continue;
		p += 14;
		while (*p == ' ' || *p == '\t')
			p++;
		if (strncasecmp(p, "Bearer ", 7) != 0)
			return 0;
		p += 7;
		return strncmp(p, token, n) == 0 && (p[n] == '\r' || p[n] == '\0' || p[n] == ' ');
	}
	return 0;
}

static void send_all(int fd, const char *buf, size_t n)
{
	size_t off = 0;

	while (off < n) {
		ssize_t w = send(fd, buf + off, n - off, MSG_NOSIGNAL);

		if (w < 0) {
			if (errno == EINTR)
				continue;
			return;
		}
		if (w == 0)
			return;
		off += (size_t)w;
	}
}

static void http_reply(int fd, int code, const char *reason, const char *type, const char *body)
{
	char hdr[320];
	int n;

	n = snprintf(hdr, sizeof hdr,
		     "HTTP/1.1 %d %s\r\n"
		     "Content-Type: %s\r\n"
		     "Cache-Control: no-store\r\n"
		     "Access-Control-Allow-Origin: *\r\n"
		     "Connection: close\r\n"
		     "Content-Length: %zu\r\n"
		     "\r\n",
		     code, reason, type, strlen(body));
	if (n > 0 && n < (int)sizeof hdr)
		send_all(fd, hdr, (size_t)n);
	send_all(fd, body, strlen(body));
}

static void http_redirect(int fd, const char *loc)
{
	char hdr[512];
	int n;

	n = snprintf(hdr, sizeof hdr,
		     "HTTP/1.1 303 See Other\r\n"
		     "Location: %s\r\n"
		     "Content-Length: 0\r\n"
		     "Connection: close\r\n"
		     "\r\n",
		     loc);
	if (n > 0 && n < (int)sizeof hdr)
		send_all(fd, hdr, (size_t)n);
}

#define PAGE_SLOTS MAX_CH
#define PAGE_MAX 16384

struct row {
	int on;
	char id[64];
	char mhz[64];
	char th[64];
};

static int append_raw(char **p, char *end, const char *s)
{
	size_t n = strlen(s);

	if ((size_t)(end - *p) <= n)
		return -1;
	memcpy(*p, s, n);
	*p += n;
	**p = '\0';
	return 0;
}

static void html_escape(const char *s, char *dst, size_t n)
{
	size_t i = 0;

	if (n == 0)
		return;
	while (*s != '\0' && i + 6 < n) {
		if (*s == '&') {
			memcpy(dst + i, "&amp;", 5);
			i += 5;
		} else if (*s == '<') {
			memcpy(dst + i, "&lt;", 4);
			i += 4;
		} else if (*s == '>') {
			memcpy(dst + i, "&gt;", 4);
			i += 4;
		} else if (*s == '"') {
			memcpy(dst + i, "&quot;", 6);
			i += 6;
		} else {
			dst[i++] = *s;
		}
		s++;
	}
	dst[i] = '\0';
}

static void url_encode(const char *s, char *dst, size_t n)
{
	static const char *hex = "0123456789ABCDEF";
	size_t i = 0;

	while (*s != '\0' && i + 4 < n) {
		unsigned char c = (unsigned char)*s++;

		if (isalnum(c) || c == '-' || c == '_' || c == '.') {
			dst[i++] = (char)c;
		} else {
			dst[i++] = '%';
			dst[i++] = hex[c >> 4];
			dst[i++] = hex[c & 15];
		}
	}
	dst[i] = '\0';
}

static void url_decode(char *s)
{
	char *w = s;

	while (*s != '\0') {
		if (*s == '+') {
			*w++ = ' ';
			s++;
		} else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
			char hex[3];

			hex[0] = s[1];
			hex[1] = s[2];
			hex[2] = '\0';
			*w++ = (char)strtol(hex, NULL, 16);
			s += 3;
		} else {
			*w++ = *s++;
		}
	}
	*w = '\0';
}

static char *trim(char *s)
{
	char *end;

	while (*s == ' ' || *s == '\t')
		s++;
	end = s + strlen(s);
	while (end > s && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r' || end[-1] == '\n'))
		*--end = '\0';
	return s;
}

struct field {
	char key[24];
	char val[64];
};

static int form_has(const struct field *f, int n, const char *key)
{
	int i;

	for (i = 0; i < n; i++) {
		if (strcmp(f[i].key, key) == 0)
			return 1;
	}
	return 0;
}

static int form_find(const struct field *f, int n, const char *key, char *dst, size_t dstn)
{
	int i;

	for (i = 0; i < n; i++) {
		if (strcmp(f[i].key, key) == 0) {
			snprintf(dst, dstn, "%s", f[i].val);
			return 1;
		}
	}
	if (dstn > 0)
		dst[0] = '\0';
	return 0;
}

static int split_form(char *body, struct field *f, int max)
{
	int n = 0;
	char *p = body;

	while (*p != '\0' && n < max) {
		char *amp = strchr(p, '&');
		char *eq;

		if (amp != NULL)
			*amp = '\0';
		eq = strchr(p, '=');
		if (eq != NULL) {
			*eq = '\0';
			url_decode(p);
			url_decode(eq + 1);
			snprintf(f[n].key, sizeof f[n].key, "%s", p);
			snprintf(f[n].val, sizeof f[n].val, "%s", eq + 1);
			n++;
		}
		if (amp == NULL)
			break;
		p = amp + 1;
	}
	return n;
}

/* Rows are the eight form slots. Enabled rows become channels. */
static int channels_from_form(char *body, struct channel *out, int *nout, struct row *rows,
			      char *err, size_t errn)
{
	struct field fields[40];
	int nf;
	int i;
	int n = 0;

	memset(rows, 0, sizeof(*rows) * PAGE_SLOTS);
	nf = split_form(body, fields, 40);
	for (i = 0; i < PAGE_SLOTS; i++) {
		char key[16];
		char *id;
		char *mhzs;
		char *ths;
		char *end;
		double mhz;
		long hz;
		int j;

		snprintf(key, sizeof key, "on%d", i);
		rows[i].on = form_has(fields, nf, key);
		snprintf(key, sizeof key, "id%d", i);
		form_find(fields, nf, key, rows[i].id, sizeof rows[i].id);
		snprintf(key, sizeof key, "mhz%d", i);
		form_find(fields, nf, key, rows[i].mhz, sizeof rows[i].mhz);
		snprintf(key, sizeof key, "th%d", i);
		form_find(fields, nf, key, rows[i].th, sizeof rows[i].th);
		id = trim(rows[i].id);
		mhzs = trim(rows[i].mhz);
		ths = trim(rows[i].th);
		if (id != rows[i].id)
			memmove(rows[i].id, id, strlen(id) + 1);
		if (mhzs != rows[i].mhz)
			memmove(rows[i].mhz, mhzs, strlen(mhzs) + 1);
		if (ths != rows[i].th)
			memmove(rows[i].th, ths, strlen(ths) + 1);
		if (!rows[i].on)
			continue;
		if (!valid_id(rows[i].id)) {
			snprintf(err, errn, "Row %d name must be 1-63 letters, digits, dots, underscores, or hyphens.", i + 1);
			return -1;
		}
		if (rows[i].mhz[0] == '\0') {
			snprintf(err, errn, "Row %d needs a frequency in MHz.", i + 1);
			return -1;
		}
		mhz = strtod(rows[i].mhz, &end);
		if (end == rows[i].mhz || *end != '\0') {
			snprintf(err, errn, "Row %d frequency is not a number.", i + 1);
			return -1;
		}
		if (mhz >= 1000000.0 && mhz <= 2000000000.0)
			hz = lround(mhz);
		else if (mhz >= 1.0 && mhz <= 2000.0)
			hz = lround(mhz * 1000000.0);
		else {
			snprintf(err, errn, "Row %d frequency must be in MHz, from 1 to 2000.", i + 1);
			return -1;
		}
		for (j = 0; j < n; j++) {
			if (strcmp(out[j].id, rows[i].id) == 0 || out[j].hz == (uint32_t)hz) {
				snprintf(err, errn, "Row %d repeats a name or frequency already used above.", i + 1);
				return -1;
			}
		}
		memset(&out[n], 0, sizeof out[n]);
		snprintf(out[n].id, sizeof out[n].id, "%s", rows[i].id);
		out[n].hz = (uint32_t)hz;
		if (rows[i].th[0] != '\0' && strcmp(rows[i].th, "auto") != 0) {
			double th = strtod(rows[i].th, &end);

			if (end == rows[i].th || *end != '\0' || th < -140.0 || th > 10.0) {
				snprintf(err, errn, "Row %d threshold must be empty or a dBFS number.", i + 1);
				return -1;
			}
			out[n].has_threshold = 1;
			out[n].threshold_dbfs = th;
		}
		n++;
	}
	if (n < 1) {
		snprintf(err, errn, "Turn on at least one frequency.");
		return -1;
	}
	*nout = n;
	return 0;
}

static int rewrite_channels(const char *path, const struct channel *ch, int n)
{
	FILE *in;
	FILE *out;
	char line[512];
	char tmp[420];
	int i;

	if (path == NULL || path[0] == '\0')
		return -1;
	in = fopen(path, "r");
	if (in == NULL)
		return -1;
	snprintf(tmp, sizeof tmp, "%s.tmp.%d", path, (int)getpid());
	out = fopen(tmp, "w");
	if (out == NULL) {
		fclose(in);
		return -1;
	}
	while (fgets(line, sizeof line, in) != NULL) {
		const char *p = line;

		while (*p == ' ' || *p == '\t')
			p++;
		if (strncmp(p, "channel", 7) == 0 && (p[7] == ' ' || p[7] == '\t' || p[7] == '\r' || p[7] == '\n'))
			continue;
		if (fputs(line, out) < 0) {
			fclose(in);
			fclose(out);
			unlink(tmp);
			return -1;
		}
	}
	fclose(in);
	for (i = 0; i < n; i++) {
		int wr;

		if (ch[i].has_threshold)
			wr = fprintf(out, "channel %s %u %.4f\n", ch[i].id, ch[i].hz, ch[i].threshold_dbfs);
		else
			wr = fprintf(out, "channel %s %u\n", ch[i].id, ch[i].hz);
		if (wr < 0) {
			fclose(out);
			unlink(tmp);
			return -1;
		}
	}
	if (fclose(out) != 0) {
		unlink(tmp);
		return -1;
	}
	if (rename(tmp, path) != 0) {
		unlink(tmp);
		return -1;
	}
	return 0;
}

static void install_channels(const struct channel *neu, int n);

static int save_frequencies(const struct channel *ch, int n, char *err, size_t errn)
{
	int i;

	if (rewrite_channels(g.conf_path, ch, n) != 0) {
		fprintf(stderr, "cannot write %s\n", g.conf_path);
		snprintf(err, errn, "Could not write the config file.");
		return -1;
	}
	install_channels(ch, n);
	fprintf(stderr, "frequencies saved (%d)\n", n);
	for (i = 0; i < n; i++)
		fprintf(stderr, "  %s  %.6f MHz\n", ch[i].id, ch[i].hz / 1e6);
	fflush(stderr);
	return 0;
}

static const char *page_head =
	"<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
	"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
	"<title>Open Sky Site Watch</title><style>"
	"body{font:16px/1.4 sans-serif;margin:1rem;max-width:46rem;color:#1a1a1a}"
	"table{border-collapse:collapse;width:100%}"
	"th,td{padding:.35rem .3rem;text-align:left;vertical-align:middle}"
	"input[type=text]{width:100%;box-sizing:border-box;font:inherit;padding:.35rem}"
	"th.name,td.name{min-width:18rem}"
	"button{font:inherit;padding:.45rem .9rem;margin-top:.8rem}"
	".note{color:#333}.bad{color:#8a1f1f}.ok{color:#0b6b2a}"
	".tx{color:#0b6b2a;font-weight:700}.idle{color:#444}"
	"</style></head><body><h1>Open Sky Site Watch</h1>";

static int format_gate(char *dst, size_t dstn)
{
	char *p = dst;
	char *end = dst + dstn;

	if (append_raw(&p, end, page_head) != 0)
		return -1;
	if (append_raw(&p, end,
		       "<p>Enter the token to open this page.</p>"
		       "<form method=\"get\" action=\"/\">"
		       "<input type=\"password\" name=\"token\" autofocus> "
		       "<button type=\"submit\">Open</button></form></body></html>\n") != 0)
		return -1;
	return 0;
}

static int format_editor(const struct row *rows, int saved, const char *err, char *dst, size_t dstn)
{
	char *p = dst;
	char *end = dst + dstn;
	char tok[128];
	char conf[512];
	int i;

	html_escape(g.token, tok, sizeof tok);
	html_escape(g.conf_path, conf, sizeof conf);
	if (append_raw(&p, end, page_head) != 0)
		return -1;
	if (append_raw(&p, end,
		       "<p class=\"note\" id=\"scan\">Checking the scanner…</p>"
		       "<p class=\"note\">Eight frequencies. Check a row, type the center in MHz "
		       "(154.250000), and save. A blank threshold uses the automatic floor. "
		       "The live column updates about once a second.</p>") != 0)
		return -1;
	if (saved) {
		if (appendf(&p, end, "<p class=\"ok\">Saved to %s. The next sweep uses these frequencies.</p>",
			    conf) != 0)
			return -1;
	}
	if (err != NULL && err[0] != '\0') {
		char e[256];

		html_escape(err, e, sizeof e);
		if (appendf(&p, end, "<p class=\"bad\">%s</p>", e) != 0)
			return -1;
	}
	if (append_raw(&p, end,
		       "<form method=\"post\" action=\"/save\"><table><thead><tr>"
		       "<th>On</th><th class=\"name\">Name</th><th>MHz</th><th>Threshold</th><th>Now</th>"
		       "</tr></thead><tbody>") != 0)
		return -1;
	for (i = 0; i < PAGE_SLOTS; i++) {
		char id[128], mhz[128], th[128];

		html_escape(rows[i].id, id, sizeof id);
		html_escape(rows[i].mhz, mhz, sizeof mhz);
		html_escape(rows[i].th, th, sizeof th);
		if (appendf(&p, end,
			    "<tr><td><input type=\"checkbox\" name=\"on%d\" value=\"1\"%s></td>"
			    "<td class=\"name\"><input type=\"text\" name=\"id%d\" maxlength=\"63\" value=\"%s\"></td>"
			    "<td><input type=\"text\" name=\"mhz%d\" value=\"%s\" inputmode=\"decimal\"></td>"
			    "<td><input type=\"text\" name=\"th%d\" value=\"%s\" placeholder=\"auto\"></td>"
			    "<td class=\"live idle\">—</td></tr>",
			    i, rows[i].on ? " checked" : "",
			    i, id, i, mhz, i, th) != 0)
			return -1;
	}
	if (append_raw(&p, end, "</tbody></table>") != 0)
		return -1;
	if (g.token[0] != '\0') {
		if (appendf(&p, end, "<input type=\"hidden\" name=\"token\" value=\"%s\">", tok) != 0)
			return -1;
	}
	if (append_raw(&p, end,
		       "<button type=\"submit\">Save frequencies</button></form>"
		       "<p class=\"note\">A server can still read <a href=\"/status\">/status</a>.</p>"
		       "<script>\n"
		       "function tok(){var e=document.querySelector('input[name=token]');"
		       "return e&&e.value?('?token='+encodeURIComponent(e.value)):'';}\n"
		       "function poll(){fetch('/status'+tok()).then(function(r){return r.json();}).then(function(j){"
		       "var s=document.getElementById('scan');"
		       "if(!j.ok)s.textContent='Dongle is not open. Frequencies are saved and will be used when it is.';"
		       "else if(j.stale)s.textContent='Scanner is starting.';"
		       "else s.textContent='Scanning '+j.sweep_hz.toFixed(1)+' sweeps per second.';"
		       "var trs=document.querySelectorAll('tbody tr');"
		       "for(var i=0;i<trs.length;i++){"
		       "var id=trs[i].querySelector('input[type=text]').value;"
		       "var cell=trs[i].querySelector('.live');var ch=null;"
		       "for(var k=0;k<j.channels.length;k++)if(j.channels[k].id===id)ch=j.channels[k];"
		       "if(!ch){cell.textContent='\\u2014';cell.className='live idle';continue;}"
		       "cell.textContent=(ch.tx?'TX ':'idle ')+(ch.dbfs==null?'':ch.dbfs.toFixed(1));"
		       "cell.className=ch.tx?'live tx':'live idle';}"
		       "}).catch(function(){});}\n"
		       "poll();setInterval(poll,1000);\n"
		       "</script></body></html>\n") != 0)
		return -1;
	return 0;
}

static void rows_from_channels(const struct channel *ch, int nchan, struct row *rows)
{
	int i;

	memset(rows, 0, sizeof(*rows) * PAGE_SLOTS);
	for (i = 0; i < nchan && i < PAGE_SLOTS; i++) {
		rows[i].on = 1;
		snprintf(rows[i].id, sizeof rows[i].id, "%s", ch[i].id);
		snprintf(rows[i].mhz, sizeof rows[i].mhz, "%.6f", ch[i].hz / 1000000.0);
		if (ch[i].has_threshold)
			snprintf(rows[i].th, sizeof rows[i].th, "%.1f", ch[i].threshold_dbfs);
	}
}

static int read_http(int fd, char *buf, size_t cap, char **body, int *body_len)
{
	size_t got = 0;

	*body = NULL;
	*body_len = 0;
	while (got < cap - 1) {
		char *hdr_end;
		char *cl;
		int len = 0;
		size_t header_total;
		ssize_t n = recv(fd, buf + got, cap - 1 - got, 0);

		if (n < 0) {
			if (errno == EINTR)
				continue;
			return -1;
		}
		if (n == 0)
			break;
		got += (size_t)n;
		buf[got] = '\0';
		hdr_end = strstr(buf, "\r\n\r\n");
		if (hdr_end == NULL)
			continue;
		header_total = (size_t)(hdr_end + 4 - buf);
		cl = strcasestr(buf, "\r\nContent-Length:");
		if (cl != NULL && cl < hdr_end) {
			len = atoi(cl + 17);
			if (len < 0 || len > 4096)
				return -1;
		} else {
			len = (int)(got - header_total);
		}
		if (got < header_total + (size_t)len)
			continue;
		*body = buf + header_total;
		(*body)[len] = '\0';
		*body_len = len;
		return 0;
	}
	return -1;
}

static int request_allowed(const char *query, const char *req, const char *form_token)
{
	if (g.token[0] == '\0')
		return 1;
	if (form_token != NULL && strcmp(form_token, g.token) == 0)
		return 1;
	if (query != NULL && query_has_token(query, g.token))
		return 1;
	if (req != NULL && header_has_token(req, g.token))
		return 1;
	return 0;
}

static void send_editor(int fd, int code, const struct row *rows, int saved, const char *err)
{
	char page[PAGE_MAX];

	if (format_editor(rows, saved, err, page, sizeof page) != 0) {
		http_reply(fd, 500, "Error", "text/plain; charset=utf-8", "page too large\n");
		return;
	}
	http_reply(fd, code, code == 200 ? "OK" : "Bad Request", "text/html; charset=utf-8", page);
}

static void send_gate(int fd)
{
	char page[2048];

	if (format_gate(page, sizeof page) != 0) {
		http_reply(fd, 500, "Error", "text/plain; charset=utf-8", "page too large\n");
		return;
	}
	http_reply(fd, 200, "OK", "text/html; charset=utf-8", page);
}

static void handle_client(int fd)
{
	char req[8192];
	char path[128];
	char query[256];
	char *method;
	char *sp;
	char *qmark;
	char *body;
	int body_len;
	size_t plen;
	size_t qlen;
	struct timeval tv;

	tv.tv_sec = 2;
	tv.tv_usec = 0;
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);

	if (read_http(fd, req, sizeof req, &body, &body_len) != 0) {
		close(fd);
		return;
	}
	method = req;
	sp = strchr(req, ' ');
	if (sp == NULL) {
		http_reply(fd, 400, "Bad Request", "application/json", "{\"ok\":false,\"error\":\"bad request\"}\n");
		close(fd);
		return;
	}
	*sp = '\0';
	qmark = NULL;
	for (char *c = sp + 1; *c != '\0' && *c != ' '; c++) {
		if (*c == '?') {
			qmark = c;
			break;
		}
	}
	if (strchr(sp + 1, ' ') == NULL) {
		http_reply(fd, 400, "Bad Request", "application/json", "{\"ok\":false,\"error\":\"bad request\"}\n");
		close(fd);
		return;
	}
	if (qmark != NULL) {
		plen = (size_t)(qmark - (sp + 1));
		qlen = (size_t)(strchr(sp + 1, ' ') - (qmark + 1));
	} else {
		plen = (size_t)(strchr(sp + 1, ' ') - (sp + 1));
		qlen = 0;
	}
	if (plen >= sizeof path)
		plen = sizeof path - 1;
	if (qlen >= sizeof query)
		qlen = sizeof query - 1;
	memcpy(path, sp + 1, plen);
	path[plen] = '\0';
	if (qmark != NULL)
		memcpy(query, qmark + 1, qlen);
	query[qlen] = '\0';

	if (strcmp(path, "/status") == 0 || strcmp(path, "/status.json") == 0) {
		char json[JSON_MAX];
		struct snap s;

		if (strcmp(method, "GET") != 0) {
			http_reply(fd, 404, "Not Found", "application/json", "{\"ok\":false,\"error\":\"not found\"}\n");
			close(fd);
			return;
		}
		if (!request_allowed(query, sp + 1, NULL)) {
			http_reply(fd, 401, "Unauthorized", "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}\n");
			close(fd);
			return;
		}
		take_snap(&s);
		if (format_json(&s, json, sizeof json) != 0)
			http_reply(fd, 500, "Error", "application/json", "{\"ok\":false,\"error\":\"format\"}\n");
		else
			http_reply(fd, 200, "OK", "application/json", json);
		close(fd);
		return;
	}

	if (strcmp(path, "/") == 0 && strcmp(method, "GET") == 0) {
		struct snap s;
		struct row rows[PAGE_SLOTS];

		if (!request_allowed(query, sp + 1, NULL)) {
			send_gate(fd);
			close(fd);
			return;
		}
		take_snap(&s);
		rows_from_channels(s.ch, s.nchan, rows);
		send_editor(fd, 200, rows, strstr(query, "saved=1") != NULL, NULL);
		close(fd);
		return;
	}

	if (strcmp(path, "/save") == 0 && strcmp(method, "POST") == 0) {
		char form[4096];
		char form_token[68];
		char err[160];
		struct channel neu[PAGE_SLOTS];
		struct row rows[PAGE_SLOTS];
		int n = 0;
		const char *tokp;

		if (body == NULL)
			body = "";
		if (body_len < 0 || body_len >= (int)sizeof form) {
			http_reply(fd, 400, "Bad Request", "text/plain; charset=utf-8", "form too large\n");
			close(fd);
			return;
		}
		memcpy(form, body, (size_t)body_len);
		form[body_len] = '\0';
		form_token[0] = '\0';
		tokp = strstr(form, "token=");
		if (tokp != NULL && (tokp == form || tokp[-1] == '&')) {
			char tmp[68];
			char *amp;

			snprintf(tmp, sizeof tmp, "%s", tokp + 6);
			amp = strchr(tmp, '&');
			if (amp != NULL)
				*amp = '\0';
			url_decode(tmp);
			snprintf(form_token, sizeof form_token, "%s", tmp);
		}
		if (!request_allowed(query, sp + 1, form_token)) {
			send_gate(fd);
			close(fd);
			return;
		}
		err[0] = '\0';
		if (channels_from_form(form, neu, &n, rows, err, sizeof err) != 0) {
			send_editor(fd, 400, rows, 0, err);
			close(fd);
			return;
		}
		if (save_frequencies(neu, n, err, sizeof err) != 0) {
			send_editor(fd, 400, rows, 0, err);
			close(fd);
			return;
		}
		if (g.token[0] != '\0') {
			char enc[220];
			char loc[300];

			url_encode(g.token, enc, sizeof enc);
			snprintf(loc, sizeof loc, "/?saved=1&token=%s", enc);
			http_redirect(fd, loc);
		} else {
			http_redirect(fd, "/?saved=1");
		}
		close(fd);
		return;
	}

	http_reply(fd, 404, "Not Found", "application/json", "{\"ok\":false,\"error\":\"not found\"}\n");
	close(fd);
}

static void *http_main(void *arg)
{
	(void)arg;
	while (!g_stop) {
		fd_set fds;
		struct timeval tv;
		int fd;
		int rc;

		FD_ZERO(&fds);
		FD_SET(g_http_fd, &fds);
		tv.tv_sec = 0;
		tv.tv_usec = 200000;
		rc = select(g_http_fd + 1, &fds, NULL, NULL, &tv);
		if (rc < 0) {
			if (errno == EINTR)
				continue;
			break;
		}
		if (rc == 0)
			continue;
		fd = accept(g_http_fd, NULL, NULL);
		if (fd < 0)
			continue;
		handle_client(fd);
	}
	return NULL;
}

static int start_http(void)
{
	struct sockaddr_in addr;
	int fd;
	int one = 1;

	fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) {
		fprintf(stderr, "socket: %s\n", strerror(errno));
		return -1;
	}
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
	memset(&addr, 0, sizeof addr);
	addr.sin_family = AF_INET;
	addr.sin_port = htons((uint16_t)g.port);
	if (inet_pton(AF_INET, g.bind_addr, &addr.sin_addr) != 1) {
		fprintf(stderr, "bad bind address %s\n", g.bind_addr);
		close(fd);
		return -1;
	}
	if (bind(fd, (struct sockaddr *)&addr, sizeof addr) != 0) {
		fprintf(stderr, "bind %s:%d: %s\n", g.bind_addr, g.port, strerror(errno));
		close(fd);
		return -1;
	}
	if (listen(fd, 4) != 0) {
		fprintf(stderr, "listen: %s\n", strerror(errno));
		close(fd);
		return -1;
	}
	g_http_fd = fd;
	if (pthread_create(&g_http_thread, NULL, http_main, NULL) != 0) {
		fprintf(stderr, "http thread: %s\n", strerror(errno));
		close(fd);
		g_http_fd = -1;
		return -1;
	}
	g_http_started = 1;
	return 0;
}

static const char *tuner_name(enum rtlsdr_tuner t)
{
	switch (t) {
	case RTLSDR_TUNER_E4000:
		return "E4000";
	case RTLSDR_TUNER_FC0012:
		return "FC0012";
	case RTLSDR_TUNER_FC0013:
		return "FC0013";
	case RTLSDR_TUNER_FC2580:
		return "FC2580";
	case RTLSDR_TUNER_R820T:
		return "R820T";
	case RTLSDR_TUNER_R828D:
		return "R828D";
	default:
		return "unknown";
	}
}

static int bytes_for_ms(int rate, int ms)
{
	int64_t n = ((int64_t)rate * 2 * ms) / 1000;

	if (n < 512)
		n = 512;
	n = (n + 511) & ~(int64_t)511;
	if (n > 512 * 1024)
		return -1;
	return (int)n;
}

static int read_exact(rtlsdr_dev_t *dev, uint8_t *dst, int nbytes)
{
	int got = 0;

	while (got < nbytes) {
		int chunk = nbytes - got;
		int n = 0;
		int rc;

		if (chunk > 16384)
			chunk = 16384;
		chunk &= ~511;
		if (chunk < 512)
			chunk = 512;
		rc = rtlsdr_read_sync(dev, dst + got, chunk, &n);
		if (rc < 0 || n <= 0 || n > chunk || (n & 1) != 0)
			return -1;
		got += n;
	}
	return 0;
}

/* The kernel binds dvb_usb_rtl28xxu to an RTL2832U dongle and then
 * librtlsdr cannot own it. The blacklist file stops that bind on later
 * boots. Unloading the module releases a dongle the driver already holds.
 */
static const char DVB_BLACKLIST_PATH[] = "/etc/modprobe.d/rtl-sdr.conf";

static int at_word(const char **pp, const char *word)
{
	size_t n = strlen(word);

	if (strncmp(*pp, word, n) != 0)
		return 0;
	*pp += n;
	return 1;
}

static int blacklist_line_matches(const char *line)
{
	while (*line == ' ' || *line == '\t')
		line++;
	if (!at_word(&line, "blacklist"))
		return 0;
	if (*line != ' ' && *line != '\t')
		return 0;
	while (*line == ' ' || *line == '\t')
		line++;
	if (!at_word(&line, "dvb_usb_rtl28xxu"))
		return 0;
	return *line == '\0' || *line == ' ' || *line == '\t' ||
	       *line == '\r' || *line == '\n' || *line == '#';
}

static int file_has_blacklist(const char *path)
{
	FILE *fp;
	char line[512];

	fp = fopen(path, "r");
	if (fp == NULL)
		return 0;
	while (fgets(line, sizeof line, fp) != NULL) {
		if (blacklist_line_matches(line)) {
			fclose(fp);
			return 1;
		}
	}
	fclose(fp);
	return 0;
}

static int count_blacklist_lines(const char *path)
{
	FILE *fp;
	char line[512];
	int n = 0;

	fp = fopen(path, "r");
	if (fp == NULL)
		return 0;
	while (fgets(line, sizeof line, fp) != NULL) {
		if (blacklist_line_matches(line))
			n++;
	}
	fclose(fp);
	return n;
}

/* Append the blacklist line. An existing file keeps its other lines. */
static int write_blacklist_file(const char *path)
{
	FILE *fp;
	struct stat st;

	if (file_has_blacklist(path))
		return 0;
	fp = fopen(path, "a+");
	if (fp == NULL)
		return -1;
	if (fstat(fileno(fp), &st) != 0) {
		fclose(fp);
		return -1;
	}
	if (st.st_size == 0) {
		if (fputs("# Written by Open Sky Site Watch. Stops the kernel TV driver from taking the RTL-SDR.\n",
			  fp) < 0) {
			fclose(fp);
			return -1;
		}
	} else if (fseek(fp, -1, SEEK_END) == 0) {
		int c = fgetc(fp);

		if (c != EOF && c != '\n' && fputc('\n', fp) == EOF) {
			fclose(fp);
			return -1;
		}
	}
	if (fputs("blacklist dvb_usb_rtl28xxu\n", fp) < 0) {
		fclose(fp);
		return -1;
	}
	if (fclose(fp) != 0)
		return -1;
	return 0;
}

static int dvb_module_loaded(void)
{
	struct stat st;

	return stat("/sys/module/dvb_usb_rtl28xxu", &st) == 0;
}

static int install_blacklist_as_root(void)
{
	if (geteuid() != 0) {
		fprintf(stderr, "blacklist install must run as root\n");
		return -1;
	}
	if (!file_has_blacklist(DVB_BLACKLIST_PATH)) {
		if (write_blacklist_file(DVB_BLACKLIST_PATH) != 0) {
			fprintf(stderr, "cannot write %s: %s\n", DVB_BLACKLIST_PATH, strerror(errno));
			return -1;
		}
		fprintf(stderr, "wrote %s\n", DVB_BLACKLIST_PATH);
	}
	if (dvb_module_loaded()) {
		pid_t pid = fork();
		int status;

		if (pid < 0) {
			fprintf(stderr, "cannot unload dvb_usb_rtl28xxu: %s\n", strerror(errno));
			return 0;
		}
		if (pid == 0) {
			execlp("modprobe", "modprobe", "-r", "dvb_usb_rtl28xxu", (char *)NULL);
			fprintf(stderr, "cannot run modprobe: %s\n", strerror(errno));
			_exit(127);
		}
		if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
			fprintf(stderr, "could not unload dvb_usb_rtl28xxu. The scanner will still try to take the dongle.\n");
			return 0;
		}
		fprintf(stderr, "unloaded dvb_usb_rtl28xxu\n");
	}
	return 0;
}

/* Ask sudo once when this process is not root. A later start stays quiet
 * once the file is in place and the module is unloaded.
 */
static int ensure_dvb_blacklist(void)
{
	char exe[PATH_MAX];
	ssize_t n;
	pid_t pid;
	int status;

	if (file_has_blacklist(DVB_BLACKLIST_PATH) && !dvb_module_loaded()) {
		fprintf(stderr, "dvb_usb_rtl28xxu is blacklisted\n");
		return 0;
	}
	if (geteuid() == 0)
		return install_blacklist_as_root();

	n = readlink("/proc/self/exe", exe, sizeof exe - 1);
	if (n < 0 || (size_t)n >= sizeof exe) {
		fprintf(stderr, "cannot find this program to blacklist the TV driver\n");
		return -1;
	}
	exe[n] = '\0';
	fprintf(stderr, "Blacklisting dvb_usb_rtl28xxu. Enter your password if sudo asks.\n");
	fflush(stderr);
	pid = fork();
	if (pid < 0) {
		fprintf(stderr, "cannot start sudo: %s\n", strerror(errno));
		return -1;
	}
	if (pid == 0) {
		execlp("sudo", "sudo", "--", exe, "--install-blacklist", (char *)NULL);
		fprintf(stderr, "cannot run sudo: %s\n", strerror(errno));
		_exit(127);
	}
	if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
		fprintf(stderr, "TV driver blacklist was not installed. The scanner will still try to open the dongle.\n");
		return -1;
	}
	fprintf(stderr, "dvb_usb_rtl28xxu is blacklisted\n");
	return 0;
}

static int open_device(rtlsdr_dev_t **out)
{
	rtlsdr_dev_t *dev = NULL;
	enum rtlsdr_tuner tuner;
	uint32_t count;
	int ng;
	int gains[64];
	int i;
	int rc;

	*out = NULL;
	count = rtlsdr_get_device_count();
	if (count == 0) {
		fprintf(stderr, "no RTL-SDR found\n");
		return -1;
	}
	if ((uint32_t)g.device_index >= count) {
		fprintf(stderr, "device %d is out of range (%u found)\n", g.device_index, count);
		return -1;
	}
	rc = rtlsdr_open(&dev, (uint32_t)g.device_index);
	if (rc < 0) {
		fprintf(stderr, "rtlsdr_open: %d. Another program may be using the dongle.\n", rc);
		return -1;
	}

	/* Direct sampling would hear HF and would lose VHF and UHF. Stay in tuner mode. */
	rtlsdr_set_direct_sampling(dev, 0);

	if (rtlsdr_set_sample_rate(dev, (uint32_t)g.sample_rate) < 0) {
		fprintf(stderr, "cannot set sample rate %d\n", g.sample_rate);
		rtlsdr_close(dev);
		return -1;
	}
	pthread_mutex_lock(&g.mu);
	g.sample_rate = (int)rtlsdr_get_sample_rate(dev);
	pthread_mutex_unlock(&g.mu);
	rtlsdr_set_agc_mode(dev, 0);
	rtlsdr_set_freq_correction(dev, g.ppm);

	if (g.gain_auto) {
		rtlsdr_set_tuner_gain_mode(dev, 0);
		fprintf(stderr, "warning: tuner AGC is on, so dBFS will move and a fixed threshold will lie\n");
	} else {
		int want = (int)lround(g.gain_db * 10.0);
		int best;
		int bestd;
		double got;

		rtlsdr_set_tuner_gain_mode(dev, 1);
		ng = rtlsdr_get_tuner_gains(dev, NULL);
		if (ng <= 0 || ng > 64) {
			fprintf(stderr, "cannot read tuner gains\n");
			rtlsdr_close(dev);
			return -1;
		}
		ng = rtlsdr_get_tuner_gains(dev, gains);
		best = gains[0];
		bestd = abs(best - want);
		for (i = 1; i < ng; i++) {
			int d = abs(gains[i] - want);

			if (d < bestd) {
				best = gains[i];
				bestd = d;
			}
		}
		if (rtlsdr_set_tuner_gain(dev, best) < 0) {
			fprintf(stderr, "cannot set gain\n");
			rtlsdr_close(dev);
			return -1;
		}
		got = best / 10.0;
		fprintf(stderr, "gain %.1f dB requested, using %.1f dB\n", g.gain_db, got);
		pthread_mutex_lock(&g.mu);
		g.gain_db = got;
		pthread_mutex_unlock(&g.mu);
	}

	if (g.tuner_bw > 0 && rtlsdr_set_tuner_bandwidth(dev, (uint32_t)g.tuner_bw) < 0)
		fprintf(stderr, "warning: tuner bandwidth %d was not accepted\n", g.tuner_bw);

	tuner = rtlsdr_get_tuner_type(dev);
	pthread_mutex_lock(&g.mu);
	snprintf(g.tuner, sizeof g.tuner, "%s", tuner_name(tuner));
	pthread_mutex_unlock(&g.mu);

	fprintf(stderr, "opened %s  tuner %s  rate %d\n",
		rtlsdr_get_device_name((uint32_t)g.device_index),
		tuner_name(tuner), g.sample_rate);
	if (tuner != RTLSDR_TUNER_R820T)
		fprintf(stderr, "warning: expected an R820T2 (Nano 3). This tuner is %s.\n",
			tuner_name(tuner));
	if (tuner == RTLSDR_TUNER_E4000) {
		for (i = 0; i < g.nchan; i++) {
			if (g.ch[i].hz < 55000000U) {
				fprintf(stderr, "warning: E4000 does not tune below about 55 MHz. %s will not be heard.\n",
					g.ch[i].id);
			}
		}
	}

	if (rtlsdr_set_center_freq(dev, g.ch[0].hz) < 0)
		fprintf(stderr, "warning: initial tune to %u failed\n", g.ch[0].hz);
	rtlsdr_reset_buffer(dev);
	*out = dev;
	return 0;
}

static void log_levels(void)
{
	int i;

	fprintf(stderr, "levels  %.2f Hz ", g.sweep_ms > 0 ? 1000.0 / (double)g.sweep_ms : 0.0);
	pthread_mutex_lock(&g.mu);
	for (i = 0; i < g.nchan; i++) {
		const struct channel *ch = &g.ch[i];

		if (!ch->have_dbfs)
			fprintf(stderr, " %s --", ch->id);
		else
			fprintf(stderr, " %s %.1f %s", ch->id, ch->dbfs, ch->tx ? "TX" : "idle");
	}
	pthread_mutex_unlock(&g.mu);
	fprintf(stderr, "\n");
	fflush(stderr);
}

static void copy_runtime(struct channel *dst, const struct channel *src)
{
	dst->floor_dbfs = src->floor_dbfs;
	dst->floor_valid = src->floor_valid;
	dst->glitch = src->glitch;
	dst->dbfs = src->dbfs;
	dst->have_dbfs = src->have_dbfs;
	dst->tx = src->tx;
	dst->last_above_mono_ms = src->last_above_mono_ms;
	dst->last_change_wall_ms = src->last_change_wall_ms;
	dst->error = src->error;
}

/* The sweep owns a private copy of the channel list. Publish measurement
 * fields back only if that frequency is still configured.
 */
static void publish_runtime(const struct channel *src)
{
	int i;

	pthread_mutex_lock(&g.mu);
	for (i = 0; i < g.nchan; i++) {
		if (g.ch[i].hz == src->hz)
			copy_runtime(&g.ch[i], src);
	}
	pthread_mutex_unlock(&g.mu);
}

static void install_channels(const struct channel *neu, int n)
{
	struct channel old[MAX_CH];
	int oldn;
	int i;
	int j;

	pthread_mutex_lock(&g.mu);
	oldn = g.nchan;
	memcpy(old, g.ch, sizeof old);
	memset(g.ch, 0, sizeof g.ch);
	for (i = 0; i < n; i++) {
		g.ch[i] = neu[i];
		for (j = 0; j < oldn; j++) {
			if (old[j].hz == neu[i].hz)
				copy_runtime(&g.ch[i], &old[j]);
		}
	}
	g.nchan = n;
	pthread_mutex_unlock(&g.mu);
}

/* Tune the center of one channel, drop samples while the PLL settles, then
 * measure. Returns -1 if the USB stream breaks. A single missed tune is
 * reported on that channel and the sweep continues. ch is a private copy.
 */
static int hop_measure(rtlsdr_dev_t *dev, struct channel *ch, uint8_t *buf,
		       int settle_bytes, int dwell_bytes, double margin_db, int hang_ms)
{
	double dbfs;
	int changed;
	int64_t mono;
	int64_t wall;

	if (rtlsdr_set_center_freq(dev, ch->hz) < 0) {
		ch->error = 1;
		fprintf(stderr, "tune failed  %s  %u Hz\n", ch->id, ch->hz);
		return 0;
	}
	if (read_exact(dev, buf, settle_bytes) != 0)
		return -1;
	if (read_exact(dev, buf, dwell_bytes) != 0)
		return -1;

	dbfs = iq_dbfs(buf, dwell_bytes, (double)g.sample_rate, g.lpf_hz);
	if (dbfs < -140.0) {
		ch->error = 1;
		return 0;
	}

	mono = now_ms(CLOCK_MONOTONIC);
	wall = now_ms(CLOCK_REALTIME);
	changed = update_channel(ch, dbfs, mono, wall, margin_db, hang_ms);
	if (changed) {
		fprintf(stderr, "%s  %s  %.6f MHz  %.1f dBFS\n",
			ch->tx ? "ON " : "OFF", ch->id, ch->hz / 1e6, ch->dbfs);
		fflush(stderr);
	}
	return 0;
}

static void sleep_ms(int ms)
{
	while (ms > 0 && !g_stop) {
		int step = ms > 200 ? 200 : ms;

		usleep((useconds_t)step * 1000);
		ms -= step;
	}
}

static int run_scan(void)
{
	rtlsdr_dev_t *dev = NULL;
	uint8_t *buf = NULL;
	int settle_bytes;
	int dwell_bytes;
	int64_t last_levels = 0;
	int sweeps = 0;

	settle_bytes = bytes_for_ms(g.sample_rate, g.settle_ms);
	dwell_bytes = bytes_for_ms(g.sample_rate, g.dwell_ms);
	if (settle_bytes < 0 || dwell_bytes < 0) {
		fprintf(stderr, "settle/dwell is too long for this sample rate\n");
		return -1;
	}
	buf = malloc((size_t)(settle_bytes > dwell_bytes ? settle_bytes : dwell_bytes));
	if (buf == NULL) {
		fprintf(stderr, "out of memory\n");
		return -1;
	}

	while (!g_stop) {
		int i;

		if (open_device(&dev) != 0) {
			pthread_mutex_lock(&g.mu);
			g.device_ok = 0;
			pthread_mutex_unlock(&g.mu);
			write_status_file();
			sleep_ms(2000);
			continue;
		}
		pthread_mutex_lock(&g.mu);
		g.device_ok = 1;
		pthread_mutex_unlock(&g.mu);

		while (!g_stop) {
			struct channel sweep[MAX_CH];
			int nchan;
			double margin;
			int hang;
			int64_t t0;
			int failed = 0;

			pthread_mutex_lock(&g.mu);
			nchan = g.nchan;
			if (nchan > MAX_CH)
				nchan = MAX_CH;
			memcpy(sweep, g.ch, (size_t)nchan * sizeof sweep[0]);
			margin = g.margin_db;
			hang = g.hang_ms;
			pthread_mutex_unlock(&g.mu);
			if (nchan < 1) {
				sleep_ms(200);
				continue;
			}

			t0 = now_ms(CLOCK_MONOTONIC);
			for (i = 0; i < nchan; i++) {
				if (hop_measure(dev, &sweep[i], buf, settle_bytes, dwell_bytes,
					       margin, hang) != 0) {
					failed = 1;
					break;
				}
				publish_runtime(&sweep[i]);
				if (g_stop)
					break;
			}
			if (failed || g_stop)
				break;

			pthread_mutex_lock(&g.mu);
			g.sweep_ms = (int)(now_ms(CLOCK_MONOTONIC) - t0);
			if (g.sweep_ms < 1)
				g.sweep_ms = 1;
			g.seq++;
			g.last_sweep_wall_ms = now_ms(CLOCK_REALTIME);
			pthread_mutex_unlock(&g.mu);

			sweeps++;
			write_status_file();
			if (sweeps == 1 || g.verbose ||
			    (g.levels_ms > 0 && now_ms(CLOCK_MONOTONIC) - last_levels >= g.levels_ms)) {
				log_levels();
				last_levels = now_ms(CLOCK_MONOTONIC);
			}
		}

		rtlsdr_close(dev);
		dev = NULL;
		pthread_mutex_lock(&g.mu);
		g.device_ok = 0;
		pthread_mutex_unlock(&g.mu);
		write_status_file();
		if (!g_stop) {
			fprintf(stderr, "device read failed, reopening\n");
			sleep_ms(1000);
		}
	}

	free(buf);
	return 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: site-watch [config]\n"
		"       site-watch --self-test\n"
		"\n"
		"Open Sky Site Watch\n"
		"Hop one RTL-SDR across site channels. Each hop tunes the\n"
		"center of that channel. Open http://host:8090/ to edit the\n"
		"eight frequencies. Status is GET /status and a JSON file.\n"
		"On startup this program blacklists dvb_usb_rtl28xxu. sudo\n"
		"asks for your password when you are not root.\n");
}

static int g_failures;

static void expect_true(const char *name, int cond)
{
	if (cond)
		return;
	fprintf(stderr, "FAIL %s\n", name);
	g_failures++;
}

static void fill_tone(uint8_t *buf, int ns, double fs, double freq, double amp)
{
	int n;

	for (n = 0; n < ns; n++) {
		double i = 127.5 + amp * cos(2.0 * PI * freq * (double)n / fs);
		double q = 127.5 + amp * sin(2.0 * PI * freq * (double)n / fs);
		int ii;
		int qq;

		if (i < 0.0)
			i = 0.0;
		if (i > 255.0)
			i = 255.0;
		if (q < 0.0)
			q = 0.0;
		if (q > 255.0)
			q = 255.0;
		ii = (int)lround(i);
		qq = (int)lround(q);
		buf[2 * n] = (uint8_t)ii;
		buf[2 * n + 1] = (uint8_t)qq;
	}
}

static int self_test(void)
{
	const double fs = 1024000.0;
	const int ns = 20480;
	uint8_t *buf = malloc((size_t)ns * 2);
	double inband;
	double outband;
	double theory;
	double silence;
	double dc;
	struct channel ch;
	char dir[] = "/tmp/site-watch-test-XXXXXX";
	char path[128];
	FILE *fp;
	int i;

	if (buf == NULL)
		return 1;

	expect_true("bytes 20ms", bytes_for_ms(1024000, 20) == 40960);
	expect_true("bytes 40ms", bytes_for_ms(1024000, 40) == 81920);

	memset(buf, 128, (size_t)ns * 2);
	silence = iq_dbfs(buf, ns * 2, fs, 15000.0);
	expect_true("silence is quiet", silence < -40.0);

	for (i = 0; i < ns * 2; i += 2) {
		buf[i] = 200;
		buf[i + 1] = 80;
	}
	dc = iq_dbfs(buf, ns * 2, fs, 15000.0);
	expect_true("dc spur is rejected", dc < -40.0);

	fill_tone(buf, ns, fs, 3000.0, 50.0);
	inband = iq_dbfs(buf, ns * 2, fs, 15000.0);
	theory = 20.0 * log10(50.0 / 127.5);
	expect_true("in-band tone level", fabs(inband - theory) < 3.0);

	fill_tone(buf, ns, fs, 400000.0, 50.0);
	outband = iq_dbfs(buf, ns * 2, fs, 15000.0);
	expect_true("out-of-channel tone rejected", outband < inband - 30.0);

	memset(&ch, 0, sizeof ch);
	update_channel(&ch, -60.0, 1000, 1000, 12.0, 700);
	expect_true("first sample learns the floor", ch.floor_valid && !ch.tx);
	update_channel(&ch, -58.0, 1200, 1200, 12.0, 700);
	expect_true("noise stays idle", !ch.tx);
	expect_true("rise of 20 dB keys",
		    update_channel(&ch, -40.0, 1400, 1400, 12.0, 700) == 1 && ch.tx);
	update_channel(&ch, -60.0, 1600, 1600, 12.0, 700);
	expect_true("hang holds tx", ch.tx);
	expect_true("hang expires",
		    update_channel(&ch, -60.0, 2200, 2200, 12.0, 700) == 1 && !ch.tx);

	memset(&ch, 0, sizeof ch);
	ch.has_threshold = 1;
	ch.threshold_dbfs = -30.0;
	update_channel(&ch, -40.0, 1000, 1000, 12.0, 700);
	expect_true("below threshold is idle", !ch.tx);
	update_channel(&ch, -20.0, 1100, 1100, 12.0, 700);
	expect_true("above threshold is tx", ch.tx);

	if (mkdtemp(dir) == NULL) {
		fprintf(stderr, "FAIL temp dir\n");
		free(buf);
		return 1;
	}
	snprintf(path, sizeof path, "%s/t.conf", dir);
	fp = fopen(path, "w");
	if (fp == NULL) {
		free(buf);
		return 1;
	}
	fputs("bind 127.0.0.1\n"
	      "port 8091\n"
	      "# keep-me\n"
	      "channel low33 33000000\n"
	      "channel low43 43000000\n"
	      "channel vhf152 152000000 -36.5\n"
	      "channel uhf460 460000000\n"
	      "channel spare5 173000000\n"
	      "channel spare6 462000000 -40\n",
	      fp);
	fclose(fp);
	if (load_config(path) != 0) {
		fprintf(stderr, "FAIL config load\n");
		g_failures++;
	} else {
		expect_true("six channels", g.nchan == 6);
		expect_true("33 MHz", g.ch[0].hz == 33000000U);
		expect_true("43 MHz", g.ch[1].hz == 43000000U);
		expect_true("152 MHz", g.ch[2].hz == 152000000U);
		expect_true("460 MHz", g.ch[3].hz == 460000000U);
		expect_true("spare5", g.ch[4].hz == 173000000U);
		expect_true("spare6", g.ch[5].hz == 462000000U && g.ch[5].has_threshold);
		expect_true("152 has threshold", g.ch[2].has_threshold && fabs(g.ch[2].threshold_dbfs + 36.5) < 0.01);
		expect_true("33 is adaptive", !g.ch[0].has_threshold);
	}
	{
		char body[] = "on0=1&id0=low33&mhz0=33&th0=&on1=1&id1=low43&mhz1=43.5&th1=-40"
			      "&on2=1&id2=vhf&mhz2=152.45&th2=&on3=1&id3=uhf&mhz3=460&th3="
			      "&on4=1&id4=s5&mhz4=173&th4=&on5=1&id5=s6&mhz5=462.55&th5=-33";
		char bad[] = "on0=1&id0=only&mhz0=155&th0=&on1=1&id1=only&mhz1=156&th1=";
		char err[160];
		struct channel neu[PAGE_SLOTS];
		struct row rows[PAGE_SLOTS];
		int n = 0;
		char saved[4096];
		FILE *rf;
		struct channel two[2];

		expect_true("form has six",
			    channels_from_form(body, neu, &n, rows, err, sizeof err) == 0 && n == 6);
		expect_true("43.5 MHz", neu[1].hz == 43500000U && neu[1].has_threshold);
		expect_true("152.45 MHz", neu[2].hz == 152450000U);
		expect_true("spare threshold", neu[5].hz == 462550000U && neu[5].has_threshold &&
			    fabs(neu[5].threshold_dbfs + 33.0) < 0.01);
		{
			char eight[] = "on0=1&id0=a&mhz0=33&th0=&on1=1&id1=b&mhz1=43&th1="
				       "&on2=1&id2=c&mhz2=152&th2=&on3=1&id3=d&mhz3=460&th3="
				       "&on4=1&id4=e&mhz4=173&th4=&on5=1&id5=f&mhz5=462&th5="
				       "&on6=1&id6=g&mhz6=155.5&th6=&on7=1&id7=h&mhz7=460.5&th7=";

			n = 0;
			expect_true("form has eight",
				    channels_from_form(eight, neu, &n, rows, err, sizeof err) == 0 && n == 8);
			expect_true("row 7", neu[6].hz == 155500000U);
			expect_true("row 8", neu[7].hz == 460500000U);
		}
		n = 0;
		expect_true("duplicate name rejected",
			    channels_from_form(bad, neu, &n, rows, err, sizeof err) != 0);
		{
			char big[160];
			char name[80];

			memset(name, 'n', 63);
			name[63] = '\0';
			snprintf(big, sizeof big, "on0=1&id0=%s&mhz0=33&th0=", name);
			n = 0;
			expect_true("63 character name",
				    channels_from_form(big, neu, &n, rows, err, sizeof err) == 0 &&
				    n == 1 && strlen(neu[0].id) == 63);
			memset(name, 'n', 64);
			name[64] = '\0';
			expect_true("64 character name rejected", !valid_id(name));
		}

		memset(two, 0, sizeof two);
		snprintf(two[0].id, sizeof two[0].id, "alpha");
		two[0].hz = 154250000U;
		snprintf(two[1].id, sizeof two[1].id, "bravo");
		two[1].hz = 462550000U;
		two[1].has_threshold = 1;
		two[1].threshold_dbfs = -41.0;
		expect_true("rewrite channels", rewrite_channels(path, two, 2) == 0);
		rf = fopen(path, "r");
		expect_true("reread conf", rf != NULL);
		if (rf != NULL) {
			size_t got = fread(saved, 1, sizeof saved - 1, rf);

			saved[got] = '\0';
			fclose(rf);
			expect_true("comment kept", strstr(saved, "# keep-me") != NULL);
			expect_true("old channel removed", strstr(saved, "channel low33") == NULL);
			expect_true("new channel written", strstr(saved, "channel alpha 154250000") != NULL);
		}
		if (load_config(path) != 0) {
			fprintf(stderr, "FAIL reload after save\n");
			g_failures++;
		} else {
			expect_true("saved count", g.nchan == 2);
			expect_true("saved alpha", g.ch[0].hz == 154250000U);
			expect_true("saved bravo", g.ch[1].has_threshold && fabs(g.ch[1].threshold_dbfs + 41.0) < 0.001);
			expect_true("port kept", g.port == 8091);
		}
	}
	{
		char bpath[160];
		char kept[160];
		FILE *bf;

		snprintf(bpath, sizeof bpath, "%s/rtl-sdr.conf", dir);
		expect_true("no blacklist yet", !file_has_blacklist(bpath));
		expect_true("write blacklist", write_blacklist_file(bpath) == 0);
		expect_true("blacklist present", file_has_blacklist(bpath));
		expect_true("one blacklist line", count_blacklist_lines(bpath) == 1);
		expect_true("second write is quiet", write_blacklist_file(bpath) == 0);
		expect_true("still one blacklist line", count_blacklist_lines(bpath) == 1);

		snprintf(kept, sizeof kept, "%s/existing.conf", dir);
		bf = fopen(kept, "w");
		expect_true("existing conf", bf != NULL);
		if (bf != NULL) {
			fputs("# keep-blacklist\n# blacklist dvb_usb_rtl28xxu\n", bf);
			fclose(bf);
			expect_true("comment is not the blacklist", !file_has_blacklist(kept));
			expect_true("append blacklist", write_blacklist_file(kept) == 0);
			expect_true("appended once", count_blacklist_lines(kept) == 1);
			bf = fopen(kept, "r");
			expect_true("reread blacklist file", bf != NULL);
			if (bf != NULL) {
				char saved[512];
				size_t got = fread(saved, 1, sizeof saved - 1, bf);

				saved[got] = '\0';
				fclose(bf);
				expect_true("old blacklist comment kept", strstr(saved, "# keep-blacklist") != NULL);
			}
		}
		unlink(bpath);
		unlink(kept);
	}
	unlink(path);
	rmdir(dir);
	free(buf);

	if (g_failures != 0) {
		fprintf(stderr, "%d failed\n", g_failures);
		return 1;
	}
	printf("self-test ok\n");
	return 0;
}

int main(int argc, char **argv)
{
	const char *path = "site-watch.conf";
	int i;
	int j;
	int below = 0;
	int adaptive = 0;

	if (argc >= 2 && (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0)) {
		usage();
		return 0;
	}
	if (argc >= 2 && strcmp(argv[1], "--self-test") == 0)
		return self_test();
	if (argc >= 2 && strcmp(argv[1], "--install-blacklist") == 0)
		return install_blacklist_as_root() == 0 ? 0 : 1;
	if (argc >= 2)
		path = argv[1];
	if (argc > 2) {
		usage();
		return 1;
	}

	if (load_config(path) != 0)
		return 1;
	{
		char *resolved = realpath(path, NULL);

		if (resolved == NULL) {
			snprintf(g.conf_path, sizeof g.conf_path, "%s", path);
		} else if (strlen(resolved) >= sizeof g.conf_path) {
			fprintf(stderr, "config path is too long\n");
			free(resolved);
			return 1;
		} else {
			snprintf(g.conf_path, sizeof g.conf_path, "%s", resolved);
			free(resolved);
		}
	}

	signal(SIGINT, on_sig);
	signal(SIGTERM, on_sig);

	fprintf(stderr, "Open Sky Site Watch\n");
	fprintf(stderr, "hopping %d channels at their centers\n", g.nchan);
	for (i = 0; i < g.nchan; i++) {
		fprintf(stderr, "  %s  %.6f MHz\n", g.ch[i].id, g.ch[i].hz / 1e6);
		if (g.ch[i].hz < 50000000U)
			below = 1;
		if (!g.ch[i].has_threshold)
			adaptive = 1;
		for (j = 0; j < i; j++) {
			uint32_t a = g.ch[i].hz;
			uint32_t b = g.ch[j].hz;
			uint32_t d = a > b ? a - b : b - a;

			if (d < 2000000U && d > 0)
				fprintf(stderr, "  note: %s and %s are within 2 MHz and could share one tune\n",
					g.ch[j].id, g.ch[i].id);
		}
	}
	fprintf(stderr, "one sweep is about %d ms before USB overhead\n",
		g.nchan * (g.settle_ms + g.dwell_ms));
	if (below)
		fprintf(stderr, "note: a channel is below 50 MHz. The Nano 3 can tune it. Sensitivity there is the weak end of the R820T2.\n");
	if (adaptive)
		fprintf(stderr, "adaptive floor is in use where threshold is omitted. A carrier that is already up looks idle until it drops. Set threshold between the idle and keyed dBFS.\n");

	ensure_dvb_blacklist();

	if (start_http() != 0)
		return 1;
	fprintf(stderr, "page    http://%s:%d/\n", g.bind_addr, g.port);
	fprintf(stderr, "status  http://%s:%d/status\n", g.bind_addr, g.port);
	if (g.status_path[0] != '\0')
		fprintf(stderr, "writing %s\n", g.status_path);
	if (g.token[0] != '\0')
		fprintf(stderr, "token required\n");
	fflush(stderr);

	run_scan();

	if (g_http_started) {
		pthread_join(g_http_thread, NULL);
		close(g_http_fd);
	}
	write_status_file();
	return 0;
}
