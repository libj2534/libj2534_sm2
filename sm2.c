/*
 * J2534 v04.04 PassThru driver for the Scanmatik SM2 PRO on Linux.
 *
 * Talks to the device through usbdevfs (vendor class 20a2:0001, bulk OUT 0x02 / IN 0x81).
 * Speaks the protocol of main firmware 0x1070 (Scanmatik software 2.21.32).
 * Raw CAN (CAN, CAN_PS, SW_CAN_PS) with filtering in the firmware, K-line
 * (ISO9141, ISO14230 and their _PS forms) with fast and five baud init, and J1850VPW.
 */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "j2534.h"

#define DRIVER_VERSION "SM2 Linux 0.2.0"
#define DEVICE_ID 1
#define CHAN_BASE 0x10
#define NCHAN 4
#define NCTRL 3
#define NFILT 64 /* firmware: 64 entries per controller section */
#define RXQ_MAX 16384
#define FW_MAIN 0x1070
#define EP_OUT 0x02
#define EP_IN 0x81
#define USB_MS 10000	 /* vendor: 10 s per bulk transfer */
#define MAX_FRAME 0x100e /* vendor: request frame limit set at open */
#define POLL_US 2000
#define SHUTTLE_MAX 250	 /* CAN frames asked for per 0x1C */
#define UART_WORDS 0x200 /* words asked for per 0x1D */
#define J1850_RX_MAX 256 /* records asked for per 0x1E */
#define KMSG_MAX 4128
#define J1850_MSG_MAX 4128

#define CMD_INFO 0x83
#define CMD_START 0x88
#define CMD_VBATT 0x20
#define CMD_CAN_SHUTTLE 0x1C
#define CMD_UART_SHUTTLE 0x1D
#define CMD_J1850_SHUTTLE 0x1E
#define CMD_FAST_INIT 0x10
#define CMD_FIVE_BAUD 0x04
#define CMD_CFG0 0x50 /* global (UART) + CAN controller 0 */
#define CMD_CFG1 0x51
#define CMD_CFG2 0x52
#define CMD_CLEAR 0x53

#define GLOBAL_LEN 0x78
#define UART_AT 0x11 /* UART block inside the 0x50 global bytes */
#define UART_LEN 27
#define J1850_AT 0x2C /* J1850 block inside the 0x50 global bytes */
#define J1850_LEN 0x2D
#define J1850_PINS 0x0200
#define J1850_REC 15
#define J1850_SEG 12 /* data bytes per record */
#define J1850_TX_MAX ((MAX_FRAME - 3) / J1850_REC)
#define SECTION_LEN 0xB8
#define FILTER_LEN 0x3B
#define REC_29BIT 0x20000000u /* id word bit in a frame record */
#define W_DATA 0x8000		  /* UART word: data byte */
#define W_END 0x1000		  /* UART word: end of message */
#define W_BREAK 0x4000		  /* UART word: break */
#define JF_ECHO 0x01		  /* J1850 record: our own transmitted frame */
#define JF_FIRST 0x02		  /* J1850 record: first, middle and last part of a frame over 12 bytes */
#define JF_MORE 0x04
#define JF_LAST 0x08

struct filter
{
	int used;
	uint32_t type, n;
	uint8_t mask[12], pattern[12];
	int ext29;
};

struct chan
{
	int used;
	uint32_t proto, flags, baud, pins;
	int ctrl; /* CAN: -1 until pins are assigned */
	uint8_t xcvr;
	int loopback, hs;
	uint32_t hs_rate;
	/* K-line, J2534 units: P* in 0.5 ms, the rest in ms */
	uint32_t p1max, p3min, p4min, tidle, tinil, twup, w[6], parity, databits, fbmod;
	uint8_t rx[KMSG_MAX]; /* K-line message or long J1850 frame being put together */
	size_t rxn;
	uint8_t seg; /* J1850: flags of the first record of that frame */
	struct timespec last;
	struct filter f[NFILT];
	PASSTHRU_MSG *q;
	size_t head, len;
};

/* one lock for the device and all state */
static struct
{
	pthread_mutex_t mu;
	pthread_cond_t rx;
	int fd, open, lost, stop;
	uint8_t info[0x4e];
	uint8_t hw;
	struct chan ch[NCHAN];
	struct chan *owner[NCTRL];
	struct chan *kline;
	struct chan *j1850;
	unsigned j1850_room; /* records the firmware takes, from the last 0x1E status block */
	pthread_t th;
	struct timespec t0;
	uint8_t buf[MAX_FRAME + 64];
} g = {.mu = PTHREAD_MUTEX_INITIALIZER, .rx = PTHREAD_COND_INITIALIZER, .fd = -1};

static __thread char last_err[80];

static void put16(uint8_t *p, uint32_t v)
{
	p[0] = v;
	p[1] = v >> 8;
}
static void put32(uint8_t *p, uint32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}
static uint16_t get16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t get32(const uint8_t *p) { return get16(p) | (uint32_t)get16(p + 2) << 16; }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint16_t ms16(uint32_t v, uint32_t max) { return v > max ? max : v; }
static uint16_t half_ms(uint32_t v, uint32_t max) { return ms16((v + 1) / 2, max); }

static int32_t fail(int32_t code, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(last_err, sizeof last_err, fmt, ap);
	va_end(ap);
	return code;
}

static uint32_t now_us(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint32_t)((t.tv_sec - g.t0.tv_sec) * 1000000 + (t.tv_nsec - g.t0.tv_nsec) / 1000);
}

static long since_ms(const struct timespec *a)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (t.tv_sec - a->tv_sec) * 1000 + (t.tv_nsec - a->tv_nsec) / 1000000;
}

static int bulk(unsigned ep, uint8_t *p, unsigned n)
{
	struct usbdevfs_bulktransfer bt = {.ep = ep, .len = n, .timeout = USB_MS, .data = p};
	int r = ioctl(g.fd, USBDEVFS_BULK, &bt);
	if (r < 0 && errno != ETIMEDOUT)
		g.lost = 1;
	return r;
}

/*
 * One request, one reply: [cmd][len16][cmd+lo+hi+0x55][payload].
 * The reply's first byte is a status. g.buf holds the reply payload after the call. g.mu held.
 */
static int32_t xact(uint8_t cmd, const uint8_t *p, unsigned n, unsigned *rn)
{
	uint8_t *b = g.buf;
	if (g.lost)
		return fail(ERR_DEVICE_NOT_CONNECTED, "SM2 lost");
	if (n > MAX_FRAME - 4)
		return fail(ERR_FAILED, "request 0x%02x too long", cmd);
	b[0] = cmd;
	put16(b + 1, n);
	b[3] = cmd + (n & 0xff) + (n >> 8) + 0x55;
	if (n && p != b + 4)
		memmove(b + 4, p, n);
	for (unsigned off = 0; off < n + 4;)
	{
		unsigned k = n + 4 - off > 4096 ? 4096 : n + 4 - off;
		int w = bulk(EP_OUT, b + off, k);
		if (w <= 0)
			return fail(g.lost ? ERR_DEVICE_NOT_CONNECTED : ERR_TIMEOUT, "USB write 0x%02x: %s", cmd, strerror(errno));
		off += w;
	}
	int r;
	do
	{
		r = bulk(EP_IN, b, 64);
		if (r < 0)
			return fail(g.lost ? ERR_DEVICE_NOT_CONNECTED : ERR_TIMEOUT, "USB read 0x%02x: %s", cmd, strerror(errno));
	} while (r < 4 || b[3] != (uint8_t)(b[0] + b[1] + b[2] + 0x55));
	unsigned len = get16(b + 1);
	if (len > MAX_FRAME - 4)
		return fail(ERR_FAILED, "reply to 0x%02x claims %u bytes", cmd, len);
	for (unsigned have = r - 4; have < len;)
	{
		unsigned k = len - have > 4096 ? 4096 : len - have;
		int m = bulk(EP_IN, b + 4 + have, k);
		if (m <= 0)
			return fail(g.lost ? ERR_DEVICE_NOT_CONNECTED : ERR_TIMEOUT, "USB read 0x%02x: %s", cmd, strerror(errno));
		have += m;
	}
	uint8_t st = b[0];
	memmove(b, b + 4, len);
	if (rn)
		*rn = len;
	if (st)
		return fail(ERR_FAILED, "SM2 refused command 0x%02x (status 0x%02x)", cmd, st);
	return STATUS_NOERROR;
}

/* type 2/3 resource rows (smj2534 2.21.32): pins -> controller and transceiver code */
static const struct
{
	uint32_t pins;
	int ctrl, sw;
	uint8_t xcvr;
} res[] = {
	{0x060E, 0, 0, 1},
	{0x0100, 0, 1, 3},
	{0x030B, 1, 0, 2},
	{0x0C0D, 1, 0, 6},
	{0x0D0C, 1, 0, 5},
};

static int is_can(uint32_t proto) { return proto == CAN || proto == CAN_PS || proto == SW_CAN_PS; }
static int is_kline(uint32_t proto) { return proto == ISO9141 || proto == ISO14230 || proto == ISO9141_PS || proto == ISO14230_PS; }
static int is_j1850(uint32_t proto) { return proto == J1850VPW; }

static unsigned section(uint8_t *s, int ctrl)
{
	const struct chan *c = g.owner[ctrl];
	memset(s, 0, SECTION_LEN);
	if (!c)
		return SECTION_LEN;
	s[0] = 1;
	s[1] = 2;
	s[2] = c->xcvr;
	put32(s + 4, c->hs ? c->hs_rate : c->baud);
	put32(s + 0x0E, 0x000A000A);
	unsigned n = 0;
	for (int i = 0; i < NFILT; i++)
	{
		const struct filter *f = &c->f[i];
		if (!f->used)
			continue;
		uint8_t *e = s + SECTION_LEN + n * FILTER_LEN;
		memset(e, 0, FILTER_LEN);
		uint32_t ide = f->ext29 ? 0x80000000u : 0;
		uint32_t idm = f->ext29 ? 0x1FFFFFFF : 0x7FF;
		put32(e, (be32(f->mask) & idm) | 0x80000000u);
		put32(e + 4, (be32(f->pattern) & idm) | ide);
		e[0x0A] = f->type == BLOCK_FILTER;
		n++;
	}
	s[0x0C] = n;
	return SECTION_LEN + n * FILTER_LEN;
}

/* UART block for ISO9141/14230 */
static void uart_block(uint8_t *b)
{
	const struct chan *c = g.kline;
	memset(b, 0, UART_LEN);
	if (!c)
		return;
	uint16_t p1 = half_ms(c->p1max, 0x1964), p3 = half_ms(c->p3min, 0x1964);
	b[0] = 1;
	put32(b + 1, c->baud);
	b[5] = b[6] = c->pins >> 8;
	b[7] = c->flags & ISO9141_K_LINE_ONLY ? 0 : c->pins & 0xff;
	b[8] = 3;
	put16(b + 9, half_ms(c->p4min, 1000));
	put16(b + 0x0B, p3 > p1 ? p3 : p1);
	b[0x0F] = c->databits == 1 ? 7 : 8;
	put16(b + 0x10, c->parity == 1 ? 0x10 : c->parity == 2 ? 0x20
														   : 0);
	put16(b + 0x12, 0x1964);
	put16(b + 0x14, 0x012C);
	put16(b + 0x16, p1);
}

/* J1850 block: mode 0x20 is VPW, 0x40 the 4x speed */
static void j1850_block(uint8_t *b)
{
	const struct chan *c = g.j1850;
	memset(b, 0, J1850_LEN);
	if (!c)
		return;
	b[0] = 1;
	b[1] = c->baud > 24000 ? 0x60 : 0x20;
	put16(b + 0x27, 10);
	put16(b + 0x29, 10);
}

/* Send the whole configuration: UART, J1850 and the three CAN controllers. g.mu held. */
static int32_t config(void)
{
	static uint8_t p[GLOBAL_LEN + SECTION_LEN + NFILT * FILTER_LEN];
	memset(p, 0, GLOBAL_LEN);
	uart_block(p + UART_AT);
	j1850_block(p + J1850_AT);
	int32_t rc = xact(CMD_CFG0, p, GLOBAL_LEN + section(p + GLOBAL_LEN, 0), NULL);
	if (!rc)
		rc = xact(CMD_CFG1, p, section(p, 1), NULL);
	if (!rc)
		rc = xact(CMD_CFG2, p, section(p, 2), NULL);
	return rc;
}

/* 0x53: bit 2c / 2c+1 are TX / RX of FIFO c; UART is FIFO 0, J1850 FIFO 1, CAN controller n FIFO n + 2 */
static int32_t fifo_clear(int fifo, int tx, int rx)
{
	uint8_t m[2];
	put16(m, (tx ? 1u << 2 * fifo : 0) | (rx ? 2u << 2 * fifo : 0));
	return xact(CMD_CLEAR, m, 2, NULL);
}

static PASSTHRU_MSG *push(struct chan *c, uint32_t status, const uint8_t *d, uint32_t n)
{
	if (c->len == RXQ_MAX)
		return NULL;
	PASSTHRU_MSG *m = &c->q[(c->head + c->len) % RXQ_MAX];
	m->ProtocolID = c->proto;
	m->RxStatus = status;
	m->TxFlags = 0;
	m->Timestamp = now_us();
	m->DataSize = n;
	m->ExtraDataIndex = n;
	memcpy(m->Data, d, n);
	c->len++;
	pthread_cond_broadcast(&g.rx);
	return m;
}

static int has_pass(const struct chan *c)
{
	for (int i = 0; i < NFILT; i++)
		if (c->f[i].used && c->f[i].type == PASS_FILTER)
			return 1;
	return 0;
}

/* K-line and J1850: the firmware filters CAN only, so match here */
static int passes(const struct chan *c, const uint8_t *d, uint32_t n)
{
	int pass = 0;
	for (int i = 0; i < NFILT; i++)
	{
		const struct filter *f = &c->f[i];
		if (!f->used || f->n > n)
			continue;
		int hit = 1;
		for (uint32_t k = 0; k < f->n && hit; k++)
			hit = (d[k] & f->mask[k]) == (f->pattern[k] & f->mask[k]);
		if (hit && f->type == BLOCK_FILTER)
			return 0;
		pass |= hit && f->type == PASS_FILTER;
	}
	return pass;
}

/* frames after the 0x14-byte status block of a 0x1C reply. g.mu held. */
static void can_rx(int ctrl, unsigned n)
{
	struct chan *c = g.owner[ctrl];
	for (unsigned off = 0x14; off + 16 <= n;)
	{
		const uint8_t *r = g.buf + off;
		uint32_t w0 = get32(r), id = get32(r + 4);
		unsigned dlc = w0 & 0xff;
		off += 16 * (((dlc + 7) >> 4) + 1);
		if (!c || !has_pass(c) || dlc > 8)
			continue;
		uint8_t d[12];
		/* bit 29 read as the 29-bit marker like on transmit, not bench-checked yet */
		int ext = (id & REC_29BIT) != 0;
		id &= ext ? 0x1FFFFFFF : 0x7FF;
		d[0] = id >> 24, d[1] = id >> 16, d[2] = id >> 8, d[3] = id;
		memcpy(d + 4, r + 8, dlc);
		push(c, ext ? CAN_29BIT_ID : 0, d, 4 + dlc);
	}
}

/* Transmit up to nf frames from msgs and pull received ones. g.mu held. */
static int32_t can_shuttle(int ctrl, const PASSTHRU_MSG *msgs, unsigned nf)
{
	static uint8_t p[3 + 256 * 16];
	p[0] = ctrl;
	put16(p + 1, SHUTTLE_MAX);
	for (unsigned i = 0; i < nf; i++)
	{
		const PASSTHRU_MSG *m = &msgs[i];
		uint8_t *r = p + 3 + 16 * i;
		unsigned dlc = m->DataSize - 4;
		uint32_t id = be32(m->Data);
		memset(r, 0, 16);
		put32(r, dlc);
		put32(r + 4, m->TxFlags & CAN_29BIT_ID ? (id & 0x1FFFFFFF) | REC_29BIT : id & 0x7FF);
		memcpy(r + 8, m->Data + 4, dlc);
	}
	unsigned n;
	int32_t rc = xact(CMD_CAN_SHUTTLE, p, 3 + 16 * nf, &n);
	if (!rc)
		can_rx(ctrl, n);
	return rc;
}

static int sum_ok(const uint8_t *d, size_t n)
{
	uint8_t s = 0;
	for (size_t i = 0; i + 1 < n; i++)
		s += d[i];
	return n >= 2 && s == d[n - 1];
}

/* A message the firmware closed with W_END. g.mu held. */
static void kline_msg(struct chan *c)
{
	size_t n = c->rxn;
	c->rxn = 0;
	if (!n)
		return;
	if (!(c->flags & ISO9141_NO_CHECKSUM))
	{
		if (!sum_ok(c->rx, n))
			return;
		n--;
	}
	if (passes(c, c->rx, n))
		push(c, 0, c->rx, n);
}

/* Send bytes on the UART (may be none) and take in what was received. g.mu held. */
static int32_t uart_shuttle(const uint8_t *tx, unsigned n)
{
	static uint8_t p[4 + 2 * KMSG_MAX];
	struct chan *c = g.kline;
	p[0] = 0;
	p[1] = 0;
	put16(p + 2, UART_WORDS);
	for (unsigned i = 0; i < n; i++)
		put16(p + 4 + 2 * i, W_DATA | tx[i]);
	unsigned rn;
	int32_t rc = xact(CMD_UART_SHUTTLE, p, 4 + 2 * n, &rn);
	if (rc || !c)
		return rc;
	if (rn > 0x14 || n)
		clock_gettime(CLOCK_MONOTONIC, &c->last);
	for (unsigned off = 0x14; off + 2 <= rn; off += 2)
	{
		uint16_t w = get16(g.buf + off);
		if (w & W_DATA)
		{
			if (c->rxn < sizeof c->rx)
				c->rx[c->rxn++] = w;
		}
		else if (w & W_END)
		{
			kline_msg(c);
		}
		else if (w & W_BREAK)
		{
			c->rxn = 0;
			push(c, RX_BREAK, NULL, 0);
		}
	}
	return rc;
}

/* A J1850 frame as the firmware hands it over. Its length leaves out the CRC (checked, it follows the
 * data in the record), like the vendor DLL; extra was 0 on every frame seen. g.mu held. */
static void j1850_msg(struct chan *c, uint8_t flags, const uint8_t *d, uint32_t n, uint32_t extra)
{
	int echo = flags & JF_ECHO;
	if (echo ? !c->loopback : !passes(c, d, n))
		return;
	PASSTHRU_MSG *m = push(c, echo ? TX_MSG_TYPE : 0, d, n);
	if (m)
		m->ExtraDataIndex = n > extra ? n - extra : 0;
}

/* Received record [flags][length][extra][12 data bytes]. g.mu held. */
static void j1850_rx(struct chan *c, const uint8_t *r)
{
	uint8_t f = r[0];
	unsigned n = r[1] > J1850_SEG ? J1850_SEG : r[1];
	if (!(f & (JF_FIRST | JF_MORE | JF_LAST)))
	{
		c->seg = 0;
		j1850_msg(c, f, r + 3, n, r[2]);
		return;
	}
	if (f & JF_FIRST)
	{
		c->seg = f;
		c->rxn = 0;
	}
	else if (!(c->seg & JF_FIRST) || ((c->seg ^ f) & JF_ECHO) || c->rxn + n > sizeof c->rx)
	{
		c->seg = 0;
		return;
	}
	memcpy(c->rx + c->rxn, r + 3, n);
	c->rxn += n;
	if (f & JF_LAST)
	{
		c->seg = 0;
		j1850_msg(c, f, c->rx, c->rxn, r[2]);
	}
}

/* Transmit record i of m: 12 data bytes each, the firmware adds the CRC */
static void j1850_rec(uint8_t *e, const PASSTHRU_MSG *m, unsigned i)
{
	uint32_t off = i * J1850_SEG, k = m->DataSize - off > J1850_SEG ? J1850_SEG : m->DataSize - off;
	memset(e, 0, J1850_REC);
	if (m->DataSize > J1850_SEG)
		e[0] = !off ? JF_FIRST : off + k < m->DataSize ? JF_MORE : JF_LAST;
	e[1] = k;
	memcpy(e + 3, m->Data + off, k);
}

/* Send records first..first+n-1 of m (may be none) and take in what was received. g.mu held. */
static int32_t j1850_shuttle(const PASSTHRU_MSG *m, unsigned first, unsigned n)
{
	static uint8_t p[3 + J1850_TX_MAX * J1850_REC];
	p[0] = n != 0;
	put16(p + 1, J1850_RX_MAX);
	for (unsigned i = 0; i < n; i++)
		j1850_rec(p + 3 + i * J1850_REC, m, first + i);
	unsigned rn;
	int32_t rc = xact(CMD_J1850_SHUTTLE, p, 3 + n * J1850_REC, &rn);
	if (rc || rn < 0x14)
		return rc;
	g.j1850_room = get16(g.buf + 0x10);
	for (unsigned off = 0x14; g.j1850 && off + J1850_REC <= rn; off += J1850_REC)
		j1850_rx(g.j1850, g.buf + off);
	return rc;
}

static void *rx_loop(void *arg)
{
	(void)arg;
	pthread_mutex_lock(&g.mu);
	while (!g.stop)
	{
		for (int i = 0; i < NCTRL && !g.lost; i++)
			if (g.owner[i])
				can_shuttle(i, NULL, 0);
		if (g.kline && !g.lost)
			uart_shuttle(NULL, 0);
		if (g.j1850 && !g.lost)
			j1850_shuttle(NULL, 0, 0);
		pthread_mutex_unlock(&g.mu);
		usleep(POLL_US);
		pthread_mutex_lock(&g.mu);
	}
	pthread_mutex_unlock(&g.mu);
	return NULL;
}

static const char *find_device(const char *name, char *path, size_t n)
{
	if (name && !strncmp(name, "/dev/", 5))
		return name;
	if ((name = getenv("SM2_DEVICE")))
		return name;
	DIR *d = opendir("/sys/bus/usb/devices");
	if (!d)
		return NULL;
	const char *found = NULL;
	struct dirent *e;
	while (!found && (e = readdir(d)))
	{
		char f[300], v[16] = "", pr[16] = "", bus[16] = "", dev[16] = "";
		const char *keys[] = {"idVendor", "idProduct", "busnum", "devnum"};
		char *vals[] = {v, pr, bus, dev};
		for (int i = 0; i < 4; i++)
		{
			snprintf(f, sizeof f, "/sys/bus/usb/devices/%s/%s", e->d_name, keys[i]);
			FILE *fp = fopen(f, "r");
			if (fp)
			{
				if (!fgets(vals[i], 16, fp))
					vals[i][0] = 0;
				fclose(fp);
			}
		}
		if (!strncmp(v, "20a2", 4) && !strncmp(pr, "0001", 4))
		{
			snprintf(path, n, "/dev/bus/usb/%03d/%03d", atoi(bus), atoi(dev));
			found = path;
		}
	}
	closedir(d);
	return found;
}

static void dev_close(void) /* g.mu held */
{
	if (g.fd < 0)
		return;
	if (!g.lost)
	{
		memset(g.owner, 0, sizeof g.owner);
		g.kline = g.j1850 = NULL;
		config();
	}
	unsigned intf = 0;
	ioctl(g.fd, USBDEVFS_RELEASEINTERFACE, &intf);
	close(g.fd);
	g.fd = -1;
}

J2534_API int32_t PassThruOpen(void *pName, uint32_t *pDeviceID)
{
	char path[64];
	if (!pDeviceID)
		return fail(ERR_NULL_PARAMETER, "pDeviceID is NULL");
	pthread_mutex_lock(&g.mu);
	int32_t rc = STATUS_NOERROR;
	if (g.open)
	{
		rc = fail(ERR_DEVICE_IN_USE, "SM2 already open");
		goto out;
	}
	const char *dev = find_device(pName, path, sizeof path);
	if (!dev)
	{
		rc = fail(ERR_DEVICE_NOT_CONNECTED, "no SM2 (20a2:0001) found");
		goto out;
	}
	g.fd = open(dev, O_RDWR | O_CLOEXEC);
	unsigned intf = 0;
	if (g.fd < 0 || ioctl(g.fd, USBDEVFS_CLAIMINTERFACE, &intf) < 0)
	{
		rc = fail(errno == EBUSY ? ERR_DEVICE_IN_USE : ERR_DEVICE_NOT_CONNECTED, "%s: %s", dev, strerror(errno));
		if (g.fd >= 0)
			close(g.fd);
		g.fd = -1;
		goto out;
	}
	g.lost = 0;
	clock_gettime(CLOCK_MONOTONIC, &g.t0);
	unsigned n;
	if ((rc = xact(CMD_INFO, NULL, 0, &n)))
		goto bad;
	if (n < 0x11)
	{
		rc = fail(ERR_FAILED, "short device info (%u bytes)", n);
		goto bad;
	}
	memset(g.info, 0, sizeof g.info);
	memcpy(g.info, g.buf, n < sizeof g.info ? n : sizeof g.info);
	g.hw = g.info[0x10] ? g.info[0x10] : 1;
	if (get32(g.info + 0x0C) != FW_MAIN)
	{
		rc = fail(ERR_FAILED, "SM2 runs main firmware 0x%x, this driver speaks 0x%x (Scanmatik 2.21.32)", get32(g.info + 0x0C), FW_MAIN);
		goto bad;
	}
	if (g.hw != 2 && g.hw != 3)
	{
		rc = fail(ERR_FAILED, "SM2 hardware type %u, this driver knows the pin table of types 2 and 3", g.hw);
		goto bad;
	}
	rc = xact(CMD_START, NULL, 0, NULL);
	if (rc && g.lost)
		goto bad;
	memset(g.owner, 0, sizeof g.owner);
	g.kline = g.j1850 = NULL;
	if ((rc = config()))
		goto bad;
	g.stop = 0;
	if (pthread_create(&g.th, NULL, rx_loop, NULL))
	{
		rc = fail(ERR_FAILED, "no receive thread");
		goto bad;
	}
	g.open = 1;
	*pDeviceID = DEVICE_ID;
	goto out;
bad:
	dev_close();
out:
	pthread_mutex_unlock(&g.mu);
	return rc;
}

static void chan_free(struct chan *c) /* g.mu held */
{
	int changed = 0;
	if (c->ctrl >= 0 && g.owner[c->ctrl] == c)
	{
		g.owner[c->ctrl] = NULL;
		changed = 1;
	}
	if (g.kline == c)
	{
		g.kline = NULL;
		changed = 1;
	}
	if (g.j1850 == c)
	{
		fifo_clear(1, 1, 0);
		g.j1850 = NULL;
		changed = 1;
	}
	if (changed)
		config();
	free(c->q);
	memset(c, 0, sizeof *c);
}

J2534_API int32_t PassThruClose(uint32_t DeviceID)
{
	pthread_mutex_lock(&g.mu);
	if (!g.open || DeviceID != DEVICE_ID)
	{
		pthread_mutex_unlock(&g.mu);
		return fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
	}
	g.stop = 1;
	pthread_mutex_unlock(&g.mu);
	pthread_join(g.th, NULL);
	pthread_mutex_lock(&g.mu);
	for (int i = 0; i < NCHAN; i++)
		if (g.ch[i].used)
			chan_free(&g.ch[i]);
	dev_close();
	g.open = 0;
	pthread_cond_broadcast(&g.rx);
	pthread_mutex_unlock(&g.mu);
	return STATUS_NOERROR;
}

static struct chan *chan_get(uint32_t id, int32_t *rc) /* g.mu held */
{
	struct chan *c = id >= CHAN_BASE && id < CHAN_BASE + NCHAN ? &g.ch[id - CHAN_BASE] : NULL;
	if (!g.open)
	{
		*rc = fail(ERR_DEVICE_NOT_CONNECTED, "device not open");
		return NULL;
	}
	if (!c || !c->used)
	{
		*rc = fail(ERR_INVALID_CHANNEL_ID, "invalid ChannelID %u", id);
		return NULL;
	}
	if (g.lost)
	{
		*rc = fail(ERR_DEVICE_NOT_CONNECTED, "SM2 lost");
		return NULL;
	}
	return c;
}

static int32_t assign_can(struct chan *c, uint32_t pins) /* g.mu held */
{
	int r = -1;
	for (size_t i = 0; i < sizeof res / sizeof res[0]; i++)
		if (res[i].pins == pins && res[i].sw == (c->proto == SW_CAN_PS))
			r = i;
	if (r < 0 || (c->proto == CAN && pins != 0x060E))
		return fail(ERR_PIN_INVALID, "pins 0x%04x not available for this protocol", pins);
	if (c->ctrl >= 0)
		return fail(ERR_PIN_INVALID, "Specified channel pins already assigned");
	if (g.owner[res[r].ctrl])
		return fail(ERR_CHANNEL_IN_USE, "pins 0x%04x share their CAN controller with an open channel", pins);
	c->ctrl = res[r].ctrl;
	c->xcvr = res[r].xcvr;
	c->pins = pins;
	g.owner[c->ctrl] = c;
	int32_t rc = config();
	if (!rc)
		rc = fifo_clear(c->ctrl + 2, 1, 1);
	if (rc)
	{
		g.owner[c->ctrl] = NULL;
		c->ctrl = -1;
		c->pins = 0;
		config();
	}
	return rc;
}

static int kpin_ok(uint32_t p) { return p >= 1 && p <= 15 && p != 4 && p != 5; }

static int kline_on(uint32_t pins, uint32_t flags, uint32_t pin)
{
	return (pins >> 8 & 0xff) == pin || (!(flags & ISO9141_K_LINE_ONLY) && (pins & 0xff) == pin);
}

/* K on pins >> 8, L on pins & 0xff (0 = none). g.mu held. */
static int32_t assign_kline(struct chan *c, uint32_t pins)
{
	uint32_t k = pins >> 8 & 0xff, l = pins & 0xff;
	if ((pins & ~0xffffu) || !kpin_ok(k) || (l && (!kpin_ok(l) || l == k)))
		return fail(ERR_PIN_INVALID, "pins 0x%04x not available for K-line", pins);
	if (g.kline && g.kline != c)
		return fail(ERR_CHANNEL_IN_USE, "the K-line UART is used by another channel");
	if (c->pins)
		return fail(ERR_PIN_INVALID, "Specified channel pins already assigned");
	if (g.j1850 && kline_on(pins, c->flags, J1850_PINS >> 8))
		return fail(ERR_PIN_INVALID, "Another channel is already using these pins");
	c->pins = pins;
	g.kline = c;
	int32_t rc = config();
	if (!rc)
		rc = fifo_clear(0, 1, 1);
	if (rc)
	{
		g.kline = NULL;
		c->pins = 0;
		config();
	}
	return rc;
}

static int32_t assign_j1850(struct chan *c) /* g.mu held */
{
	if (g.kline && kline_on(g.kline->pins, g.kline->flags, J1850_PINS >> 8))
		return fail(ERR_PIN_INVALID, "Another channel is already using these pins");
	c->pins = J1850_PINS;
	g.j1850 = c;
	g.j1850_room = 0;
	int32_t rc = config();
	if (!rc)
		rc = fifo_clear(1, 1, 1);
	if (!rc)
		rc = j1850_shuttle(NULL, 0, 0);
	if (rc)
	{
		g.j1850 = NULL;
		c->pins = 0;
		config();
	}
	return rc;
}

static int can_baud_ok(uint32_t b)
{
	static const uint32_t ok[] = {33300, 33333, 83300, 83333, 95238, 125000, 250000, 500000, 1000000};
	for (size_t i = 0; i < sizeof ok / sizeof ok[0]; i++)
		if (b == ok[i])
			return 1;
	return 0;
}

static int baud_ok(const struct chan *c, uint32_t b)
{
	if (is_j1850(c->proto))
		return b >= 10000 && b <= 42000;
	return is_can(c->proto) ? can_baud_ok(b) : b >= 300 && b <= 250000;
}

J2534_API int32_t PassThruConnect(uint32_t DeviceID, uint32_t ProtocolID, uint32_t Flags, uint32_t BaudRate, uint32_t *pChannelID)
{
	if (!pChannelID)
		return fail(ERR_NULL_PARAMETER, "pChannelID is NULL");
	pthread_mutex_lock(&g.mu);
	int32_t rc = STATUS_NOERROR;
	struct chan *c = NULL;
	if (!g.open || DeviceID != DEVICE_ID)
	{
		rc = fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
		goto out;
	}
	int kl = is_kline(ProtocolID), jv = is_j1850(ProtocolID);
	if (!is_can(ProtocolID) && !kl && !jv)
	{
		rc = fail(ERR_INVALID_PROTOCOL_ID, "protocol 0x%x not supported", ProtocolID);
		goto out;
	}
	if (Flags & ~(kl ? ISO9141_NO_CHECKSUM | ISO9141_K_LINE_ONLY : jv ? 0 : CAN_29BIT_ID | CAN_ID_BOTH))
	{
		rc = fail(ERR_INVALID_FLAGS, "flags 0x%x", Flags);
		goto out;
	}
	if (kl && g.kline)
	{
		rc = fail(ERR_CHANNEL_IN_USE, "the K-line UART is used by another channel");
		goto out;
	}
	if (jv && g.j1850)
	{
		rc = fail(ERR_CHANNEL_IN_USE, "the J1850 controller is used by another channel");
		goto out;
	}
	for (int i = 0; i < NCHAN && !c; i++)
		if (!g.ch[i].used)
			c = &g.ch[i];
	if (!c)
	{
		rc = fail(ERR_EXCEEDED_LIMIT, "too many channels");
		goto out;
	}
	memset(c, 0, sizeof *c);
	c->proto = ProtocolID;
	if (!baud_ok(c, BaudRate))
	{
		rc = fail(ERR_INVALID_BAUDRATE, "Invalid Data Rate specified");
		goto out;
	}
	c->q = calloc(RXQ_MAX, sizeof *c->q);
	if (!c->q)
	{
		rc = fail(ERR_FAILED, "Failed to allocate memory for Channel object");
		goto out;
	}
	c->used = 1;
	c->flags = Flags;
	c->baud = BaudRate;
	c->hs_rate = 83333;
	c->ctrl = -1;
	/* J2534-1 defaults */
	c->p1max = 40, c->p3min = 110, c->p4min = 10;
	c->tidle = 300, c->tinil = 25, c->twup = 50;
	uint32_t w[6] = {300, 300, 20, 20, 50, 300};
	memcpy(c->w, w, sizeof w);
	if (ProtocolID == CAN)
		rc = assign_can(c, 0x060E);
	else if (ProtocolID == ISO9141 || ProtocolID == ISO14230)
		rc = assign_kline(c, 0x070F);
	else if (jv)
		rc = assign_j1850(c);
	if (rc)
	{
		free(c->q);
		memset(c, 0, sizeof *c);
		goto out;
	}
	*pChannelID = CHAN_BASE + (c - g.ch);
out:
	pthread_mutex_unlock(&g.mu);
	return rc;
}

J2534_API int32_t PassThruDisconnect(uint32_t ChannelID)
{
	int32_t rc = STATUS_NOERROR;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (c)
		chan_free(c);
	pthread_cond_broadcast(&g.rx);
	pthread_mutex_unlock(&g.mu);
	return rc;
}

static uint32_t drain(struct chan *c, PASSTHRU_MSG *out, uint32_t want)
{
	uint32_t got = 0;
	while (got < want && c->len)
	{
		out[got++] = c->q[c->head];
		c->head = (c->head + 1) % RXQ_MAX;
		c->len--;
	}
	return got;
}

J2534_API int32_t PassThruReadMsgs(uint32_t ChannelID, PASSTHRU_MSG *pMsg, uint32_t *pNumMsgs, uint32_t Timeout)
{
	if (!pMsg || !pNumMsgs)
		return fail(ERR_NULL_PARAMETER, "NULL parameter");
	int32_t rc = STATUS_NOERROR;
	uint32_t want = *pNumMsgs, got = 0;
	struct timespec dl;
	clock_gettime(CLOCK_REALTIME, &dl);
	dl.tv_sec += Timeout / 1000;
	dl.tv_nsec += (long)(Timeout % 1000) * 1000000;
	if (dl.tv_nsec >= 1000000000)
	{
		dl.tv_sec++;
		dl.tv_nsec -= 1000000000;
	}
	pthread_mutex_lock(&g.mu);
	for (;;)
	{
		struct chan *c = chan_get(ChannelID, &rc);
		if (!c)
			break;
		got += drain(c, pMsg + got, want - got);
		if (got == want || !Timeout)
			break;
		if (pthread_cond_timedwait(&g.rx, &g.mu, &dl) == ETIMEDOUT)
		{
			if ((c = chan_get(ChannelID, &rc)))
				got += drain(c, pMsg + got, want - got);
			break;
		}
	}
	pthread_mutex_unlock(&g.mu);
	*pNumMsgs = got;
	if (rc)
		return rc;
	if (!got)
		return fail(Timeout ? ERR_TIMEOUT : ERR_BUFFER_EMPTY, "no messages");
	if (got < want && Timeout)
		return fail(ERR_TIMEOUT, "%u of %u messages", got, want);
	return STATUS_NOERROR;
}

static int32_t msg_check(const struct chan *c, const PASSTHRU_MSG *m)
{
	if (m->ProtocolID != c->proto)
		return fail(ERR_MSG_PROTOCOL_ID, "message ProtocolID 0x%x on a 0x%x channel", m->ProtocolID, c->proto);
	if (!is_can(c->proto))
	{
		if (!m->DataSize || m->DataSize > (is_kline(c->proto) ? KMSG_MAX - 1 : J1850_MSG_MAX))
			return fail(ERR_INVALID_MSG, "Invalid DataLen");
		return STATUS_NOERROR;
	}
	if (m->DataSize < 4 || m->DataSize > 12)
		return fail(ERR_INVALID_MSG, "Invalid DataLen, message too long");
	int ext = (m->TxFlags & CAN_29BIT_ID) != 0;
	if (!(c->flags & CAN_ID_BOTH) && ext != ((c->flags & CAN_29BIT_ID) != 0))
		return fail(ERR_INVALID_MSG, ext ? "Channel opened for 11-bit-only, can not send a 29-bit message" : "Channel opened for 29-bit-only, can not send an 11-bit message");
	uint32_t id = be32(m->Data);
	if (id > (ext ? 0x1FFFFFFFu : 0x7FFu))
		return fail(ERR_INVALID_MSG, ext ? "Data[0:3] must be 0x00000000..0x1FFFFFFF for a 29-bit CAN channel" : "Data[0:3] must be 0x00000000..0x000007FF for an 11-bit CAN channel");
	if (m->TxFlags & SW_CAN_HV_TX)
		return fail(ERR_NOT_SUPPORTED, "SW_CAN_HV_TX not supported yet");
	return STATUS_NOERROR;
}

/* One K-line message: wait out P3_MIN after the last bus activity, add the checksum, send. g.mu held. */
static int32_t kline_write(struct chan *c, const PASSTHRU_MSG *m)
{
	static uint8_t b[KMSG_MAX];
	long gap = (c->p3min + 1) / 2;
	/* on a bus that never goes quiet for P3_MIN, send after one more second anyway */
	for (int waited = 0; since_ms(&c->last) < gap && waited < gap + 1000; waited++)
	{
		pthread_mutex_unlock(&g.mu);
		usleep(1000);
		pthread_mutex_lock(&g.mu);
		if (g.lost || g.kline != c)
			return fail(ERR_DEVICE_NOT_CONNECTED, "channel gone");
	}
	uint32_t n = m->DataSize;
	memcpy(b, m->Data, n);
	if (!(c->flags & ISO9141_NO_CHECKSUM))
	{
		uint8_t s = 0;
		for (uint32_t i = 0; i < n; i++)
			s += b[i];
		b[n++] = s;
	}
	return uart_shuttle(b, n);
}

/* One J1850 message, as many records as the firmware has room for per 0x1E. g.mu held. */
static int32_t j1850_write(struct chan *c, const PASSTHRU_MSG *m)
{
	unsigned nr = (m->DataSize + J1850_SEG - 1) / J1850_SEG;
	for (unsigned i = 0, waited = 0; i < nr;)
	{
		unsigned k = nr - i;
		if (k > g.j1850_room)
			k = g.j1850_room;
		if (k > J1850_TX_MAX)
			k = J1850_TX_MAX;
		if (k)
		{
			int32_t rc = j1850_shuttle(m, i, k);
			if (rc)
				return rc;
			i += k;
			waited = 0;
			continue;
		}
		/* the receive thread's shuttles bring the room back */
		if (waited++ > 2000)
			return fail(ERR_TIMEOUT, "J1850 transmit queue stays full");
		pthread_mutex_unlock(&g.mu);
		usleep(1000);
		pthread_mutex_lock(&g.mu);
		if (g.lost || g.j1850 != c)
			return fail(ERR_DEVICE_NOT_CONNECTED, "channel gone");
	}
	return STATUS_NOERROR;
}

J2534_API int32_t PassThruWriteMsgs(uint32_t ChannelID, PASSTHRU_MSG *pMsg, uint32_t *pNumMsgs, uint32_t Timeout)
{
	(void)Timeout;
	if (!pMsg || !pNumMsgs)
		return fail(ERR_NULL_PARAMETER, "NULL parameter");
	int32_t rc = STATUS_NOERROR;
	uint32_t want = *pNumMsgs, sent = 0;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (c && ((is_can(c->proto) && c->ctrl < 0) || (is_kline(c->proto) && g.kline != c)))
		rc = fail(ERR_PIN_INVALID, "J1962_PINS not set");
	for (uint32_t i = 0; c && !rc && i < want; i++)
		rc = msg_check(c, &pMsg[i]);
	while (c && !rc && sent < want)
	{
		unsigned k = 1;
		if (is_can(c->proto))
		{
			k = want - sent > 64 ? 64 : want - sent;
			rc = can_shuttle(c->ctrl, pMsg + sent, k);
		}
		else if (is_j1850(c->proto))
		{
			rc = j1850_write(c, pMsg + sent);
		}
		else
		{
			rc = kline_write(c, pMsg + sent);
		}
		if (rc)
			break;
		/* J1850 loopback is the firmware's echo, see j1850_msg */
		for (unsigned i = 0; c->loopback && !is_j1850(c->proto) && i < k; i++)
			push(c, TX_MSG_TYPE | (pMsg[sent + i].TxFlags & CAN_29BIT_ID), pMsg[sent + i].Data, pMsg[sent + i].DataSize);
		sent += k;
	}
	pthread_mutex_unlock(&g.mu);
	*pNumMsgs = sent;
	return rc;
}

J2534_API int32_t PassThruStartPeriodicMsg(uint32_t ChannelID, PASSTHRU_MSG *pMsg, uint32_t *pMsgID, uint32_t TimeInterval)
{
	(void)ChannelID, (void)pMsg, (void)pMsgID, (void)TimeInterval;
	return fail(ERR_NOT_SUPPORTED, "periodic messages not supported yet");
}

J2534_API int32_t PassThruStopPeriodicMsg(uint32_t ChannelID, uint32_t MsgID)
{
	(void)ChannelID, (void)MsgID;
	return fail(ERR_INVALID_MSG_ID, "no periodic messages");
}

J2534_API int32_t PassThruStartMsgFilter(uint32_t ChannelID, uint32_t FilterType, PASSTHRU_MSG *pMaskMsg, PASSTHRU_MSG *pPatternMsg, PASSTHRU_MSG *pFlowControlMsg, uint32_t *pFilterID)
{
	if (!pMaskMsg || !pPatternMsg || !pFilterID)
		return fail(ERR_NULL_PARAMETER, "NULL parameter");
	if (FilterType != PASS_FILTER && FilterType != BLOCK_FILTER)
		return fail(FilterType == FLOW_CONTROL_FILTER ? ERR_INVALID_MSG : ERR_FAILED, "filter type %u not valid on this channel", FilterType);
	(void)pFlowControlMsg;
	int32_t rc = STATUS_NOERROR;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (!c)
		goto out;
	uint32_t n = pMaskMsg->DataSize;
	int can = is_can(c->proto);
	if (n != pPatternMsg->DataSize || n > 12 || (can && n < 4) || (!can && n < 1))
	{
		rc = fail(ERR_INVALID_MSG, "mask/pattern DataSize %u/%u", pMaskMsg->DataSize, pPatternMsg->DataSize);
		goto out;
	}
	/* the firmware compares the CAN id only */
	for (uint32_t i = 4; can && i < n; i++)
		if (pMaskMsg->Data[i])
		{
			rc = fail(ERR_NOT_SUPPORTED, "filter masks over data bytes not supported on CAN");
			goto out;
		}
	int slot = -1;
	for (int i = 0; i < NFILT && slot < 0; i++)
		if (!c->f[i].used)
			slot = i;
	if (slot < 0)
	{
		rc = fail(ERR_EXCEEDED_LIMIT, "Failed to start new filter, exceeded limit");
		goto out;
	}
	struct filter *f = &c->f[slot];
	memset(f, 0, sizeof *f);
	f->used = 1;
	f->type = FilterType;
	f->n = n;
	memcpy(f->mask, pMaskMsg->Data, n);
	memcpy(f->pattern, pPatternMsg->Data, n);
	f->ext29 = (pPatternMsg->TxFlags & CAN_29BIT_ID) != 0;
	if (can && c->ctrl >= 0 && (rc = config()))
	{
		f->used = 0;
		goto out;
	}
	*pFilterID = slot;
out:
	pthread_mutex_unlock(&g.mu);
	return rc;
}

J2534_API int32_t PassThruStopMsgFilter(uint32_t ChannelID, uint32_t FilterID)
{
	int32_t rc = STATUS_NOERROR;
	pthread_mutex_lock(&g.mu);
	struct chan *c = chan_get(ChannelID, &rc);
	if (c && (FilterID >= NFILT || !c->f[FilterID].used))
		rc = fail(ERR_INVALID_FILTER_ID, "invalid FilterID %u", FilterID);
	else if (c)
	{
		c->f[FilterID].used = 0;
		if (is_can(c->proto) && c->ctrl >= 0)
			rc = config();
	}
	pthread_mutex_unlock(&g.mu);
	return rc;
}

J2534_API int32_t PassThruSetProgrammingVoltage(uint32_t DeviceID, uint32_t PinNumber, uint32_t Voltage)
{
	(void)DeviceID, (void)PinNumber, (void)Voltage;
	return fail(ERR_NOT_SUPPORTED, "programming voltage not supported yet");
}

J2534_API int32_t PassThruReadVersion(uint32_t DeviceID, char *pFirmwareVersion, char *pDllVersion, char *pApiVersion)
{
	if (!pFirmwareVersion || !pDllVersion || !pApiVersion)
		return fail(ERR_NULL_PARAMETER, "NULL parameter");
	pthread_mutex_lock(&g.mu);
	int ok = g.open && DeviceID == DEVICE_ID;
	if (ok)
		snprintf(pFirmwareVersion, 80, "main %04X, hw type %u, serial %X", get32(g.info + 0x0C), g.hw, get32(g.info));
	pthread_mutex_unlock(&g.mu);
	if (!ok)
		return fail(ERR_INVALID_DEVICE_ID, "invalid DeviceID %u", DeviceID);
	snprintf(pDllVersion, 80, "%s", DRIVER_VERSION);
	snprintf(pApiVersion, 80, "04.04");
	return STATUS_NOERROR;
}

J2534_API int32_t PassThruGetLastError(char *pErrorDescription)
{
	if (!pErrorDescription)
		return ERR_NULL_PARAMETER;
	snprintf(pErrorDescription, 80, "%s", last_err);
	return STATUS_NOERROR;
}

static uint32_t *kparam(struct chan *c, uint32_t p)
{
	switch (p)
	{
	case P1_MAX:
		return &c->p1max;
	case P3_MIN:
		return &c->p3min;
	case P4_MIN:
		return &c->p4min;
	case TIDLE:
		return &c->tidle;
	case TINIL:
		return &c->tinil;
	case TWUP:
		return &c->twup;
	case W0:
		return &c->w[0];
	case W1:
		return &c->w[1];
	case W2:
		return &c->w[2];
	case W3:
		return &c->w[3];
	case W4:
		return &c->w[4];
	case W5:
		return &c->w[5];
	case PARITY:
		return &c->parity;
	case DATA_BITS:
		return &c->databits;
	case FIVE_BAUD_MOD:
		return &c->fbmod;
	}
	return NULL;
}

static int32_t set_param(struct chan *c, uint32_t p, uint32_t v) /* g.mu held */
{
	int live = is_can(c->proto) ? c->ctrl >= 0 : is_kline(c->proto) ? g.kline == c : g.j1850 == c;
	switch (p)
	{
	case DATA_RATE:
		if (!baud_ok(c, v))
			return fail(ERR_INVALID_BAUDRATE, "Invalid Data Rate specified");
		c->baud = v;
		return live ? config() : STATUS_NOERROR;
	case LOOPBACK:
		if (v > 1)
			return fail(ERR_INVALID_IOCTL_VALUE, "LOOPBACK %u", v);
		c->loopback = v;
		return STATUS_NOERROR;
	case J1962_PINS:
		if (c->proto == CAN || c->proto == ISO9141 || c->proto == ISO14230 || is_j1850(c->proto))
			return fail(ERR_NOT_SUPPORTED, "J1962_PINS is for _PS protocols");
		return is_can(c->proto) ? assign_can(c, v) : assign_kline(c, v);
	}
	if (is_can(c->proto))
	{
		switch (p)
		{
		case SW_CAN_HS_DATA_RATE:
			if (c->proto != SW_CAN_PS)
				return fail(ERR_NOT_SUPPORTED, "SW_CAN_HS_DATA_RATE on a non SW-CAN channel");
			c->hs_rate = v;
			return c->hs && live ? config() : STATUS_NOERROR;
		case CAN_MIXED_FORMAT:
		case SW_CAN_SPEEDCHANGE_ENABLE:
		case SW_CAN_RES_SWITCH:
			return STATUS_NOERROR;
		}
		return fail(ERR_NOT_SUPPORTED, "parameter 0x%x not supported", p);
	}
	uint32_t *slot = is_kline(c->proto) ? kparam(c, p) : NULL;
	if (!slot)
		return fail(ERR_NOT_SUPPORTED, "parameter 0x%x not supported", p);
	if ((p == PARITY && v > 2) || (p == DATA_BITS && v > 1) || (p == FIVE_BAUD_MOD && v > 3) || v > 0xffff)
		return fail(ERR_INVALID_IOCTL_VALUE, "parameter 0x%x value %u", p, v);
	*slot = v;
	return live && (p == P1_MAX || p == P3_MIN || p == P4_MIN || p == PARITY || p == DATA_BITS) ? config() : STATUS_NOERROR;
}

static int32_t get_param(struct chan *c, uint32_t p, uint32_t *v)
{
	switch (p)
	{
	case DATA_RATE:
		*v = c->baud;
		return STATUS_NOERROR;
	case LOOPBACK:
		*v = c->loopback;
		return STATUS_NOERROR;
	case J1962_PINS:
		*v = c->pins;
		return STATUS_NOERROR;
	}
	if (is_can(c->proto) && p == SW_CAN_HS_DATA_RATE)
	{
		*v = c->hs_rate;
		return STATUS_NOERROR;
	}
	uint32_t *slot = is_kline(c->proto) ? kparam(c, p) : NULL;
	if (!slot)
		return fail(ERR_NOT_SUPPORTED, "parameter 0x%x not supported", p);
	*v = *slot;
	return STATUS_NOERROR;
}

/* FAST_INIT: 0x10 with TIDLE/TINIL/TWUP, the response comes back in the reply. g.mu held. */
static int32_t fast_init(struct chan *c, const PASSTHRU_MSG *in, PASSTHRU_MSG *out)
{
	static uint8_t p[8 + KMSG_MAX];
	if (!in)
		return fail(ERR_NULL_PARAMETER, "pInput is NULL");
	if (!in->DataSize || in->DataSize > KMSG_MAX - 9)
		return fail(ERR_INVALID_MSG, "Invalid DataLen");
	put16(p, ms16(c->tidle, 0x1964));
	put16(p + 2, ms16(c->tinil, 0x1964));
	put16(p + 4, ms16(c->twup, 0x1964));
	put16(p + 6, out ? 0x1020 : 0);
	uint32_t n = in->DataSize;
	memcpy(p + 8, in->Data, n);
	if (!(c->flags & ISO9141_NO_CHECKSUM))
	{
		uint8_t s = 0;
		for (uint32_t i = 0; i < n; i++)
			s += p[8 + i];
		p[8 + n++] = s;
	}
	c->rxn = 0;
	unsigned rn;
	int32_t rc = xact(CMD_FAST_INIT, p, 8 + n, &rn);
	clock_gettime(CLOCK_MONOTONIC, &c->last);
	if (rc)
		return rc;
	if (!out)
		return STATUS_NOERROR;
	if (!rn)
		return fail(ERR_TIMEOUT, "no answer to the fast init");
	if (!(c->flags & ISO9141_NO_CHECKSUM))
	{
		if (!sum_ok(g.buf, rn))
			return fail(ERR_FAILED, "fast init answer with a bad checksum");
		rn--;
	}
	memset(out, 0, sizeof *out);
	out->ProtocolID = c->proto;
	out->Timestamp = now_us();
	out->DataSize = out->ExtraDataIndex = rn;
	memcpy(out->Data, g.buf, rn);
	return STATUS_NOERROR;
}

/* FIVE_BAUD_INIT: 0x04, the key bytes come back in the reply. g.mu held. */
static int32_t five_baud(struct chan *c, const SBYTE_ARRAY *in, SBYTE_ARRAY *out)
{
	uint8_t p[0x13] = {0};
	if (!in || !out || !in->BytePtr || !out->BytePtr)
		return fail(ERR_NULL_PARAMETER, "NULL parameter");
	if (in->NumOfBytes != 1)
		return fail(ERR_INVALID_MSG, "FIVE_BAUD_INIT takes one address byte");
	put32(p, c->fbmod == 2 || c->fbmod == 3 ? 4 : 0);
	p[4] = in->BytePtr[0];
	p[5] = 8;
	p[6] = c->fbmod == 1 || c->fbmod == 3 ? 0 : 1;
	const uint32_t t[6] = {c->w[0], c->w[1], c->w[2], c->w[3], 25, c->w[4]};
	for (int i = 0; i < 6; i++)
		put16(p + 7 + 2 * i, ms16(t[i], 0x1964));
	c->rxn = 0;
	unsigned rn;
	int32_t rc = xact(CMD_FIVE_BAUD, p, sizeof p, &rn);
	clock_gettime(CLOCK_MONOTONIC, &c->last);
	if (rc)
		return rc;
	if (rn < 2)
		return fail(ERR_TIMEOUT, "no key bytes (%u byte reply)", rn);
	uint32_t k = out->NumOfBytes < 2 ? out->NumOfBytes : 2;
	memcpy(out->BytePtr, g.buf, k);
	out->NumOfBytes = k;
	return STATUS_NOERROR;
}

J2534_API int32_t PassThruIoctl(uint32_t ChannelID, uint32_t IoctlID, void *pInput, void *pOutput)
{
	int32_t rc = STATUS_NOERROR;
	pthread_mutex_lock(&g.mu);
	if (IoctlID == READ_VBATT)
	{
		unsigned n;
		if (!pOutput)
			rc = fail(ERR_NULL_PARAMETER, "pOutput is NULL");
		else if (!g.open)
			rc = fail(ERR_DEVICE_NOT_CONNECTED, "device not open");
		else if (!(rc = xact(CMD_VBATT, NULL, 0, &n)))
			*(uint32_t *)pOutput = n >= 2 ? get16(g.buf) : 0;
		goto out;
	}
	struct chan *c = chan_get(ChannelID, &rc);
	if (!c)
		goto out;
	int kl = is_kline(c->proto), jv = is_j1850(c->proto);
	int live = kl ? g.kline == c : jv ? g.j1850 == c : c->ctrl >= 0;
	int fifo = kl ? 0 : jv ? 1 : c->ctrl + 2;
	SCONFIG_LIST *l = pInput;
	switch (IoctlID)
	{
	case GET_CONFIG:
	case SET_CONFIG:
		if (!l || (l->NumOfParams && !l->ConfigPtr))
		{
			rc = fail(ERR_NULL_PARAMETER, "NULL SCONFIG_LIST");
			break;
		}
		for (uint32_t i = 0; i < l->NumOfParams && !rc; i++)
			rc = IoctlID == SET_CONFIG ? set_param(c, l->ConfigPtr[i].Parameter, l->ConfigPtr[i].Value)
									   : get_param(c, l->ConfigPtr[i].Parameter, &l->ConfigPtr[i].Value);
		break;
	case CLEAR_TX_BUFFER:
		if (live)
			rc = fifo_clear(fifo, 1, 0);
		break;
	case CLEAR_RX_BUFFER:
		c->head = c->len = 0;
		c->rxn = 0;
		c->seg = 0;
		if (live)
			rc = fifo_clear(fifo, 0, 1);
		break;
	case CLEAR_MSG_FILTERS:
		memset(c->f, 0, sizeof c->f);
		if (is_can(c->proto) && live)
			rc = config();
		break;
	case CLEAR_PERIODIC_MSGS:
		break;
	case FAST_INIT:
	case FIVE_BAUD_INIT:
		if (!kl)
		{
			rc = fail(ERR_INVALID_IOCTL_ID, "init ioctl on a non K-line channel");
			break;
		}
		if (!live)
		{
			rc = fail(ERR_PIN_INVALID, "J1962_PINS not set");
			break;
		}
		rc = IoctlID == FAST_INIT ? fast_init(c, pInput, pOutput) : five_baud(c, pInput, pOutput);
		break;
	case SW_CAN_HS:
	case SW_CAN_NS:
		if (c->proto != SW_CAN_PS)
		{
			rc = fail(ERR_INVALID_IOCTL_ID, "SW-CAN ioctl on a non SW-CAN channel");
			break;
		}
		/* speed change only, the transceiver's high speed mode is not decoded yet */
		c->hs = IoctlID == SW_CAN_HS;
		if (live)
			rc = config();
		break;
	default:
		rc = fail(ERR_NOT_SUPPORTED, "ioctl 0x%x not supported", IoctlID);
	}
out:
	pthread_mutex_unlock(&g.mu);
	return rc;
}
