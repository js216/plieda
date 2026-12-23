// SPDX-License-Identifier: GPL-3.0-only
// gen.c -- A random design from a seed: a schematic and its bare board
// Copyright (c) 2026 Stanford Research Systems, Inc.

// gen [-c] [-L lib] [-x N,...] seed dir
//
// Writes dir/t.sch, a schematic of parts of the library (symbols, pin
// tables, footprints) joined at random by labels and flags, and
// dir/t.pcb, a board for it with no part placed: its outline, layers,
// rules, fab notes and perhaps pours and planes, to be placed and
// routed by pnr a group at a time.  The design is a function of the
// seed alone, and a kind, footprint or value added to the lists below
// changes only the parts that take it; -x leaves out the parts of the numbers given (from 0, in
// the order made), all else the same, to shrink a failing design; -c
// keeps rule conngap, which pnr does not keep in placing (test/known).

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAXPARTS 64
#define MAXPINS 32
#define MAXUNITS 2
#define MAXX 64

// A kind of part: its symbol, pin table, footprints and values, each
// choice a word of a list split by |; a kind is named by its symbol
// and table, each name once.
struct kind {
	const char *sym;
	const char *table;
	const char *fps;
	const char *vals;
	int weight;
};

static const struct kind kinds[] = {
	{ "resistor", NULL, "r0201|r0603|r1206|r2512|melf0204",
	  "1K|10K|4.7K|100R|49.9", 12 },
	{ "capacitor", NULL, "c0201|c0402|c0603|c0805|c1206", "100nF|1uF|10pF",
	  10 },
	{ "c_polarized", NULL, "tant_6032|cp_smd_6_3", "10uF|47uF", 2 },
	{ "inductor", NULL, "l0603|l0805|ind4030", "10uH|1uH", 3 },
	{ "ferrite", NULL, "l0603|l0805", "600R", 2 },
	{ "diode", NULL, "sod123|sma|d_smb", "1N4148|SS14", 4 },
	{ "led", NULL, "led0603|led0805", "RED|GREEN", 3 },
	{ "led_ak", "ltl-709y", "led_t34", "LTL-709Y", 1 },
	{ "comp2", "lm393", "soic8|so8", "LM393", 3 },
	{ "timer", "lmc555", "soic8", "LMC555", 2 },
	{ "mono2", "74hc4538", "soic16", "74HC4538", 2 },
	{ "busswitch8", "sn74cb3t3245pwr", "tssop20", "SN74CB3T3245", 1 },
	{ "reg", "ref3025", "sot23_3", "REF3025", 2 },
	{ "q_npn_bec", NULL, "sot23", "MMBT3904", 3 },
	{ "s2n7002", NULL, "sot23", "2N7002", 2 },
	{ "crystalv", NULL, "xtal3225", "16MHz", 1 },
	{ "pot", NULL, "trim3314j", "10K", 1 },
	{ "pushbutton", NULL, "sw_b3f", "B3F", 1 },
	{ "header2", NULL, "hdr2|pinheader_1x02", "HDR2", 2 },
	{ "conn_pot_01x03", NULL, "pinheader_1x03", "HDR3", 1 },
	{ "conn_01x05", NULL, "pinheader_1x05", "HDR5", 1 },
};
#define NKINDS (sizeof kinds / sizeof kinds[0])

// A pin of a symbol: its name, its end in grid units and its way.
struct pin {
	char name[32];
	double x, y;
	char way;
	int unit; // -1 common to every unit
};

struct sym {
	struct pin pin[MAXPINS];
	int npin;
	int nunit;
	double box[MAXUNITS][4];
	char prefix[8];
};

// A part made: its kind, symbol, footprint, value and the net of each
// pin (-1 none), and where each unit stands on the schematic.
struct part {
	const struct kind *k;
	struct sym s;
	char fp[32];
	char val[32];
	int net[MAXPINS];
	int page[MAXUNITS], x[MAXUNITS], y[MAXUNITS], rot[MAXUNITS];
	int mirror[MAXUNITS];
	int group;
	int out;
	double w, h; // its courtyard's box, mm
};

static unsigned long long rng;

static unsigned rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	return (unsigned)(rng >> 32);
}

// A whole number from 0 to n - 1.
static int below(int n)
{
	return n > 0 ? (int)(rnd() % (unsigned)n) : 0;
}

static double uniform(double a, double b)
{
	return a + (b - a) * (rnd() / 4294967296.0);
}

// The choices of a part are not drawn from rng, whose draws would then
// shift with the lists, but are hashes of the seed, the part, a tag
// and the name of what is chosen: a choice among names takes the name
// of the highest hash (rendezvous hashing), so a name added takes a
// part from the others only where its hash is the highest.
static unsigned long long seed;

static unsigned long long mix(unsigned long long h)
{
	h += 0x9E3779B97F4A7C15ull;
	h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ull;
	h = (h ^ (h >> 27)) * 0x94D049BB133111EBull;
	return h ^ (h >> 31);
}

// A hash of the seed, part i, tag j and name s (or NULL), in (0, 1).
static double hash(int i, int j, const char *s, size_t len)
{
	unsigned long long h = mix(seed);
	h = mix(h ^ (unsigned long long)i);
	h = mix(h ^ (unsigned long long)j);
	for (size_t k = 0; s && k < len; k++) {
		h = mix(h ^ (unsigned char)s[k]);
	}
	return ((double)(h >> 11) + 0.5) / 9007199254740992.0;
}

// A whole number from 0 to n - 1 for part i and tag j.
static int hbelow(int i, int j, int n)
{
	return (int)(hash(i, j, NULL, 0) * n);
}

// The word of the list s split by | that part i takes for tag j, into
// buf.
static void pick(const char *s, int i, int j, char *buf, size_t len)
{
	double best = -1;
	const char *w = s;
	for (const char *b = s; *b; b++) {
		const char *e = strchr(b, '|');
		size_t n = e ? (size_t)(e - b) : strlen(b);
		double h = hash(i, j, b, n);
		if (h > best) {
			best = h;
			w = b;
		}
		b += n;
		if (!*b) {
			break;
		}
	}
	size_t k = 0;
	while (w[k] && w[k] != '|' && k + 1 < len) {
		buf[k] = w[k];
		k++;
	}
	buf[k] = 0;
}

static void die(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	fputs("gen: ", stderr);
	vfprintf(stderr, fmt, ap);
	fputc('\n', stderr);
	va_end(ap);
	exit(2);
}

static const char *lib = "lib";

static FILE *libfile(const char *dir, const char *name, const char *ext)
{
	char path[1024];
	snprintf(path, sizeof path, "%s/%s/%s.%s", lib, dir, name, ext);
	FILE *f = fopen(path, "r");
	if (!f) {
		die("%s: %s", path, strerror(errno));
	}
	return f;
}

// Reads a line, joining lines that end in a backslash.
static int readline(FILE *f, char *buf, size_t len)
{
	size_t n = 0;
	buf[0] = 0;
	while (fgets(buf + n, (int)(len - n), f)) {
		n = strlen(buf);
		while (n && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) {
			buf[--n] = 0;
		}
		if (n && buf[n - 1] == '\\') {
			buf[--n] = ' ';
			continue;
		}
		return 1;
	}
	return n > 0;
}

static void readsym(const char *name, struct sym *s)
{
	FILE *f = libfile("symbols", name, "sym");
	char line[4096];
	int unit = -1;
	memset(s, 0, sizeof *s);
	while (readline(f, line, sizeof line)) {
		char w[64], a[64];
		double b[4];
		if (sscanf(line, "%63s", w) != 1 || w[0] == '#') {
			continue;
		}
		if (!strcmp(w, "prefix")) {
			sscanf(line, "%*s %7s", s->prefix);
		} else if (!strcmp(w, "unit")) {
			unit = s->nunit++;
			if (s->nunit > MAXUNITS) {
				die("%s: too many units", name);
			}
			if (unit > 0) {
				memcpy(s->box[unit], s->box[0],
				       sizeof s->box[0]);
			}
		} else if (!strcmp(w, "box") &&
			   sscanf(line, "%*s %lf %lf %lf %lf", &b[0], &b[1],
				  &b[2], &b[3]) == 4) {
			memcpy(s->box[unit < 0 ? 0 : unit], b, sizeof b);
			if (unit < 0) {
				memcpy(s->box[1], b, sizeof b);
			}
		} else if (!strcmp(w, "pin")) {
			struct pin *p = &s->pin[s->npin];
			if (s->npin == MAXPINS) {
				die("%s: too many pins", name);
			}
			if (sscanf(line, "%*s %31s %lf %lf %63s", p->name,
				   &p->x, &p->y, a) != 4) {
				die("%s: bad pin", name);
			}
			p->way = a[0];
			p->unit = unit;
			s->npin++;
		}
	}
	fclose(f);
	if (!s->nunit) {
		s->nunit = 1;
	}
}

// The box of a footprint's courtyard (else its pads), mm.
static void readfp(const char *name, double *w, double *h)
{
	FILE *f = libfile("footprints", name, "fp");
	char line[4096];
	double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
	while (readline(f, line, sizeof line)) {
		double a, b, c, d;
		if (sscanf(line, "court %lf %lf %lf %lf", &a, &b, &c, &d) ==
		    4) {
		} else if (sscanf(line, "court circle %lf %lf %lf", &a, &b,
				  &c) == 3) {
			d = b + c;
			a -= c;
			b -= c;
			c = a + 2 * c;
		} else {
			continue;
		}
		x0 = fmin(x0, a);
		y0 = fmin(y0, b);
		x1 = fmax(x1, c);
		y1 = fmax(y1, d);
	}
	fclose(f);
	if (x1 < x0) {
		die("%s: no courtyard", name);
	}
	*w = x1 - x0;
	*h = y1 - y0;
}

// The end of pin p of a part at x y turned rot and mirrored, sch(5).
static void pinend(const struct pin *p, int x, int y, int rot, int mirror,
		   double *px, double *py, char *way)
{
	double u = mirror ? -p->x : p->x, v = p->y;
	static const char ways[] = "ruld";
	int w = (int)(strchr(ways, p->way) - ways);
	if (mirror && (w == 0 || w == 2)) {
		w = 2 - w;
	}
	switch (rot) {
	case 90:
		*px = x - v, *py = y + u;
		break;
	case 180:
		*px = x - u, *py = y - v;
		break;
	case 270:
		*px = x + v, *py = y - u;
		break;
	default:
		*px = x + u, *py = y + v;
	}
	*way = ways[(w + rot / 90) % 4];
}

static struct part parts[MAXPARTS];
static int nparts;

int main(int argc, char **argv)
{
	int skip[MAXX], nskip = 0;
	int c, conngap = 0;
	while (argc > 2 && argv[1][0] == '-') {
		if (!strcmp(argv[1], "-c")) {
			conngap = 1;
			argc--;
			argv++;
			continue;
		}
		if (!strcmp(argv[1], "-L") && argc > 3) {
			lib = argv[2];
		} else if (!strcmp(argv[1], "-x") && argc > 3) {
			for (char *s = argv[2]; *s && nskip < MAXX;) {
				skip[nskip++] = (int)strtol(s, &s, 10);
				if (*s == ',') {
					s++;
				} else if (*s) {
					die("bad -x list");
				}
			}
		} else {
			break;
		}
		argc -= 2;
		argv += 2;
	}
	if (argc != 3) {
		die("usage: gen [-c] [-L lib] [-x N,...] seed dir");
	}
	seed = strtoull(argv[1], NULL, 10);
	const char *dir = argv[2];
	rng = seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull;
	for (c = 0; c < 8; c++) {
		rnd();
	}

	// The size: mostly small, now and then up to 40 parts.
	int n = below(4) ? 1 + below(10) : 10 + below(31);
	// Each part's kind by its weight (weighted rendezvous hashing: the
	// least -ln(hash) / weight), a kind named by its symbol and table.
	int npins = 0;
	for (int i = 0; i < n; i++) {
		struct part *p = &parts[nparts++];
		double best = INFINITY;
		for (size_t k = 0; k < NKINDS; k++) {
			char name[64];
			int len = snprintf(
				name, sizeof name, "%s %s", kinds[k].sym,
				kinds[k].table ? kinds[k].table : "");
			double v = -log(hash(i, 0, name, (size_t)len)) /
				   kinds[k].weight;
			if (v < best) {
				best = v;
				p->k = &kinds[k];
			}
		}
		readsym(p->k->sym, &p->s);
		pick(p->k->fps, i, 1, p->fp, sizeof p->fp);
		pick(p->k->vals, i, 2, p->val, sizeof p->val);
		readfp(p->fp, &p->w, &p->h);
		for (int u = 0; u < p->s.nunit; u++) {
			p->rot[u] = 90 * hbelow(i, 10 + u, 4);
			p->mirror[u] = hbelow(i, 20 + u, 5) == 0;
		}
		npins += p->s.npin;
	}

	// The groups, of 1 to 8 parts each, in order.
	int group = 0, left = 0, gpins[MAXPARTS + 1] = { 0 };
	for (int i = 0; i < nparts; i++) {
		if (!left) {
			group++;
			left = 1 + below(8);
		}
		parts[i].group = group;
		gpins[group] += parts[i].s.npin;
		left--;
	}

	// The nets: 0 GND, by ground flags, 1 a supply, by supply flags,
	// then a few that run between groups and those of each group, by
	// labels.  A pin is on a net, or left open, marked nc or not; most
	// nets stay in their group, as on a board.
	int hasgnd = below(2), hassup = hasgnd && below(3) == 0;
	int nglobal = 1 + below(3), nnets = 2 + nglobal;
	int gbase[MAXPARTS + 1], gnets[MAXPARTS + 1];
	for (int g = 1; g <= group; g++) {
		gbase[g] = nnets;
		gnets[g] = 1 + gpins[g] / (2 + below(3));
		nnets += gnets[g];
	}
	for (int i = 0; i < nparts; i++) {
		for (int j = 0; j < parts[i].s.npin; j++) {
			int r = hbelow(i, 100 + 2 * j, 20), v;
			int t = 101 + 2 * j;
			if (r < 3) {
				v = -1;
			} else if (r < 5) {
				v = hasgnd ? 0 : 2 + hbelow(i, t, nglobal);
			} else if (r < 6) {
				v = hassup ? 1 : 2 + hbelow(i, t, nglobal);
			} else if (r < 8) {
				v = 2 + hbelow(i, t, nglobal);
			} else {
				int g = parts[i].group;
				v = gbase[g] + hbelow(i, t, gnets[g]);
			}
			parts[i].net[j] = v;
		}
	}
	int *count = calloc((size_t)nnets, sizeof *count);
	if (!count) {
		die("out of memory");
	}
	for (int i = 0; i < nparts; i++) {
		parts[i].out = 0;
		for (int x = 0; x < nskip; x++) {
			if (skip[x] == i) {
				parts[i].out = 1;
			}
		}
	}
	for (int i = 0; i < nparts; i++) {
		for (int j = 0; j < parts[i].s.npin && !parts[i].out; j++) {
			if (parts[i].net[j] >= 0) {
				count[parts[i].net[j]]++;
			}
		}
	}
	// The schematic: units in rows on D sheets, a page each sheet full.
	char path[1024];
	snprintf(path, sizeof path, "%s/t.sch", dir);
	FILE *f = fopen(path, "w");
	if (!f) {
		die("%s: %s", path, strerror(errno));
	}
	fprintf(f, "# a random design of gen, seed %llu\n", seed);
	fprintf(f, "sheet sch_d\nfield Rev A\n");
	int cw = below(2), cwidth = below(3);
	if (cw && (count[0] >= 2 || count[1] >= 2)) {
		fprintf(f, "class power width %.2f\n", 0.3 + 0.1 * cwidth);
	}
	fprintf(f, "page Random %llu\n", seed);
	int x = 10, y = 210, rowh = 0, page = 1;
	for (int i = 0; i < nparts; i++) {
		struct part *p = &parts[i];
		if (p->out) {
			continue;
		}
		for (int u = 0; u < p->s.nunit; u++) {
			// The box of the unit with its pins, turned.
			double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
			for (int j = 0; j < p->s.npin; j++) {
				double px, py;
				char w;
				if (p->s.pin[j].unit >= 0 &&
				    p->s.pin[j].unit != u) {
					continue;
				}
				pinend(&p->s.pin[j], 0, 0, p->rot[u],
				       p->mirror[u], &px, &py, &w);
				x0 = fmin(px, x0);
				x1 = fmax(px, x1);
				y0 = fmin(py, y0);
				y1 = fmax(py, y1);
			}
			const double *b = p->s.box[u];
			double ext = ceil(fmax(fmax(fabs(b[0]), fabs(b[1])),
					       fmax(fabs(b[2]), fabs(b[3]))));
			x0 = floor(fmin(x0, -ext));
			y0 = floor(fmin(y0, -ext));
			x1 = ceil(fmax(x1, ext));
			y1 = ceil(fmax(y1, ext));
			int w = (int)(x1 - x0) + 16, h = (int)(y1 - y0) + 10;
			if (x + w > 330) {
				x = 10;
				y -= rowh;
				rowh = 0;
			}
			if (y - h < 24) {
				page++;
				fprintf(f, "page Random %llu, more\n", seed);
				x = 10;
				y = 210;
				rowh = 0;
			}
			p->page[u] = page;
			p->x[u] = x + 8 - (int)x0;
			p->y[u] = y - 5 - (int)y1;
			x += w;
			rowh = h > rowh ? h : rowh;

			fprintf(f, "part %s %s%d t.g%d.p%d %d %d", p->k->sym,
				p->s.prefix, i + 1, p->group, i + 1, p->x[u],
				p->y[u]);
			if (p->rot[u]) {
				fprintf(f, " rot %d", p->rot[u]);
			}
			if (p->mirror[u]) {
				fprintf(f, " mirror");
			}
			if (p->s.nunit > 1) {
				fprintf(f, " unit %c", 'A' + u);
			}
			if (!u) {
				fprintf(f, " value %s footprint %s", p->val,
					p->fp);
				if (p->k->table) {
					fprintf(f, " table %s", p->k->table);
				}
			}
			fputc('\n', f);
			for (int j = 0; j < p->s.npin; j++) {
				double px, py;
				int v = p->net[j];
				char wy;
				if (p->s.pin[j].unit >= 0 &&
				    p->s.pin[j].unit != u) {
					continue;
				}
				pinend(&p->s.pin[j], p->x[u], p->y[u],
				       p->rot[u], p->mirror[u], &px, &py, &wy);
				int r = (int)(strchr("ruld", wy) - "ruld") * 90;
				if (v >= 0 && count[v] < 2) {
					v = -1;
				}
				if (v < 0) {
					if (j % 2) {
						fprintf(f, "nc %g %g\n", px,
							py);
					}
				} else if (v == 0) {
					fprintf(f,
						"flag ground GND %g %g rot %d\n",
						px, py, (r + 90) % 360);
				} else if (v == 1) {
					fprintf(f,
						"flag supply +3V3 %g %g rot %d\n",
						px, py, (r + 270) % 360);
				} else {
					fprintf(f, "label N%d %g %g rot %d\n",
						v, px, py, r);
				}
			}
		}
	}
	fclose(f);

	// The board: room for the courtyards several times over.
	double area = 0, big = 0;
	for (int i = 0; i < nparts; i++) {
		if (!parts[i].out) {
			area += (parts[i].w + 1) * (parts[i].h + 1);
			big = fmax(big, fmax(parts[i].w, parts[i].h));
		}
	}
	area *= uniform(4, 8);
	double aspect = uniform(0.6, 1.6);
	double bw = fmax(sqrt(area * aspect), big + 4) + 4;
	double bh = fmax(sqrt(area / aspect), big + 4) + 4;
	bw = round(bw * 10) / 10;
	bh = round(bh * 10) / 10;
	int layers = below(4) ? 2 : 4, plane = below(2), pour = below(2);
	snprintf(path, sizeof path, "%s/t.pcb", dir);
	f = fopen(path, "w");
	if (!f) {
		die("%s: %s", path, strerror(errno));
	}
	fprintf(f, "# a random board of gen, seed %llu\n", seed);
	fprintf(f, "netlist t.nl\nboard 0 0 %.1f %.1f\n", bw, bh);
	if (layers != 2) {
		fprintf(f, "layers %d\n", layers);
	}
	// No fiducials; and pnr places parts by their courtyards alone, not
	// rule conngap from a through-hole connector (pnr(1)): with -c, rule
	// conngap as by default.
	fprintf(f, "rule fiducials 0\n");
	if (!conngap) {
		fprintf(f, "rule conngap 0\n");
	}
	if (hasgnd && count[0] >= 2) {
		if (layers == 4 && plane) {
			fprintf(f, "plane GND in1\n");
		} else if (pour) {
			fprintf(f,
				"pour GND bottom 0 0 %.1f 0 %.1f %.1f 0 %.1f\n",
				bw, bw, bh, bh);
		}
	}
	fprintf(f, "fab Material FR-4\nfab Thickness 1.6 mm\n"
		   "fab Copper 1 oz\nfab Finish ENIG\n"
		   "fab Solder mask green, both sides\n"
		   "fab Silkscreen white\nfab Impedance none\n"
		   "fab Vias tented, not filled or plugged\n");
	if (layers == 4) {
		fprintf(f, "fab Stackup 1 oz copper, 0.2 mm prepreg, 1.2 mm "
			   "core, 0.2 mm prepreg\n");
	}
	fclose(f);
	free(count);
	return 0;
}
