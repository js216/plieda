// SPDX-License-Identifier: GPL-3.0-only
// schcheck.c -- Check a netlist for what a schematic leaves undone
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: schcheck [FILE.nl]
//
// Reads a netlist (netlist(5)), from FILE or stdin, and tells each
// fault on a line, FILE: and the fault (stdin for none):
//   a pin on no net, but one the source marks unconnected (pin REF.PIN
//   nc), as schnet lists them (pin REF.PIN -);
//   a net of one pin alone;
//   a part with two pins or more, all of them on one net (a part
//   shorted);
//   a net of two classes, told by its line (FILE:LINE:);
//   two pins on a net whose electrical types (the part key types) may
//   not meet, a fault or a warning as KiCad's default ERC pin matrix
//   has the pair (erc_settings.cpp, m_defaultPinMap), once for each
//   pair of types on the net;
//   an input on a net no output, passive, tristate or bidirectional pin
//   drives, or a power input on one no power output drives (KiCad's
//   pin not driven and power pin not driven): a net of class power
//   or power.NAME, a supply flag's, is driven as by a power output,
//   but meets no pin;
//   a pin typed nc on no net needs no nc of the source;
//   a part, but one marked dnp yes or bom no, without an mpn, or
//   without a field the require record names, or with it empty;
//   a part of other mpns than the first part alike to it in the bill
//   of materials (of one value, footprint and fields, both dnp yes or
//   neither, whatever their types; a part of bom no alike to none).
// The exit status is 1 on a fault, 2 if the file cannot be read.

#include "util.h"
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

enum { LINE = 1U << 16U, WORDS = 4096, MSG_LEN = 2100 };

// The electrical types of pins, as schsym(5) has them, passive for an
// untyped pin; NTYPES of them.
enum { IN, OUT, BIDIR, TRI, PASSIVE, FREE, PWRIN, PWROUT, OC, OE, NC, NTYPES };
static const char *const type_word[NTYPES] = { "in",	"out",	   "bidir",
					       "tri",	"passive", "free",
					       "pwrin", "pwrout",  "oc",
					       "oe",	"nc" };

// What two pins of types a and b on one net are: KiCad's default ERC pin
// matrix (eeschema/erc/erc_settings.cpp, m_defaultPinMap), its column
// and row unspecified left out: 0 well, W a warning, F a fault.
enum { W = 1, F = 2 };
static const unsigned char pin_map[NTYPES][NTYPES] = {
	/*        in out bi tri pas free pwi pwo oc oe nc */
	/* in */ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, F },
	/* out */ { 0, F, 0, W, 0, 0, 0, F, F, F, F },
	/* bidir */ { 0, 0, 0, 0, 0, 0, 0, W, 0, W, F },
	/* tri */ { 0, W, 0, 0, 0, 0, W, F, W, W, F },
	/* passive */ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, F },
	/* free */ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, F },
	/* pwrin */ { 0, 0, 0, W, 0, 0, 0, 0, 0, 0, F },
	/* pwrout */ { 0, F, W, F, 0, 0, 0, F, F, F, F },
	/* oc */ { 0, F, 0, W, 0, 0, 0, F, 0, 0, F },
	/* oe */ { 0, F, W, W, 0, 0, 0, F, 0, 0, F },
	/* nc */ { F, F, F, F, F, F, F, F, F, F, F },
};

// A part: its designator and the value of its key types (NULL for
// none), NUMBER:TYPE,...; its fields not empty, NAME=VALUE as written,
// nfields of them; and whether it is of the bill of materials (not dnp
// yes, nor bom no).
struct part {
	char *ref, *types;
	char **fields;
	size_t nfields;
	int listed;
	// Its type, its keys pins, table, tablepins and untested (NULL for
	// none), and the line of its record.
	char *type, *pins, *table, *tpins, *untested;
	int line;
	// Its value, its fields rating and dielectric, unescaped, and its
	// key name (NULL for none).
	char *value, *rating, *dielectric, *name;
	// Its footprint and its mpns, their words as written (NULL for
	// none), and whether it is dnp yes, bom no.
	char *footprint, *mpns;
	int dnp, nobom;
};

// A text of the netlist: what it is (text, note GROUP, layout GROUP),
// the text, and the line of its record.
struct text {
	char *what, *text;
	int line;
};

// A pin of a part: its part's designator, its number, its net (NULL for
// none) and the net's index, and its type.
struct pin {
	char *ref, *num;
	const char *net;
	size_t at;
	int type;
};

// The check under way: the parts, the pins and the nets so far, whether
// each net is of class power, the labels and flags that name it, the
// file and its line, and whether a fault has come.
struct check {
	struct part *parts;
	size_t nparts;
	char **require;
	size_t nrequire;
	struct pin *pins;
	size_t npins;
	char **nets;
	char *power;
	size_t *labels;
	size_t nnets;
	const char *file;
	int line;
	int faults;
	// The volt records, a net's name and its voltage each, and the
	// texts.
	char **volt_net;
	double *volt;
	size_t nvolt;
	struct text *texts;
	size_t ntexts;
	// Rules capderate and rpower, sch(5).
	double capderate, rpower;
};

// Splits a line into words at blanks, up to a #.
static size_t split(char *s, char **w)
{
	size_t n = 0;

	for (;;) {
		s += strspn(s, " \t\r\n");
		if (!*s || *s == '#' || n == WORDS) {
			return n;
		}
		w[n++] = s;
		s += strcspn(s, " \t\r\n");
		if (*s) {
			*s++ = 0;
		}
	}
}

// The type of pin num by the key types of a part, t (NULL for none).
static int type_of(const char *t, const char *num)
{
	size_t len = strlen(num);

	while (t && *t) {
		size_t n = strcspn(t, ",");
		const char *colon = memchr(t, ':', n);

		if (colon && (size_t)(colon - t) == len &&
		    !strncmp(t, num, len)) {
			for (int k = 0; k < NTYPES; k++) {
				if (strlen(type_word[k]) == n - len - 1 &&
				    !strncmp(colon + 1, type_word[k],
					     n - len - 1)) {
					return k;
				}
			}
		}
		t += n + (t[n] == ',');
	}
	return PASSIVE;
}

// Notes a pin of a part, REF.PIN, on no net; returns it, for its net.
static struct pin *add_pin(struct check *ck, const char *refpin)
{
	const char *dot = strrchr(refpin, '.');
	size_t n = dot ? (size_t)(dot - refpin) : strlen(refpin);
	struct pin *p = NULL;
	const char *types = NULL;

	ck->pins = xrealloc(ck->pins, (ck->npins + 1) * sizeof *ck->pins);
	p = &ck->pins[ck->npins++];
	p->ref = xmalloc(n + 1);
	memcpy(p->ref, refpin, n);
	p->ref[n] = 0;
	p->num = xstrdup(dot ? dot + 1 : "");
	p->net = NULL;
	p->at = 0;
	for (size_t i = 0; i < ck->nparts; i++) {
		if (!strcmp(ck->parts[i].ref, p->ref)) {
			types = ck->parts[i].types;
		}
	}
	p->type = type_of(types, p->num);
	return p;
}

// Takes the part record w[0] .. w[n-1]: its designator and its types.
static void read_part(struct check *ck, char **w, size_t n)
{
	struct part *q = NULL;

	ck->parts = xrealloc(ck->parts, (ck->nparts + 1) * sizeof *ck->parts);
	q = &ck->parts[ck->nparts++];
	memset(q, 0, sizeof *q);
	q->ref = xstrdup(w[1]);
	q->type = xstrdup(w[2]);
	q->line = ck->line;
	q->listed = 1;
	for (size_t i = 3; i + 1 < n; i += 2) {
		const char *k = w[i];
		const char *v = w[i + 1];
		const char *eq = strchr(v, '=');
		char *f = NULL;

		if (!strcmp(k, "types")) {
			q->types = xstrdup(v);
		} else if (!strcmp(k, "pins") || !strcmp(k, "table") ||
			   !strcmp(k, "tablepins") || !strcmp(k, "untested")) {
			char **to = k[0] == 'p'		    ? &q->pins :
				    !strcmp(k, "table")	    ? &q->table :
				    !strcmp(k, "tablepins") ? &q->tpins :
							      &q->untested;

			free(*to);
			*to = xstrdup(v);
		} else if ((!strcmp(k, "dnp") && !strcmp(v, "yes")) ||
			   (!strcmp(k, "bom") && !strcmp(v, "no"))) {
			q->listed = 0;
			*(k[0] == 'd' ? &q->dnp : &q->nobom) = 1;
		} else if (!strcmp(k, "footprint")) {
			free(q->footprint);
			q->footprint = xstrdup(v);
		} else if (mpn_word(k) >= 0) {
			size_t had = q->mpns ? strlen(q->mpns) : 0;

			q->mpns = xrealloc(q->mpns,
					   had + strlen(k) + strlen(v) + 3);
			(void)sprintf(q->mpns + had, "%s%s %s", had ? " " : "",
				      k, v);
		} else if (!strcmp(k, "value")) {
			free(q->value);
			q->value = xstrdup(v);
			(void)field_unput(q->value);
		} else if (!strcmp(k, "name")) {
			free(q->name);
			q->name = xstrdup(v);
		} else if (!strcmp(k, "field") && eq && eq[1]) {
			f = xstrdup(v);
			if (!strncmp(v, "rating=", strlen("rating="))) {
				free(q->rating);
				q->rating = xstrdup(eq + 1);
				(void)field_unput(q->rating);
			} else if (!strncmp(v, "dielectric=",
					    strlen("dielectric="))) {
				free(q->dielectric);
				q->dielectric = xstrdup(eq + 1);
				(void)field_unput(q->dielectric);
			}
		} else if (!strcmp(k, "rating")) {
			// Of an older netlist, a field.
			f = xmalloc(strlen(k) + strlen(v) + 2);
			(void)sprintf(f, "%s=%s", k, v);
			free(q->rating);
			q->rating = xstrdup(v);
		}
		if (f) {
			q->fields = (char **)xrealloc(
				(void *)q->fields,
				(q->nfields + 1) * sizeof *q->fields);
			q->fields[q->nfields++] = f;
		}
	}
}

// Takes the require record w[0] .. w[n-1]: the fields required.
static void read_require(struct check *ck, char **w, size_t n)
{
	for (size_t i = 1; i < n; i++) {
		ck->require = (char **)xrealloc((void *)ck->require,
						(ck->nrequire + 1) *
							sizeof *ck->require);
		ck->require[ck->nrequire++] = xstrdup(w[i]);
	}
}

static void fault(struct check *ck, const char *msg)
{
	printf("%s: %s\n", ck->file, msg);
	ck->faults = 1;
}

// Set once a warning is told: with -w, the exit status is as for a
// fault.
static int warned;

// Tells the warning msg, at line if it is not 0.
static void caution(const struct check *ck, int line, const char *msg)
{
	if (line) {
		printf("%s:%d: warning: %s\n", ck->file, line, msg);
	} else {
		printf("%s: warning: %s\n", ck->file, msg);
	}
	warned = 1;
}

// The first pin of the net record w[0] .. w[n-1], past its words global
// and class CLASS; a second class is a fault of the line.  *power is set
// if a class is power or power.NAME.
static size_t first_pin(struct check *ck, char **w, size_t n, char *power)
{
	size_t first = 2;
	const char *c = NULL;

	if (first < n && !strcmp(w[first], "global")) {
		first++;
	}
	for (; first + 1 < n && !strcmp(w[first], "class"); first += 2) {
		if (c && strcmp(c, w[first + 1]) != 0) {
			printf("%s:%d: net %.1000s is of class %.1000s and of "
			       "class %.1000s\n",
			       ck->file, ck->line, w[1], c, w[first + 1]);
			ck->faults = 1;
		}
		c = w[first + 1];
		*power = *power || !strcmp(c, "power") ||
			 !strncmp(c, "power.", strlen("power."));
	}
	return first;
}

// Takes the net record w[0] .. w[n-1]: the net, and its pins.
static void read_net(struct check *ck, char **w, size_t n)
{
	char power = 0;
	size_t first = first_pin(ck, w, n, &power);
	char *name = xstrdup(w[1]);
	size_t at = ck->nnets;

	ck->nets = (char **)xrealloc((void *)ck->nets,
				     (ck->nnets + 1) * sizeof *ck->nets);
	ck->power = xrealloc(ck->power, ck->nnets + 1);
	ck->power[ck->nnets] = power;
	ck->labels = xrealloc(ck->labels, (ck->nnets + 1) * sizeof *ck->labels);
	ck->labels[ck->nnets] = 0;
	ck->nets[ck->nnets++] = name;
	if (n - first == 1) {
		char msg[MSG_LEN];

		xsnprintf(msg, "net %.1000s has one pin alone, %.1000s", name,
			  w[first]);
		fault(ck, msg);
	}
	for (size_t i = first; i < n; i++) {
		struct pin *p = add_pin(ck, w[i]);

		p->net = name;
		p->at = at;
	}
}

// Takes the text, note or layout record of line raw, split into w[0]
// .. w[n-1]: what it is, and its text, to the end of the line.
static void read_text(struct check *ck, const char *raw, char **w, size_t n)
{
	struct text *t = NULL;
	const char *p = raw + strspn(raw, " \t");
	size_t skip = w[0][0] == 't' ? 1 : 2;
	size_t len = 0;

	for (size_t i = 0; i < skip; i++) {
		p += strcspn(p, " \t\r\n");
		p += strspn(p, " \t");
	}
	len = strcspn(p, "\r\n");
	ck->texts = xrealloc(ck->texts, (ck->ntexts + 1) * sizeof *ck->texts);
	t = &ck->texts[ck->ntexts++];
	t->what = xmalloc(strlen(w[0]) + (n >= 2 ? strlen(w[1]) : 0) + 2);
	(void)sprintf(t->what, "%s%s%s", w[0], skip == 2 ? " " : "",
		      skip == 2 ? w[1] : "");
	t->text = xmalloc(len + 1);
	memcpy(t->text, p, len);
	t->text[len] = 0;
	t->line = ck->line;
}

// Reads the netlist: its nets and their pins, and the pins on none.
static void read_netlist(struct check *ck, FILE *in)
{
	char *buf = xmalloc(LINE);
	char **w = (char **)xmalloc(WORDS * sizeof *w);

	while (fgets(buf, LINE, in)) {
		char *raw = xstrdup(buf);
		size_t n = split(buf, w);

		ck->line++;
		if (n >= 1 && (!strcmp(w[0], "text") ||
			       (n >= 2 && (!strcmp(w[0], "note") ||
					   !strcmp(w[0], "layout"))))) {
			read_text(ck, raw, w, n);
		} else if (n == 3 && !strcmp(w[0], "volt")) {
			ck->volt_net = (char **)xrealloc(
				(void *)ck->volt_net,
				(ck->nvolt + 1) * sizeof *ck->volt_net);
			ck->volt = xrealloc(ck->volt,
					    (ck->nvolt + 1) * sizeof *ck->volt);
			ck->volt_net[ck->nvolt] = xstrdup(w[1]);
			ck->volt[ck->nvolt++] = strtod(w[2], NULL);
		} else if (n == 3 && !strcmp(w[0], "labels")) {
			for (size_t t = 0; t < ck->nnets; t++) {
				if (!strcmp(ck->nets[t], w[1])) {
					ck->labels[t] = strtoul(w[2], NULL, 10);
				}
			}
		} else if (n == 3 && !strcmp(w[0], "rule") &&
			   !strcmp(w[1], "capderate")) {
			ck->capderate = strtod(w[2], NULL);
		} else if (n == 3 && !strcmp(w[0], "rule") &&
			   !strcmp(w[1], "rpower")) {
			ck->rpower = strtod(w[2], NULL);
		} else if (n >= 3 && !strcmp(w[0], "part")) {
			read_part(ck, w, n);
		} else if (n >= 1 && !strcmp(w[0], "require")) {
			read_require(ck, w, n);
		} else if (n >= 2 && !strcmp(w[0], "net")) {
			read_net(ck, w, n);
		} else if (n == 3 && !strcmp(w[0], "pin")) {
			// A pin typed nc needs no nc.
			if (strcmp(w[2], "nc") != 0 &&
			    add_pin(ck, w[1])->type != NC) {
				char msg[MSG_LEN];

				xsnprintf(msg,
					  "%.1000s is on no net, and not "
					  "marked nc",
					  w[1]);
				fault(ck, msg);
			} else if (!strcmp(w[2], "nc")) {
				add_pin(ck, w[1]);
			}
		}
		free(raw);
	}
	free(buf);
	free((void *)w);
}

// Each part of two pins or more, all of them on one net.
static void check_parts(struct check *ck)
{
	const struct pin *pins = ck->pins;
	char *done = xmalloc(ck->npins + 1);

	memset(done, 0, ck->npins + 1);
	for (size_t i = 0; i < ck->npins; i++) {
		size_t count = 0;
		int one = 1;

		if (done[i]) {
			continue;
		}
		for (size_t j = i; j < ck->npins; j++) {
			if (strcmp(pins[j].ref, pins[i].ref) != 0) {
				continue;
			}
			done[j] = 1;
			count++;
			one = one && pins[i].net && pins[j].net &&
			      !strcmp(pins[j].net, pins[i].net);
		}
		if (count >= 2 && one) {
			char msg[MSG_LEN];

			xsnprintf(msg,
				  "%.1000s has all its pins on net %.1000s",
				  pins[i].ref, pins[i].net);
			fault(ck, msg);
		}
	}
	free(done);
}

static int rating_in(const char *r, char u, double *v);
static int same(const char *a, size_t n, const char *b, int fold);

// Whether text t holds w, in any case.
static int holds(const char *t, const char *w)
{
	size_t n = strlen(w);

	for (; t && *t; t++) {
		if (!strncasecmp(t, w, n)) {
			return 1;
		}
	}
	return 0;
}

// Whether part q has a pin on a net: a part of the circuit, not a
// mechanical one (a label, a screw, the bare board).
static int wired(const struct check *ck, const struct part *q)
{
	for (size_t i = 0; i < ck->npins; i++) {
		if (ck->pins[i].net && !strcmp(ck->pins[i].ref, q->ref)) {
			return 1;
		}
	}
	return 0;
}

// Why part q plainly needs a datasheet, NULL if not: a part of the
// circuit that is no resistor, capacitor or inductor (designator's
// letters R, C, L), a resistor rated rule rpower or more, a capacitor
// of tantalum or electrolyte.
static const char *needs_sheet(const struct check *ck, const struct part *q)
{
	size_t letters = strcspn(q->ref, "0123456789");
	double w = 0;

	if (same(q->ref, letters, "R", 0)) {
		return q->rating && rating_in(q->rating, 'W', &w) &&
				       w >= ck->rpower ?
			       "its rating is rule rpower or more" :
			       NULL;
	}
	if (same(q->ref, letters, "C", 0)) {
		return holds(q->dielectric, "tantal") ||
				       holds(q->dielectric, "electrolyt") ?
			       "its dielectric is tantalum or electrolyte" :
			       NULL;
	}
	if (same(q->ref, letters, "L", 0) || !wired(ck, q)) {
		return NULL;
	}
	return "it is no resistor, capacitor or inductor";
}

// Warns of part q of the bill of materials if an mpn of it says
// datasheet none where it plainly needs one (needs_sheet).
static void none_needed(const struct check *ck, const struct part *q)
{
	const char *why = q->listed ? needs_sheet(ck, q) : NULL;
	const char *m = q->mpns;
	char msg[MSG_LEN];

	if (!why) {
		return;
	}
	while (m && (m = strstr(m, "datasheet none")) != NULL) {
		if (m == q->mpns || m[-1] == ' ') {
			xsnprintf(msg, "%.400s has datasheet none, but %s",
				  q->ref, why);
			caution(ck, 0, msg);
			return;
		}
		m++;
	}
}

// Each part of the bill of materials without an mpn, or without a
// field required; each capacitor (designator's letters C), fitted or
// not, without a dielectric or a rating in volts.
static void check_fields(struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];
		double v = 0;

		if (same(q->ref, strcspn(q->ref, "0123456789"), "C", 0)) {
			char msg[MSG_LEN];

			if (!q->dielectric || !*q->dielectric) {
				xsnprintf(msg,
					  "%.1000s has no field dielectric",
					  q->ref);
				fault(ck, msg);
			}
			if (!q->rating || !rating_in(q->rating, 'V', &v)) {
				xsnprintf(msg,
					  "%.1000s has no rating in volts "
					  "(field rating)",
					  q->ref);
				fault(ck, msg);
			}
		}
		none_needed(ck, q);
		if (q->listed && !q->mpns) {
			char msg[MSG_LEN];

			xsnprintf(msg, "%.1000s has no mpn", q->ref);
			fault(ck, msg);
		}
		for (size_t r = 0; q->listed && r < ck->nrequire; r++) {
			const char *name = ck->require[r];
			size_t len = strlen(name);
			int has = 0;

			for (size_t f = 0; f < q->nfields; f++) {
				has = has ||
				      (!strncmp(q->fields[f], name, len) &&
				       q->fields[f][len] == '=');
			}
			if (!strcmp(name, "mpn")) {
				has = 1; // Told above, of every part.
			}
			if (!has) {
				char msg[MSG_LEN];

				xsnprintf(msg, "%.1000s has no %s%.1000s",
					  q->ref,
					  strcmp(name, "mpn") ? "field " : "",
					  name);
				fault(ck, msg);
			}
		}
	}
}

// Whether a and b are alike: both NULL, or of one text.
static int same_text(const char *a, const char *b)
{
	return a == b || (a && b && !strcmp(a, b));
}

// Whether the field f (NAME=VALUE) is a note, drawn on the schematic
// and left off the bill of materials.
static int note_field(const char *f)
{
	return !strncmp(f, "note=", 5);
}

// Whether each field of p but its note is one of q's.
static int fields_in(const struct part *p, const struct part *q)
{
	for (size_t f = 0; f < p->nfields; f++) {
		size_t g = 0;

		if (note_field(p->fields[f])) {
			continue;
		}
		while (g < q->nfields && strcmp(p->fields[f], q->fields[g])) {
			g++;
		}
		if (g == q->nfields) {
			return 0;
		}
	}
	return 1;
}

// Whether the parts p and q are alike for the bill of materials: of
// one value, footprint and fields but their notes, both dnp yes or
// neither, whatever their types.
static int same_line(const struct part *p, const struct part *q)
{
	return p->dnp == q->dnp && same_text(p->value, q->value) &&
	       same_text(p->footprint, q->footprint) && fields_in(p, q) &&
	       fields_in(q, p);
}

// Each part of the bill of materials of other mpns than the first part
// alike to it, told by its line.
static void check_lines(struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];
		size_t j = 0;

		while (j < i &&
		       (ck->parts[j].nobom || !same_line(&ck->parts[j], q))) {
			j++;
		}
		if (q->nobom || j == i ||
		    same_text(ck->parts[j].mpns, q->mpns)) {
			continue;
		}
		printf("%s:%d: %.1000s is alike to %.1000s in the bill of "
		       "materials, of other mpns\n",
		       ck->file, q->line, q->ref, ck->parts[j].ref);
		ck->faults = 1;
	}
}

// Tells the pins of two types of net t that may not meet, once a pair,
// the first pin of each (p[k] that of type k, or SIZE_MAX).
static void check_pairs(struct check *ck, size_t t, const size_t *p)
{
	const struct pin *pins = ck->pins;

	for (int a = 0; a < NTYPES; a++) {
		for (int b = a; b < NTYPES && p[a] != SIZE_MAX; b++) {
			size_t pb = p[b];
			char msg[MSG_LEN];

			if (a == b) {
				// A second pin of the type.
				pb = SIZE_MAX;
				for (size_t i = p[a] + 1; i < ck->npins; i++) {
					if (pins[i].net && pins[i].at == t &&
					    pins[i].type == a) {
						pb = i;
						break;
					}
				}
			}
			if (pb == SIZE_MAX || !pin_map[a][b]) {
				continue;
			}
			xsnprintf(msg,
				  "net %.1000s joins %s %.400s.%.100s and "
				  "%s %.400s.%.100s",
				  ck->nets[t], type_word[a], pins[p[a]].ref,
				  pins[p[a]].num, type_word[b], pins[pb].ref,
				  pins[pb].num);
			if (pin_map[a][b] == F) {
				fault(ck, msg);
			} else {
				caution(ck, 0, msg);
			}
		}
	}
}

// Tells an input of net t that nothing drives (p as for check_pairs):
// on a net with a power input only a power output drives, on another
// an output, power output, passive, tristate or bidirectional pin; a
// net of class power is driven.
static void check_driven(struct check *ck, size_t t, const size_t *p)
{
	static const int drivers[] = { OUT, PWROUT, PASSIVE, TRI, BIDIR };
	const struct pin *pins = ck->pins;
	char msg[MSG_LEN];
	int driven = ck->power[t] || p[PWROUT] != SIZE_MAX;

	if (p[PWRIN] != SIZE_MAX) {
		if (!driven) {
			xsnprintf(msg,
				  "net %.1000s: power input %.400s.%.100s, "
				  "and no power output or class power",
				  ck->nets[t], pins[p[PWRIN]].ref,
				  pins[p[PWRIN]].num);
			fault(ck, msg);
		}
		return;
	}
	for (size_t k = 0; k < sizeof drivers / sizeof *drivers; k++) {
		driven = driven || p[drivers[k]] != SIZE_MAX;
	}
	if (p[IN] != SIZE_MAX && !driven) {
		xsnprintf(msg,
			  "net %.1000s: input %.400s.%.100s, and no driver",
			  ck->nets[t], pins[p[IN]].ref, pins[p[IN]].num);
		fault(ck, msg);
	}
}

// Checks the types of the pins of each net.
static void check_types(struct check *ck)
{
	size_t *first = xmalloc((ck->nnets + 1) * NTYPES * sizeof *first);

	for (size_t i = 0; i < (ck->nnets + 1) * NTYPES; i++) {
		first[i] = SIZE_MAX;
	}
	for (size_t i = 0; i < ck->npins; i++) {
		const struct pin *p = &ck->pins[i];
		size_t *f = &first[(p->at * NTYPES) + (size_t)p->type];

		if (p->net && *f == SIZE_MAX) {
			*f = i;
		}
	}
	for (size_t t = 0; t < ck->nnets; t++) {
		check_pairs(ck, t, &first[t * NTYPES]);
		check_driven(ck, t, &first[t * NTYPES]);
	}
	free(first);
}

// The pins of a key pins or tablepins, NAME:NUMBER,...: their names and
// numbers, into *name and *num, n of them.
static size_t pin_list(const char *v, char ***name, char ***num)
{
	char *buf = xstrdup(v ? v : "");
	char *s = buf;
	size_t n = 0;

	*name = NULL;
	*num = NULL;
	for (char *w = token(&s, ","); w; w = token(&s, ",")) {
		char *colon = strrchr(w, ':');

		*name = (char **)xrealloc((void *)*name,
					  (n + 1) * sizeof **name);
		*num = (char **)xrealloc((void *)*num, (n + 1) * sizeof **num);
		(*num)[n] = xstrdup(colon ? colon + 1 : w);
		if (colon) {
			*colon = 0;
		}
		(*name)[n++] = xstrdup(w);
	}
	free(buf);
	return n;
}

static void free_pin_list(char **name, char **num, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		free(name[i]);
		free(num[i]);
	}
	free((void *)name);
	free((void *)num);
}

// Whether num is one of the n numbers nums.
static int has_num(char **nums, size_t n, const char *num)
{
	for (size_t i = 0; i < n; i++) {
		if (!strcmp(nums[i], num)) {
			return 1;
		}
	}
	return 0;
}

// Each part of a pin table: its units together draw each pin of the
// table once, and no pin of none.
static void check_tables(struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];
		char **dname = NULL;
		char **dnum = NULL;
		char **tname = NULL;
		char **tnum = NULL;
		size_t nd = 0;
		size_t nt = 0;
		char msg[MSG_LEN];

		if (!q->table) {
			continue;
		}
		nd = pin_list(q->pins, &dname, &dnum);
		nt = pin_list(q->tpins, &tname, &tnum);
		for (size_t a = 0; a < nd; a++) {
			for (size_t b = 0; b < a; b++) {
				if (!strcmp(dnum[a], dnum[b])) {
					xsnprintf(msg,
						  "%.400s: pin %.100s is drawn "
						  "twice, as %.400s and %.400s",
						  q->ref, dnum[a], dname[b],
						  dname[a]);
					fault(ck, msg);
				}
			}
			if (!has_num(tnum, nt, dnum[a])) {
				xsnprintf(msg,
					  "%.400s: pin %.400s (%.100s) is no "
					  "pin of pin table %.400s",
					  q->ref, dname[a], dnum[a], q->table);
				fault(ck, msg);
			}
		}
		for (size_t t = 0; t < nt; t++) {
			if (!has_num(dnum, nd, tnum[t])) {
				xsnprintf(msg,
					  "%.400s: pin %.400s (%.100s) of pin "
					  "table %.400s is on no unit",
					  q->ref, tname[t], tnum[t], q->table);
				fault(ck, msg);
			}
		}
		free_pin_list(dname, dnum, nd);
		free_pin_list(tname, tnum, nt);
	}
}

// Notes each untested symbol and pin table (key untested), at the line
// of the first part of it, with the designators of all its parts.
static void note_untested(const struct check *ck)
{
	char **item = NULL;
	size_t nitem = 0;

	for (size_t i = 0; i < ck->nparts; i++) {
		char *buf = xstrdup(
			ck->parts[i].untested ? ck->parts[i].untested : "");
		char *s = buf;

		for (char *w = token(&s, ","); w; w = token(&s, ",")) {
			size_t k = 0;

			while (k < nitem && strcmp(item[k], w)) {
				k++;
			}
			if (k < nitem) {
				continue;
			}
			item = (char **)xrealloc((void *)item,
						 (nitem + 1) * sizeof *item);
			item[nitem++] = xstrdup(w);
		}
		free(buf);
	}
	for (size_t k = 0; k < nitem; k++) {
		char *colon = strchr(item[k], ':');
		int first = 1;

		if (colon) {
			*colon = ' ';
		}
		for (size_t i = 0; i < ck->nparts; i++) {
			const struct part *q = &ck->parts[i];
			char *buf = xstrdup(q->untested ? q->untested : "");
			char *s = buf;
			int has = 0;

			for (char *w = token(&s, ","); w; w = token(&s, ",")) {
				char *c = strchr(w, ':');

				if (c) {
					*c = ' ';
				}
				has = has || !strcmp(w, item[k]);
			}
			free(buf);
			if (has && first) {
				printf("%s:%d: note: untested %s: %s", ck->file,
				       q->line, item[k], q->ref);
				first = 0;
			} else if (has) {
				printf(" %s", q->ref);
			}
		}
		printf("\n");
		free(item[k]);
	}
	free((void *)item);
}

// UTF-8, each told to be written in ASCII: micro, Greek and as its own
// sign; omega, Greek and as the ohm sign; the degree sign.
#define MU "\xce\xbc"
#define MICRO "\xc2\xb5"
#define OHM "\xce\xa9"
#define OHM_SIGN "\xe2\x84\xa6"
#define DEGREE "\xc2\xb0"

// The prefixes of SI (u for micro) by their powers of ten, and the
// units told in texts and values, whether each takes a prefix.
static const struct {
	const char *sym;
	int power;
} prefixes[] = { { "p", -12 }, { "n", -9 }, { "u", -6 }, { "m", -3 },
		 { "k", 3 },   { "M", 6 },  { "G", 9 } };
static const struct {
	const char *sym;
	int prefixed;
} units[] = { { "V", 1 }, { "A", 1 },	{ "W", 1 },   { "Hz", 1 },
	      { "F", 1 }, { "H", 1 },	{ "Ohm", 1 }, { "s", 1 },
	      { "m", 1 }, { "dBm", 0 }, { "dB", 0 },  { "degC", 0 } };

// Whether the n bytes at a are b, its letters in either case if fold.
static int same(const char *a, size_t n, const char *b, int fold)
{
	if (strlen(b) != n) {
		return 0;
	}
	for (size_t i = 0; i < n; i++) {
		unsigned char x = (unsigned char)a[i];
		unsigned char y = (unsigned char)b[i];

		if (x != y &&
		    (!fold || x >= 0x80 || tolower(x) != tolower(y))) {
			return 0;
		}
	}
	return 1;
}

// Whether the n bytes at w are a unit, with a prefix or none: as
// written (fold 0), its unit in either case (1), or its prefix too (2);
// the unit as it is written right into out, of OUT_LEN bytes.  Ohm,
// degC and the prefix u are no unit in another case: ohm and US are
// words.
enum { OUT_LEN = 64 };
static int is_unit(const char *w, size_t n, int fold, char *out)
{
	for (size_t u = 0; u < sizeof units / sizeof *units; u++) {
		const char *sym = units[u].sym;
		size_t len = strlen(sym);
		int ufold = fold > 0 && strcmp(sym, "Ohm") != 0 &&
			    strcmp(sym, "degC") != 0;

		if (same(w, n, sym, ufold)) {
			(void)snprintf(out, OUT_LEN, "%s", sym);
			return 1;
		}
		for (size_t k = 0; units[u].prefixed && len < n &&
				   k < sizeof prefixes / sizeof *prefixes;
		     k++) {
			const char *p = prefixes[k].sym;

			if (same(w, n - len, p, fold > 1 && *p != 'u') &&
			    same(w + n - len, len, sym, ufold)) {
				(void)snprintf(out, OUT_LEN, "%s%s", p, sym);
				return 1;
			}
		}
	}
	return 0;
}

// Whether the n bytes at w are a unit written with a sign past ASCII;
// the unit in ASCII into out, of OUT_LEN bytes.
static int is_sign_unit(const char *w, size_t n, char *out)
{
	static const char *const ascii[][2] = { { MU, "u" },
						{ MICRO, "u" },
						{ OHM, "Ohm" },
						{ OHM_SIGN, "Ohm" },
						{ DEGREE, "deg" } };
	char s[OUT_LEN] = "";
	size_t len = 0;
	int sign = 0;

	for (size_t i = 0; i < n;) {
		size_t k = 0;
		size_t ns = sizeof ascii / sizeof *ascii;

		while (k < ns && (strlen(ascii[k][0]) > n - i ||
				  strncmp(w + i, ascii[k][0],
					  strlen(ascii[k][0])) != 0)) {
			k++;
		}
		if (len + 4 > sizeof s) {
			return 0;
		}
		if (k < ns) {
			(void)strcpy(s + len, ascii[k][1]);
			len += strlen(ascii[k][1]);
			i += strlen(ascii[k][0]);
			sign = 1;
		} else {
			s[len++] = w[i++];
			s[len] = '\0';
		}
	}
	return sign && is_unit(s, len, 0, out);
}

// Whether c may stand in a word: a letter, a digit, _, or a byte of a
// letter of UTF-8.
static int word_byte(char c)
{
	return isalnum((unsigned char)c) || c == '_' ||
	       (unsigned char)c >= 0x80;
}

// The length of the number at s: digits, then a point and digits.
static size_t number_len(const char *s)
{
	size_t n = strspn(s, "0123456789");

	if (n && s[n] == '.' && isdigit((unsigned char)s[n + 1])) {
		n += 1 + strspn(s + n + 1, "0123456789");
	}
	return n;
}

// Whether the blank-separated word of s round s + at, less the marks
// round it, is the name of a net.
static int in_net_name(const struct check *ck, const char *s, size_t at)
{
	size_t a = at;
	size_t b = at;

	while (a > 0 && s[a - 1] != ' ' && s[a - 1] != '\t') {
		a--;
	}
	b += strcspn(s + b, " \t");
	while (a < b && strchr("(\"'", s[a])) {
		a++;
	}
	while (b > a && strchr(",.;:)\"'", s[b - 1])) {
		b--;
	}
	for (size_t t = 0; t < ck->nnets; t++) {
		if (same(s + a, b - a, ck->nets[t], 0)) {
			return 1;
		}
	}
	return 0;
}

// Tells each number and unit of s that is not as SI writes it: in a
// text (blank set), a blank between them; in a value, none; the unit's
// letters in their case; all in ASCII.  what says whose s is, at line
// (0 for none).
static void check_units(const struct check *ck, const char *s, int blank,
			const char *what, int line)
{
	for (size_t i = 0; s[i]; i++) {
		size_t num = 0;
		size_t gap = 0;
		size_t end = 0;
		char unit[OUT_LEN];
		const char *why = NULL;

		if (!isdigit((unsigned char)s[i]) ||
		    (i > 0 && (word_byte(s[i - 1]) || s[i - 1] == '.'))) {
			continue;
		}
		num = number_len(s + i);
		gap = strspn(s + i + num, " ");
		end = i + num + gap;
		while (s[end] && word_byte(s[end]) &&
		       !isdigit((unsigned char)s[end]) && s[end] != '_') {
			end++;
		}
		if (end == i + num + gap || word_byte(s[end])) {
			i += num - 1;
			continue;
		}
		if (is_unit(s + i + num + gap, end - i - num - gap, 0, unit)) {
			if (blank && !gap) {
				why = "a blank between number and unit";
			}
			if (!blank && gap) {
				why = "no blank in a value";
			}
		} else if (is_sign_unit(s + i + num + gap, end - i - num - gap,
					unit)) {
			why = "the unit in ASCII";
		} else if (end - i - num - gap >= 2 &&
			   (is_unit(s + i + num + gap, end - i - num - gap, 1,
				    unit) ||
			    is_unit(s + i + num + gap, end - i - num - gap, 2,
				    unit))) {
			why = "the unit in its case";
		}
		if (why && !(blank && in_net_name(ck, s, i))) {
			char msg[MSG_LEN];

			xsnprintf(msg, "%.400s: %.*s: write %.*s%s%s, %s", what,
				  (int)(end - i), s + i, (int)num, s + i,
				  blank ? " " : "", unit, why);
			caution(ck, line, msg);
		}
		i = end - 1;
	}
}

// The values of resistors, capacitors and inductors (parts whose
// designators' letters are R, C, L): the unit of each (none, for a
// resistor), and its multipliers, the least first; IEC 60062's letters
// R K M G for a resistor, SI's prefixes for the others (no mF: a
// capacitor's value runs on in uF); top, the index of the first
// multiplier whose numbers may be 1000 and above.
struct kind {
	const char *letters, *unit;
	const char *mult[6];
	int power[6];
	size_t top;
};
static const struct kind kinds[] = {
	{ "R", "", { "R", "K", "M", "G", NULL }, { 0, 3, 6, 9 }, 3 },
	{ "C", "F", { "p", "n", "u", "", NULL }, { -12, -9, -6, 0 }, 2 },
	{ "L",
	  "H",
	  { "p", "n", "u", "m", "", NULL },
	  { -12, -9, -6, -3, 0 },
	  4 },
};

// The kind of part q, NULL for none of kinds.
static const struct kind *kind_of(const struct part *q)
{
	size_t letters = strcspn(q->ref, "0123456789");

	for (size_t i = 0; i < sizeof kinds / sizeof *kinds; i++) {
		if (same(q->ref, letters, kinds[i].letters, 0)) {
			return &kinds[i];
		}
	}
	return NULL;
}

// Of a value's multiplier and unit, the n bytes at w, written otherwise
// (another case, a Greek mu or micro sign, mF, no unit, ohms), its power of
// ten into *power; 0 if it is none of these.
static int loose_mult(const struct kind *k, const char *w, size_t n, int *power)
{
	static const struct {
		const char *sym;
		int power;
	} loose[] = { { "", 0 },      { "r", 0 },     { OHM, 0 },
		      { "k", 3 },     { "k" OHM, 3 }, { "K" OHM, 3 },
		      { "M" OHM, 6 }, { "g", 9 } };
	size_t u = strlen(k->unit);

	if (!u) {
		for (size_t i = 0; i < sizeof loose / sizeof *loose; i++) {
			if (same(w, n, loose[i].sym, 0)) {
				*power = loose[i].power;
				return 1;
			}
		}
		return 0;
	}
	if (n >= u && same(w + n - u, u, k->unit, 1)) {
		n -= u; // The unit, in either case.
	}
	if (!n) {
		return 0; // A number alone, or of the unit alone: of no power.
	}
	for (size_t i = 0; i < sizeof prefixes / sizeof *prefixes; i++) {
		if ((same(w, n, prefixes[i].sym, 1) && prefixes[i].power < 0) ||
		    same(w, n, prefixes[i].sym, 0)) {
			*power = prefixes[i].power;
			return 1;
		}
	}
	if (same(w, n, MU, 0) || same(w, n, MICRO, 0)) {
		*power = -6;
		return 1;
	}
	return 0;
}

// A value of a kind read: the lengths of its number, of its number and
// multiplier and unit, and of the digits after them (of the letter for
// the point, 4K7); the number, its power of ten, and whether it is of
// the one form (1), another (2), or no number and unit (-1), or no
// multiplier and unit known (0).
struct reading {
	size_t num, end, tail;
	double x;
	int power, ok;
};

// Reads value v of kind k into *r: a number, at least 1 and below 1000
// (less only of the least multiplier, more only from multiplier top,
// or 0), then its multiplier and unit as kinds has them, is the one
// form; the letter for the point (4K7) another.
static void read_value(const struct kind *k, const char *v, struct reading *r)
{
	memset(r, 0, sizeof *r);
	r->num = number_len(v);
	r->end = r->num;
	while (v[r->end] && word_byte(v[r->end]) &&
	       !isdigit((unsigned char)v[r->end])) {
		r->end++;
	}
	r->tail = strspn(v + r->end, "0123456789");
	if (!r->num || word_byte(v[r->end + r->tail]) ||
	    (r->tail && memchr(v, '.', r->num))) {
		r->ok = -1; // Not a number and a unit: no telling what it is.
		return;
	} else {
		char buf[MSG_LEN];

		xsnprintf(buf, "%.*s%s%.*s", (int)r->num, v, r->tail ? "." : "",
			  (int)r->tail, v + r->end);
		r->x = strtod(buf, NULL);
	}
	for (size_t m = 0; !r->ok && k->mult[m]; m++) {
		size_t len = strlen(k->mult[m]) + strlen(k->unit);
		char sym[OUT_LEN];

		(void)snprintf(sym, sizeof sym, "%s%s", k->mult[m], k->unit);
		if (len && same(v + r->num, r->end - r->num, sym, 0)) {
			r->power = k->power[m];
			r->ok = !r->tail &&
				(r->x == 0 || ((r->x >= 1 || m == 0) &&
					       (r->x < 1000 || m >= k->top)));
			r->ok = r->ok ? 1 : 2;
		}
	}
	if (!r->ok && loose_mult(k, v + r->num, r->end - r->num, &r->power)) {
		r->ok = 2;
	}
}

// Tells the value of part q if it is a resistor's, a capacitor's or an
// inductor's and starts with a digit, but its first word is not of the
// one form, as read_value has it, then nothing, or a mark.  Its other
// words are checked as check_units does.
static void check_value(const struct check *ck, const struct part *q)
{
	const char *v = q->value;
	const struct kind *k = kind_of(q);
	struct reading r;
	char what[MSG_LEN];

	if (!v) {
		return;
	}
	xsnprintf(what, "%.400s value %.1000s", q->ref, v);
	if (!k || !isdigit((unsigned char)v[0])) {
		check_units(ck, v, 0, what, 0);
		return;
	}
	read_value(k, v, &r);
	if (r.ok == 1) {
		check_units(ck, v + r.end + r.tail, 0, what, 0);
		return;
	}
	if (r.ok == 2) {
		char msg[MSG_LEN];
		size_t m = 0;
		double x = r.x * pow(10, r.power - k->power[0]);

		while (m < k->top && x >= 1000) {
			x /= 1000;
			m++;
		}
		if (k->power[m] == r.power) {
			xsnprintf(msg, "%.1000s: write %.*s%s%.*s%s%s", what,
				  (int)r.num, v, r.tail ? "." : "", (int)r.tail,
				  v + r.end, k->mult[m], k->unit);
		} else {
			xsnprintf(msg, "%.1000s: write %.6g%s%s", what, x,
				  k->mult[m], k->unit);
		}
		caution(ck, 0, msg);
	} else {
		char msg[MSG_LEN];

		xsnprintf(msg, "%.1000s: write a number, then %s", what,
			  k->unit[0] ? "an SI prefix and the unit" :
				       "R, K, M or G");
		caution(ck, 0, msg);
	}
	check_units(ck, v + r.end + r.tail, 0, what, 0);
}

// Marks in pinned each net named by a pin, NAME.PIN, NAME the name of
// a part with a pin on it.
static void auto_named(const struct check *ck, char *pinned)
{
	memset(pinned, 0, ck->nnets + 1);
	for (size_t i = 0; i < ck->npins; i++) {
		const struct pin *p = &ck->pins[i];
		const char *name = p->net;

		for (size_t j = 0; name && j < ck->nparts; j++) {
			const struct part *q = &ck->parts[j];
			size_t len = q->name ? strlen(q->name) : 0;

			if (len && !strcmp(q->ref, p->ref) &&
			    !strncmp(name, q->name, len) && name[len] == '.' &&
			    !strchr(name + len + 1, '.')) {
				pinned[p->at] = 1;
			}
		}
	}
}

// Marks in confirmed each net whose name is the name of a pin on it,
// as the key pins of the pin's part gives it: a name chosen on purpose.
static void pin_confirmed(const struct check *ck, char *confirmed)
{
	memset(confirmed, 0, ck->nnets + 1);
	for (size_t j = 0; j < ck->nparts; j++) {
		const struct part *q = &ck->parts[j];
		char **name = NULL;
		char **num = NULL;
		size_t n = pin_list(q->pins, &name, &num);

		for (size_t i = 0; n && i < ck->npins; i++) {
			const struct pin *p = &ck->pins[i];

			if (!p->net || strcmp(p->ref, q->ref) != 0) {
				continue;
			}
			for (size_t k = 0; k < n; k++) {
				if (!strcmp(num[k], p->num) &&
				    !strcmp(name[k], p->net)) {
					confirmed[p->at] = 1;
				}
			}
		}
		free_pin_list(name, num, n);
	}
}

// Whether names a and b are one edit apart, an edit of those a typo
// makes and a family of names does not: two neighbouring characters
// swapped, not both digits; a character not a digit left out; or a
// letter in the other case, or - for _.
static int one_edit(const char *a, const char *b)
{
	size_t la = strlen(a);
	size_t lb = strlen(b);
	size_t i = 0;

	if (la < lb) {
		const char *t = a;

		a = b;
		b = t;
		la = lb;
		lb = strlen(b);
	}
	while (i < lb && a[i] == b[i]) {
		i++;
	}
	if (la == lb + 1) {
		return !strcmp(a + i + 1, b + i) &&
		       !isdigit((unsigned char)a[i]);
	}
	if (la != lb || i == la) {
		return 0;
	}
	if (!strcmp(a + i + 1, b + i + 1)) {
		unsigned char x = (unsigned char)a[i];
		unsigned char y = (unsigned char)b[i];

		return (isalpha(x) && tolower(x) == tolower(y)) ||
		       (x == '-' && y == '_') || (x == '_' && y == '-');
	}
	return i + 1 < la && a[i] == b[i + 1] && a[i + 1] == b[i] &&
	       !strcmp(a + i + 2, b + i + 2) &&
	       !(isdigit((unsigned char)a[i]) &&
		 isdigit((unsigned char)a[i + 1]));
}

// Whether names a and b, of one length, differ in one character alone.
static int one_other(const char *a, const char *b)
{
	size_t differ = 0;

	if (strlen(a) != strlen(b)) {
		return 0;
	}
	for (; *a; a++, b++) {
		differ += *a != *b;
	}
	return differ == 1;
}

// Tells each two nets named by labels or flags one edit apart, one name
// written once or not at all, or one character apart, one name written
// once and the other more often; but for two each named as a pin on it
// is; and each net named by a pin that reaches a power input.
static void check_names(const struct check *ck)
{
	char *pinned = xmalloc(ck->nnets + 1);
	char *confirmed = xmalloc(ck->nnets + 1);
	char msg[MSG_LEN];

	auto_named(ck, pinned);
	pin_confirmed(ck, confirmed);
	for (size_t a = 0; a < ck->nnets; a++) {
		for (size_t b = a + 1; !pinned[a] && b < ck->nnets; b++) {
			if (confirmed[a] && confirmed[b]) {
				continue;
			}
			if (!pinned[b] &&
			    (ck->labels[a] < 2 || ck->labels[b] < 2) &&
			    one_edit(ck->nets[a], ck->nets[b])) {
				xsnprintf(msg,
					  "nets %.1000s and %.1000s are one "
					  "edit apart",
					  ck->nets[a], ck->nets[b]);
				caution(ck, 0, msg);
			} else if (!pinned[b] &&
				   one_other(ck->nets[a], ck->nets[b]) &&
				   ((ck->labels[a] == 1 && ck->labels[b] > 1) ||
				    (ck->labels[b] == 1 && ck->labels[a] > 1))) {
				xsnprintf(msg,
					  "nets %.1000s and %.1000s are one "
					  "character apart, and %.1000s is "
					  "written once",
					  ck->nets[a], ck->nets[b],
					  ck->nets[ck->labels[a] == 1 ? a : b]);
				caution(ck, 0, msg);
			}
		}
	}
	for (size_t i = 0; i < ck->npins; i++) {
		const struct pin *p = &ck->pins[i];
		int first = 1;

		if (!p->net || p->type != PWRIN || !pinned[p->at]) {
			continue;
		}
		for (size_t j = 0; j < i; j++) {
			first = first &&
				!(ck->pins[j].net && ck->pins[j].at == p->at &&
				  ck->pins[j].type == PWRIN);
		}
		if (first) {
			xsnprintf(msg,
				  "net %.1000s is named by a pin, and reaches "
				  "power input %.400s.%.100s",
				  ck->nets[p->at], p->ref, p->num);
			caution(ck, 0, msg);
		}
	}
	free(pinned);
	free(confirmed);
}

// The quantity of a rating, a number, a blank or none, and unit u (V,
// W) with a prefix or none, into *v; 0 if it is none.
static int rating_in(const char *r, char u, double *v)
{
	size_t num = number_len(r);
	size_t gap = num ? strspn(r + num, " ") : 0;
	size_t end = num + gap;
	char unit[OUT_LEN];

	while (r[end] && word_byte(r[end])) {
		end++;
	}
	if (!num || !is_unit(r + num + gap, end - num - gap, 0, unit) ||
	    unit[strlen(unit) - 1] != u) {
		return 0;
	}
	*v = strtod(r, NULL);
	for (size_t k = 0;
	     strlen(unit) > 1 && k < sizeof prefixes / sizeof *prefixes; k++) {
		if (same(unit, strlen(unit) - 1, prefixes[k].sym, 0)) {
			*v *= pow(10, prefixes[k].power);
		}
	}
	return 1;
}

// The voltage of net t into *v; 0 if it has none.
static int net_volts(const struct check *ck, size_t t, double *v)
{
	for (size_t k = 0; k < ck->nvolt; k++) {
		if (!strcmp(ck->volt_net[k], ck->nets[t])) {
			*v = ck->volt[k];
			return 1;
		}
	}
	return 0;
}

// Tells each capacitor (a part whose designator's letters are C) on a
// net of a voltage: a fault if the voltage across it is rule capderate
// of its rating or more (one with no rating in volts is told by
// check_fields).  The
// voltage across it is the greatest difference of the voltages of the
// nets of its pins, and if a pin is on a net of none, or on no net, the
// greatest voltage (in size) of the others.
static void check_ratings(struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];
		double hi = 0;
		double lo = 0;
		double across = 0;
		double rated = 0;
		int known = 0;
		int unknown = 0;

		if (!same(q->ref, strcspn(q->ref, "0123456789"), "C", 0)) {
			continue;
		}
		for (size_t j = 0; j < ck->npins; j++) {
			const struct pin *p = &ck->pins[j];
			double v = 0;

			if (strcmp(p->ref, q->ref) != 0) {
				continue;
			}
			if (!p->net || !net_volts(ck, p->at, &v)) {
				unknown = 1;
				continue;
			}
			hi = known && hi > v ? hi : v;
			lo = known && lo < v ? lo : v;
			known = 1;
		}
		across = hi - lo;
		if (unknown) {
			across = fmax(across, fmax(fabs(hi), fabs(lo)));
		}
		if (!known || !(across > 0)) {
			continue;
		}
		if (!q->rating || !rating_in(q->rating, 'V', &rated)) {
			continue; // Told by check_fields.
		}
		if (across >= ck->capderate * rated) {
			char msg[MSG_LEN];

			xsnprintf(msg,
				  "%.400s has %g V across it, not below "
				  "capderate %g of its rating, %.400s",
				  q->ref, across, ck->capderate, q->rating);
			fault(ck, msg);
		}
	}
}

// Of value v, the length of its first word into *first, and its words
// after it but those that are a rating in watts into rest (a blank
// before each), of MSG_LEN bytes; whether one of those is a rating of
// want watts.
static int power_words(const char *v, double want, size_t *first, char *rest)
{
	const char *s = v + strcspn(v, " \t");
	int has = 0;

	*first = (size_t)(s - v);
	rest[0] = 0;
	while (*(s += strspn(s, " \t"))) {
		size_t n = strcspn(s, " \t");
		char word[MSG_LEN];
		double w = 0;

		xsnprintf(word, "%.*s", (int)n, s);
		if (rating_in(word, 'W', &w)) {
			has = has || fabs(w - want) <= 1e-9 * want;
		} else if (strlen(rest) + n + 2 < MSG_LEN) {
			(void)strcat(rest, " ");
			(void)strncat(rest, s, n);
		}
		s += n;
	}
	return has;
}

// Tells the value of a resistor (a part whose designator's letters are
// R) rated rule rpower or more in watts (field rating) if no word of it
// after its first is its rating.
static void check_power(const struct check *ck, const struct part *q)
{
	const struct kind *k = kind_of(q);
	double rated = 0;
	size_t first = 0;
	char rest[MSG_LEN];
	char msg[MSG_LEN];

	if (!q->value || !k || strcmp(k->letters, "R") != 0 || !q->rating ||
	    !rating_in(q->rating, 'W', &rated) || rated < ck->rpower ||
	    power_words(q->value, rated, &first, rest)) {
		return;
	}
	xsnprintf(msg,
		  "%.400s value %.1000s: write %.*s %gW%s, its "
		  "rating %.400s",
		  q->ref, q->value, (int)first, q->value, rated, rest,
		  q->rating);
	caution(ck, 0, msg);
}

// Whether the n bytes at d are NP0 or C0G, one dielectric, in any case.
static int class1(const char *d, size_t n)
{
	return same(d, n, "NP0", 1) || same(d, n, "C0G", 1);
}

// Tells the value of a capacitor (a part whose designator's letters are
// C) of field dielectric if it does not say it: of tantalum, its first
// word ending in -T and its rating in volts (field rating; any number
// if it has none); of another, a word after its first the dielectric
// (NP0 or C0G for either), but of X7R or X5R, or of NP0 or C0G below
// 1 nF.
static void check_dielectric(const struct check *ck, const struct part *q)
{
	const struct kind *k = kind_of(q);
	const char *v = q->value;
	const char *d = q->dielectric;
	char what[MSG_LEN];
	char msg[MSG_LEN];
	size_t first = 0;

	if (!v || !d || !k || strcmp(k->letters, "C") != 0) {
		return;
	}
	first = strcspn(v, " \t");
	xsnprintf(what, "%.400s value %.1000s", q->ref, v);
	if (same(d, strlen(d), "tantalum", 1)) {
		double rated = 0;
		int known = q->rating && rating_in(q->rating, 'V', &rated);
		const char *t = NULL;
		size_t base = first;
		char want[OUT_LEN];

		for (size_t i = 0; i + 1 < first; i++) {
			if (v[i] == '-' && v[i + 1] == 'T') {
				t = v + i;
				base = i;
			}
		}
		(void)snprintf(want, sizeof want, "-T%g", rated);
		if (t && known && same(t, first - base, want, 0)) {
			return;
		}
		if (t && !known && number_len(t + 2) > 0 &&
		    base + 2 + number_len(t + 2) == first) {
			return;
		}
		if (known) {
			xsnprintf(msg,
				  "%.1000s: write %.*s%s%s, of a "
				  "tantalum capacitor rated %.400s",
				  what, (int)base, v, want, v + first,
				  q->rating);
		} else {
			xsnprintf(msg,
				  "%.1000s: write %.*s-T and its "
				  "rating in volts, of a tantalum capacitor",
				  what, (int)base, v);
		}
		caution(ck, 0, msg);
		return;
	}
	if (same(d, strlen(d), "X7R", 1) || same(d, strlen(d), "X5R", 1)) {
		return;
	}
	if (class1(d, strlen(d))) {
		struct reading r;

		read_value(k, v, &r);
		if (r.ok > 0 && r.x * pow(10, r.power + 9) < 1 - 1e-9) {
			return;
		}
	}
	for (const char *s = v + first; *(s += strspn(s, " \t"));) {
		size_t n = strcspn(s, " \t");

		if (same(s, n, d, 1) ||
		    (class1(d, strlen(d)) && class1(s, n))) {
			return;
		}
		s += n;
	}
	xsnprintf(msg, "%.1000s: write %.*s %.100s%s, its dielectric", what,
		  (int)first, v, d, v + first);
	caution(ck, 0, msg);
}

// Whether part q has a pin on a net that holds a pin of another part.
static int joins_another(const struct check *ck, const struct part *q)
{
	for (size_t i = 0; i < ck->npins; i++) {
		const struct pin *p = &ck->pins[i];

		if (!p->net || strcmp(p->ref, q->ref) != 0) {
			continue;
		}
		for (size_t j = 0; j < ck->npins; j++) {
			if (ck->pins[j].net && ck->pins[j].at == p->at &&
			    strcmp(ck->pins[j].ref, q->ref) != 0) {
				return 1;
			}
		}
	}
	return 0;
}

// Warns of each fitted part (not dnp yes) with pins, none of them on a
// net that reaches another part.
static void check_stray(const struct check *ck)
{
	char msg[MSG_LEN];

	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];
		int pins = 0;

		for (size_t j = 0; !pins && j < ck->npins; j++) {
			pins = !strcmp(ck->pins[j].ref, q->ref);
		}
		if (pins && !q->dnp && !joins_another(ck, q)) {
			xsnprintf(msg,
				  "%.400s is fitted, and no pin of it reaches "
				  "another part",
				  q->ref);
			caution(ck, 0, msg);
		}
	}
}

// Warns of each net of class power or power.NAME, named by a label or
// flag (not by a pin), but a ground (its name holding GND), with no
// volt record.
static void check_volt_given(const struct check *ck)
{
	char *pinned = xmalloc(ck->nnets + 1);
	char msg[MSG_LEN];
	double v = 0;

	auto_named(ck, pinned);
	for (size_t t = 0; t < ck->nnets; t++) {
		if (ck->power[t] && !pinned[t] && !strstr(ck->nets[t], "GND") &&
		    !net_volts(ck, t, &v)) {
			xsnprintf(msg, "power net %.1000s has no volt",
				  ck->nets[t]);
			caution(ck, 0, msg);
		}
	}
	free(pinned);
}

// Whether an mpn record of mpns names a part number: a first word with
// a letter or digit, not none.
static int numbered(const char *mpns)
{
	const char *m = mpns;

	while (m && *m) {
		size_t k = strcspn(m, " ");
		const char *v = m + k + strspn(m + k, " ");
		size_t n = strcspn(v, " ");

		if (!strncmp(m, "mpn", k) && k == strlen("mpn") &&
		    !(n == 4 && !strncmp(v, "none", 4))) {
			for (size_t i = 0; i < n; i++) {
				if (isalnum((unsigned char)v[i])) {
					return 1;
				}
			}
		}
		m = v + n + strspn(v + n, " ");
	}
	return 0;
}

// Warns if no part is the bare board (of the symbol pcb), and of each
// such part off the bill of materials or of no part number.
static void check_bare_board(const struct check *ck)
{
	char msg[MSG_LEN];
	int seen = 0;

	for (size_t i = 0; i < ck->nparts; i++) {
		const struct part *q = &ck->parts[i];

		if (strcmp(q->type, "pcb") != 0) {
			continue;
		}
		seen = 1;
		if (!q->listed) {
			xsnprintf(msg,
				  "%.400s, the bare board, is off the bill of "
				  "materials",
				  q->ref);
			caution(ck, 0, msg);
		} else if (!numbered(q->mpns)) {
			xsnprintf(msg,
				  "%.400s, the bare board, has no part number "
				  "(mpn)",
				  q->ref);
			caution(ck, 0, msg);
		}
	}
	if (!seen) {
		caution(ck, 0, "no part is the bare board (symbol pcb)");
	}
}

// Tells what the values and texts write otherwise than as they should.
static void check_texts(const struct check *ck)
{
	for (size_t i = 0; i < ck->nparts; i++) {
		check_value(ck, &ck->parts[i]);
		check_power(ck, &ck->parts[i]);
		check_dielectric(ck, &ck->parts[i]);
	}
	for (size_t i = 0; i < ck->ntexts; i++) {
		check_units(ck, ck->texts[i].text, 1, ck->texts[i].what,
			    ck->texts[i].line);
	}
}

int main(int argc, char **argv)
{
	struct check ck = { .file = "stdin", .capderate = 1, .rpower = 0.25 };
	int strict = argc > 1 && !strcmp(argv[1], "-w");

	argc -= strict;
	argv += strict;
	if (argc > 2 || (argc == 2 && argv[1][0] == '-')) {
		(void)fprintf(stderr, "usage: schcheck [-w] [FILE.nl]\n");
		return 2;
	}
	if (argc == 2) {
		FILE *in = fopen(argv[1], "r");

		if (!in) {
			(void)fprintf(stderr, "%s: cannot read\n", argv[1]);
			return 2;
		}
		ck.file = argv[1];
		read_netlist(&ck, in);
		(void)fclose(in);
	} else {
		read_netlist(&ck, stdin);
	}
	check_parts(&ck);
	check_types(&ck);
	check_fields(&ck);
	check_lines(&ck);
	check_tables(&ck);
	check_ratings(&ck);
	check_names(&ck);
	check_texts(&ck);
	check_stray(&ck);
	check_volt_given(&ck);
	check_bare_board(&ck);
	note_untested(&ck);
	for (size_t i = 0; i < ck.nparts; i++) {
		free(ck.parts[i].ref);
		free(ck.parts[i].type);
		free(ck.parts[i].pins);
		free(ck.parts[i].table);
		free(ck.parts[i].tpins);
		free(ck.parts[i].untested);
		free(ck.parts[i].types);
		free(ck.parts[i].value);
		free(ck.parts[i].rating);
		free(ck.parts[i].dielectric);
		free(ck.parts[i].name);
		free(ck.parts[i].footprint);
		free(ck.parts[i].mpns);
		for (size_t f = 0; f < ck.parts[i].nfields; f++) {
			free(ck.parts[i].fields[f]);
		}
		free((void *)ck.parts[i].fields);
	}
	free(ck.parts);
	for (size_t i = 0; i < ck.nrequire; i++) {
		free(ck.require[i]);
	}
	free((void *)ck.require);
	for (size_t i = 0; i < ck.npins; i++) {
		free(ck.pins[i].ref);
		free(ck.pins[i].num);
	}
	free(ck.pins);
	for (size_t i = 0; i < ck.nnets; i++) {
		free(ck.nets[i]);
	}
	free((void *)ck.nets);
	free(ck.power);
	for (size_t i = 0; i < ck.nvolt; i++) {
		free(ck.volt_net[i]);
	}
	free((void *)ck.volt_net);
	free(ck.volt);
	for (size_t i = 0; i < ck.ntexts; i++) {
		free(ck.texts[i].what);
		free(ck.texts[i].text);
	}
	free(ck.texts);
	return ck.faults || (strict && warned);
}
