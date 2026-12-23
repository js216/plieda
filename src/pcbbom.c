// SPDX-License-Identifier: GPL-3.0-only
// pcbbom.c -- Write the bill of materials of a board
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: pcbbom [-a] [-L LIB]... board.pcb > bom.csv
//
// Reads the source (pcb(5)), its netlist and footprints, and writes
// the bill of materials as CSV (RFC 4180): a row for each set of parts
// bought alike, of one value, footprint, fields (but note) and mpns
// whatever their symbols, the parts of the bill of materials alone (board no) among
// them, but none the schematic leaves off it (bom no).
// The columns are Designator (the designators of the set, comma
// separated), Comment (the value as shown_value has it by the
// designator: 10U of a capacitor as 10, mu, F), Footprint, Quantity,
// MPN and Supplier Part # (the name and supplier of the chosen mpn, the
// first tested, else the first), then one for each name of a field of
// any part but note, headed by the name, in the order the netlist
// first gives them, a part without the field leaving it empty, and six for each
// mpn, by rank: its name and subfields.  The rows are in the order of
// their first parts in the netlist, and the designators of a row too;
// the rows of the parts not fitted (dnp) come last, their Quantity DNP.
// No field is interpreted but note, which is left off.
// The last column, Status, is tested, or untested and what of the
// row's parts is (their symbols, pin tables, footprints).
// With -a, the assembler's bill of materials: only the parts the
// supplier assembles, those pcbcpl places (pcb_assembled), in rows as
// the bill of materials has them, of the same columns.

#include "pcbsrc.h"
#include "util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { STATUS_LEN = 1024 }; // Room for what of a part is untested.

// The bill under way: the parts in the order of the netlist, the names
// of the fields, and the row of each part (the index of the first part
// of its row).
struct bom {
	const struct pcb_part **part;
	size_t npart;
	const char **name;
	size_t nname;
	size_t nmpn; // The most mpns of a part.
	size_t *row;
};

// The value of the field of the name of q, or "".
static const char *field_of(const struct pcb_part *q, const char *name)
{
	for (size_t i = 0; i < q->nfield; i++) {
		if (!strcmp(q->field[2 * i], name)) {
			return q->field[(2 * i) + 1];
		}
	}
	return "";
}

static const char *value_of(const struct pcb_part *q)
{
	return q->value ? q->value : "";
}

static const char *footprint_of(const struct pcb_part *q)
{
	return q->fp ? q->fp->name : "";
}

// Whether the n mpns m and the o mpns l are alike, word for word.
static int same_mpns(const struct mpn *m, size_t n, const struct mpn *l,
		     size_t o)
{
	if (n != o) {
		return 0;
	}
	for (size_t i = 0; i < n; i++) {
		for (int k = 0; k < MPN_KEYS; k++) {
			const char *a = m[i].v[k];
			const char *c = l[i].v[k];

			if ((!a != !c) || (a && strcmp(a, c) != 0)) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether p and q go in one row, bought alike: of one value, footprint,
// fields and mpns, both fitted or neither, whatever their symbols.
static int same_row(const struct bom *m, const struct pcb_part *p,
		    const struct pcb_part *q)
{
	if (p->dnp != q->dnp || strcmp(value_of(p), value_of(q)) != 0 ||
	    strcmp(footprint_of(p), footprint_of(q)) != 0 ||
	    !same_mpns(p->mpn, p->nmpn, q->mpn, q->nmpn)) {
		return 0;
	}
	for (size_t k = 0; k < m->nname; k++) {
		if (strcmp(field_of(p, m->name[k]), field_of(q, m->name[k])) !=
		    0) {
			return 0;
		}
	}
	return 1;
}

static int by_seq(const void *lhs, const void *rhs)
{
	const struct pcb_part *const *p = (const struct pcb_part *const *)lhs;
	const struct pcb_part *const *q = (const struct pcb_part *const *)rhs;
	size_t a = (*p)->seq;
	size_t c = (*q)->seq;

	return a < c ? -1 : a > c;
}

// Gathers the parts of b, on the board and off it, but those left off
// the bill of materials (bom no, of the part or its footprint), or only
// those of them the supplier assembles if assembled, in the order of
// the netlist, and the names of their fields in the order of first
// sight.
static void gather(const struct pcb *b, struct bom *m, int assembled)
{
	m->part = (const struct pcb_part **)xcalloc(b->npart + b->noff + 1,
						    sizeof *m->part);
	m->npart = 0;
	for (size_t i = 0; i < b->npart + b->noff; i++) {
		const struct pcb_part *q = i < b->npart ? &b->part[i] :
							  &b->off[i - b->npart];

		if (assembled ? i < b->npart && pcb_assembled(q) :
				!q->nobom && !(q->fp && q->fp->nobom)) {
			m->part[m->npart++] = q;
		}
	}
	qsort((void *)m->part, m->npart, sizeof *m->part, by_seq);
	m->name = (const char **)xcalloc(1, sizeof *m->name);
	for (size_t i = 0; i < m->npart; i++) {
		const struct pcb_part *q = m->part[i];

		if (q->nmpn > m->nmpn) {
			m->nmpn = q->nmpn;
		}
		for (size_t f = 0; f < q->nfield; f++) {
			const char *name = q->field[2 * f];
			size_t k = 0;

			if (!strcmp(name, "note")) {
				continue; // Drawn on the schematic, not bought.
			}
			while (k < m->nname && strcmp(m->name[k], name) != 0) {
				k++;
			}
			if (k == m->nname) {
				m->name = (const char **)xrealloc(
					(void *)m->name,
					(m->nname + 1) * sizeof *m->name);
				m->name[m->nname++] = name;
			}
		}
	}
	m->row = xcalloc(m->npart + 1, sizeof *m->row);
	for (size_t i = 0; i < m->npart; i++) {
		size_t r = 0;

		while (r < i && (m->row[r] != r ||
				 !same_row(m, m->part[r], m->part[i]))) {
			r++;
		}
		m->row[i] = r;
	}
}

// Ends a line of the CSV file.
static void end_line(void)
{
	(void)fputs("\r\n", stdout);
}

// What of the parts of the row of the first part r is untested, each
// thing once, as pcb_untested has it, into buf of n bytes.
static void row_untested(const struct bom *m, size_t r, char *buf, size_t n)
{
	size_t len = 0;

	buf[0] = 0;
	for (size_t i = r; i < m->npart; i++) {
		char what[STATUS_LEN];
		char *s = what;

		if (m->row[i] != r) {
			continue;
		}
		pcb_untested(m->part[i], what, sizeof what);
		for (char *w = token(&s, ","); w; w = token(&s, ",")) {
			size_t k = strlen(w);
			const char *at = buf;
			int seen = 0;

			while (!seen && (at = strstr(at, w)) != NULL) {
				seen = (at == buf || at[-1] == ',') &&
				       (at[k] == ',' || !at[k]);
				at += k;
			}
			if (!seen && len + k + 2 < n) {
				len += (size_t)snprintf(buf + len, n - len,
							"%s%s", len ? "," : "",
							w);
			}
		}
	}
}

// Writes the row of the first part r.
static void write_row(const struct bom *m, size_t r)
{
	const struct pcb_part *q = m->part[r];
	char what[STATUS_LEN];
	char status[STATUS_LEN + sizeof "untested "];
	FILE *t = text_stream("", 0);
	char *refs = NULL;
	char *comment = NULL;
	size_t n = 0;

	if (!t) {
		die("pcbbom: cannot make a temporary file");
	}
	for (size_t i = r; i < m->npart; i++) {
		if (m->row[i] == r) {
			(void)fprintf(t, "%s%s", n ? "," : "",
				      pcb_ref(m->part[i]));
			n++;
		}
	}
	refs = stream_text(t);
	if (!refs) {
		die("pcbbom: cannot read a temporary file");
	}
	csv_put(stdout, refs);
	free(refs);
	(void)putchar(',');
	comment = shown_value(pcb_ref(q), value_of(q));
	csv_put(stdout, comment);
	free(comment);
	(void)putchar(',');
	csv_put(stdout, footprint_of(q));
	if (q->dnp) {
		printf(",DNP");
	} else {
		printf(",%zu", n);
	}
	(void)putchar(',');
	if (q->nmpn) {
		const struct mpn *c = &q->mpn[mpn_chosen(q->mpn, q->nmpn)];

		csv_put(stdout, c->v[MPN_NAME]);
		(void)putchar(',');
		csv_put(stdout, c->v[MPN_SUPPLIER] ? c->v[MPN_SUPPLIER] : "");
	} else {
		(void)putchar(',');
	}
	for (size_t k = 0; k < m->nname; k++) {
		(void)putchar(',');
		csv_put(stdout, field_of(q, m->name[k]));
	}
	for (size_t i = 0; i < m->nmpn; i++) {
		for (int k = 0; k < MPN_KEYS; k++) {
			const char *v = i < q->nmpn ? q->mpn[i].v[k] : NULL;

			if (!v && k == MPN_STATUS && i < q->nmpn) {
				v = "untested";
			}
			(void)putchar(',');
			csv_put(stdout, v ? v : "");
		}
	}
	row_untested(m, r, what, sizeof what);
	(void)snprintf(status, sizeof status, "%s%s",
		       *what ? "untested " : "tested", what);
	(void)putchar(',');
	csv_put(stdout, status);
	end_line();
}

static void write_bom(const struct bom *m)
{
	(void)fputs("Designator,Comment,Footprint,Quantity,MPN,Supplier Part #",
		    stdout);
	for (size_t k = 0; k < m->nname; k++) {
		(void)putchar(',');
		csv_put(stdout, m->name[k]);
	}
	for (size_t i = 0; i < m->nmpn; i++) {
		printf(",MPN %zu", i + 1);
		for (int k = 1; k < MPN_KEYS; k++) {
			printf(",MPN %zu %s", i + 1, mpn_key[k]);
		}
	}
	(void)fputs(",Status", stdout);
	end_line();
	// The fitted rows, then those not fitted.
	for (int dnp = 0; dnp < 2; dnp++) {
		for (size_t r = 0; r < m->npart; r++) {
			if (m->row[r] == r && !m->part[r]->dnp == !dnp) {
				write_row(m, r);
			}
		}
	}
}

int main(int argc, char **argv)
{
	static const char usage[] =
		"usage: pcbbom [-a] [-L LIB]... board.pcb > bom.csv";
	struct pcb b;
	struct bom m = { NULL, 0, NULL, 0, 0, NULL };
	int i = 1;
	int failed = 0;
	int assembled = 0;

	memset(&b, 0, sizeof b);
	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-a")) {
			assembled = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&b, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	pcb_read(&b, argv[i]);
	gather(&b, &m, assembled);
	write_bom(&m);
	if (fflush(stdout) || ferror(stdout)) {
		pcb_die("pcbbom: cannot write");
	}
	failed = b.failed;
	free((void *)m.part);
	free((void *)m.name);
	free(m.row);
	pcb_free(&b);
	return failed;
}
