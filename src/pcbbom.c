// SPDX-License-Identifier: GPL-3.0-only
// pcbbom.c -- Write the bill of materials of a board
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbbom [-L LIB]... board.pcb < board.layout > bom.csv
//
// Reads the source (pcb(5)), its netlist and footprints, and the layout,
// and writes the bill of materials as CSV (RFC 4180): a row for each
// set of parts of one value, footprint and fields, the parts of the
// bill of materials alone (board no) and of unplaced groups among them,
// but none the schematic leaves off it (bom no).
// The columns are Designator (the designators of the set, comma
// separated), Comment (the value as shown_value has it by the
// designator: 10U of a capacitor as 10, mu, F), Footprint, Quantity, and
// then one for each name of a field of any part, headed by the name, in
// the order the netlist first gives them; a part without the field leaves
// it empty.  The rows are in the order of their first parts in the
// netlist, and the designators of a row too; the rows of the parts not
// fitted (dnp) come last, their Quantity DNP.  No field is interpreted.

#include "pcbsrc.h"
#include "util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The bill under way: the parts in the order of the netlist, the names
// of the fields, and the row of each part (the index of the first part
// of its row).
struct bom {
	const struct pcb_part **part;
	size_t npart;
	const char **name;
	size_t nname;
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
	return q->given ? q->given->name : "";
}

// Whether p and q go in one row: of one value, footprint and fields,
// both fitted or neither.
static int same_row(const struct bom *m, const struct pcb_part *p,
		    const struct pcb_part *q)
{
	if (p->dnp != q->dnp || strcmp(value_of(p), value_of(q)) != 0 ||
	    strcmp(footprint_of(p), footprint_of(q)) != 0) {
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
// the bill of materials (bom no, of the part or its footprint), in the order of the netlist, and the
// names of their fields in the order of first sight.
static void gather(const struct pcb *b, struct bom *m)
{
	m->part = (const struct pcb_part **)xcalloc(b->npart + b->noff + 1,
						    sizeof *m->part);
	m->npart = 0;
	for (size_t i = 0; i < b->npart + b->noff; i++) {
		const struct pcb_part *q = i < b->npart ? &b->part[i] :
							  &b->off[i - b->npart];

		if (!q->nobom && !(q->fp && q->fp->nobom)) {
			m->part[m->npart++] = q;
		}
	}
	qsort((void *)m->part, m->npart, sizeof *m->part, by_seq);
	m->name = (const char **)xcalloc(1, sizeof *m->name);
	for (size_t i = 0; i < m->npart; i++) {
		const struct pcb_part *q = m->part[i];

		for (size_t f = 0; f < q->nfield; f++) {
			const char *name = q->field[2 * f];
			size_t k = 0;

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

// Writes the row of the first part r.
static void write_row(const struct bom *m, size_t r)
{
	const struct pcb_part *q = m->part[r];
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
	for (size_t k = 0; k < m->nname; k++) {
		(void)putchar(',');
		csv_put(stdout, field_of(q, m->name[k]));
	}
	end_line();
}

static void write_bom(const struct bom *m)
{
	(void)fputs("Designator,Comment,Footprint,Quantity", stdout);
	for (size_t k = 0; k < m->nname; k++) {
		(void)putchar(',');
		csv_put(stdout, m->name[k]);
	}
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
		"usage: pcbbom [-L LIB]... board.pcb < board.layout > bom.csv";
	struct pcb b;
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 0 };
	struct bom m = { NULL, 0, NULL, 0, NULL };
	int i = 1;
	int failed = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	memset(&b, 0, sizeof b);
	pcb_read(&b, argv[i], &lib, stdin, NULL);
	gather(&b, &m);
	write_bom(&m);
	if (fflush(stdout) || ferror(stdout)) {
		pcb_die("pcbbom: cannot write");
	}
	failed = b.failed;
	free((void *)m.part);
	free((void *)m.name);
	free(m.row);
	pcb_free(&b);
	pcb_free_lib(&lib);
	return failed;
}
