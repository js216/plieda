// SPDX-License-Identifier: GPL-3.0-only
// schnet.c -- Write the netlist of a schematic
// Copyright (c) 2026 Stanford Research Systems, Inc.

// Usage: schnet [-L LIB]... sheet.sch > sheet.nl
//
// Reads the source (sch(5)) and writes its flat netlist (netlist(5)):
// a part record for each part, by its designator, a class record for
// each class of a width, a rule record for each rule, and a net record
// for each net with pins, by their numbers, with its class, then a volt
// record for each net of a voltage and a labels record of the labels
// and flags that name each net named so; a pin record
// for each pin on no net, nc if an nc mark says so, and for each number
// a pin table has nc; a group record for each group in the order of
// layout, then board, a rev record of the pages' Rev and a title
// record for each other field the title blocks agree on, the pages'
// title their Title; a layout
// record for each layout note, then a note record for each note and a
// text record for each text; and a require record of the fields the
// source requires.  Parts and pins are sorted by designator and number,
// nets by name, so the output of a source is always the same.

#include "schsrc.h"
#include "util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USAGE "usage: schnet [-L LIB]... sheet.sch > sheet.nl"

enum { DECIMAL = 10, UNTESTED_LEN = 1024 };

static const struct sch *src; // The source, for the comparisons.

// Compares designators or pin numbers as a person would: letters, then
// the number.
static int ref_cmp(const char *a, const char *b)
{
	size_t na = strcspn(a, "0123456789");
	size_t nb = strcspn(b, "0123456789");
	int c = strncmp(a, b, na < nb ? na : nb);
	long x = 0;
	long y = 0;

	if (c || na != nb) {
		return c ? c : na < nb ? -1 : 1;
	}
	x = strtol(a + na, NULL, DECIMAL);
	y = strtol(b + nb, NULL, DECIMAL);
	return x != y ? (x < y ? -1 : 1) : strcmp(a, b);
}

static int by_ref(const void *lhs, const void *rhs)
{
	const size_t *a = lhs;
	const size_t *b = rhs;

	return ref_cmp(src->part[*a].ref, src->part[*b].ref);
}

static int by_pin(const void *lhs, const void *rhs)
{
	const struct sch_end *a = lhs;
	const struct sch_end *b = rhs;
	const struct sch_part *p = &src->part[a->part];
	const struct sch_part *q = &src->part[b->part];
	int c = ref_cmp(p->ref, q->ref);

	return c ? c :
		   ref_cmp(p->sym->pin[a->pin].num, q->sym->pin[b->pin].num);
}

static int by_name(const void *lhs, const void *rhs)
{
	const size_t *a = lhs;
	const size_t *b = rhs;

	return strcmp(src->net[*a].name, src->net[*b].name);
}

// Writes the numbers of the pins of y named in the list names, a comma
// between.
static void put_swap(const struct sch_sym *y, const char *names)
{
	char *buf = xstrdup(names);
	char *s = buf;
	int first = 1;

	printf(" swap ");
	for (char *w = token(&s, " "); w; w = token(&s, " ")) {
		for (size_t p = 0; p < y->npin; p++) {
			if (!strcmp(y->pin[p].name, w)) {
				printf("%s%s", first ? "" : ",", y->pin[p].num);
				first = 0;
			}
		}
	}
	free(buf);
}

static void write_part(const struct sch_part *q)
{
	const struct sch_sym *y = q->sym;
	int numbered = 0;
	int first = 1;

	printf("part %s %s", q->ref, y->name);
	if (q->value) {
		printf(" value ");
		field_put(stdout, q->value);
	}
	for (size_t i = 0; i < q->nfield; i++) {
		printf(" field ");
		field_put(stdout, q->field[2 * i]);
		printf("=");
		field_put(stdout, q->field[(2 * i) + 1]);
	}
	for (size_t i = 0; i < q->nmpn; i++) {
		for (int k = 0; k < MPN_KEYS; k++) {
			if (q->mpn[i].v[k]) {
				printf(" %s ", mpn_key[k]);
				field_put(stdout, q->mpn[i].v[k]);
			}
		}
	}
	if (q->footprint) {
		printf(" footprint ");
		field_put(stdout, q->footprint);
	}
	if (y->table) {
		printf(" table %s", y->table);
	}
	if (q->hotvias >= 0) {
		printf(" hotvias %d", q->hotvias);
	}
	if (q->dnp) {
		printf(" dnp yes");
	}
	if (y->swap) {
		put_swap(y, y->swap);
	}
	numbered = y->ntpin > 0;
	for (size_t p = 0; p < y->npin; p++) {
		numbered |= y->pin[p].num != y->pin[p].name;
	}
	for (size_t p = 0; numbered && p < y->npin; p++) {
		printf("%s%s:%s", p ? "," : " pins ", y->pin[p].name,
		       y->pin[p].num);
	}
	for (size_t p = 0; p < y->npin; p++) {
		if (y->pin[p].type) {
			printf("%s%s:%s", first ? " types " : ",",
			       y->pin[p].num, y->pin[p].type);
			first = 0;
		}
	}
	for (size_t i = 0; i < y->ntpin; i++) {
		printf("%s%s:%s", i ? "," : " tablepins ", y->tpin[i].name,
		       y->tpin[i].num);
	}
	if (y->untested) {
		char what[UNTESTED_LEN];

		sch_untested(y, what, sizeof what);
		printf(" untested %s", what);
	}
	printf("%s%s name %s\n", y->offboard ? " board no" : "",
	       q->nobom ? " bom no" : "", q->name);
}

static void write_net(struct sch_net *t)
{
	if (!t->nend) {
		return;
	}
	qsort(t->end, t->nend, sizeof *t->end, by_pin);
	printf("net %s%s%s%s", t->name, t->global ? " global" : "",
	       t->klass ? " class " : "", t->klass ? t->klass : "");
	for (size_t i = 0; i < t->nend; i++) {
		const struct sch_part *q = &src->part[t->end[i].part];

		printf(" %s.%s", q->ref, q->sym->pin[t->end[i].pin].num);
	}
	printf("\n");
}

// Writes the pin records of part q's pins on no net, then the numbers
// its pin table has nc.
static void write_lone(const struct sch_part *q)
{
	for (size_t p = 0; p < q->sym->npin; p++) {
		if (q->net[p] == SIZE_MAX) {
			printf("pin %s.%s %s\n", q->ref, q->sym->pin[p].num,
			       q->nc[p] ? "nc" : "-");
		}
	}
	if (q->sym->nc) {
		char *buf = xstrdup(q->sym->nc);
		char *s = buf;

		for (char *w = token(&s, " "); w; w = token(&s, " ")) {
			printf("pin %s.%s nc\n", q->ref, w);
		}
		free(buf);
	}
}

// The text of page pg's field key (the last said), NULL if none.
static const char *page_field(const struct sch_page *pg, const char *key)
{
	const char *t = NULL;

	for (size_t i = 0; i < pg->nfield; i++) {
		if (!strcmp(pg->field[i].key, key)) {
			t = pg->field[i].text;
		}
	}
	return t;
}

// Writes a title record for each field of the title blocks but Rev
// that every page has, with the same text, then of the pages' title,
// Title, if every page has the same.
static void write_titles(const struct sch *s)
{
	const struct sch_page *first = s->npage ? &s->page[0] : NULL;

	for (size_t i = 0; first && i < first->nfield; i++) {
		const char *key = first->field[i].key;
		const char *t = page_field(first, key);
		size_t k = 1;

		if (!t || !strcmp(key, "Rev") || t != first->field[i].text) {
			continue; // Rev's own record; a key said again later.
		}
		while (k < s->npage && page_field(&s->page[k], key) &&
		       !strcmp(page_field(&s->page[k], key), t)) {
			k++;
		}
		if (k == s->npage) {
			printf("title ");
			field_put(stdout, key);
			printf(" %s\n", t);
		}
	}
	// The pages' titles, a title block's Title, if all one.
	for (size_t k = 0; first && first->title && !page_field(first, "Title");
	     k++) {
		if (k == s->npage) {
			printf("title Title %s\n", first->title);
			break;
		}
		if (!s->page[k].title || page_field(&s->page[k], "Title") ||
		    strcmp(s->page[k].title, first->title) != 0) {
			break;
		}
	}
}

// Writes a group record for each group of the parts on the board, in
// the order of layout, then that of board.
static void write_groups(const struct sch *s)
{
	size_t n = 0;
	char **g = sch_groups(s, &n);

	for (size_t k = 0; k < n; k++) {
		printf("group %s\n", g[k]);
		free(g[k]);
	}
	printf("group board\n");
	free((void *)g);
}

int main(int argc, char **argv)
{
	struct sch s;
	int i = sch_options(&s, argc, argv, "", NULL, USAGE);
	int faults = sch_read(&s, argv[i]);
	size_t *part = xmalloc((s.npart + 1) * sizeof *part);
	size_t *net = xmalloc((s.nnet + 1) * sizeof *net);
	const char *slash = strrchr(argv[i], '/');
	size_t before = s.nfault;
	const char *rev = NULL;

	src = &s;
	for (size_t j = 0; j < s.npart; j++) {
		part[j] = j;
	}
	for (size_t t = 0; t < s.nnet; t++) {
		net[t] = t;
	}
	qsort(part, s.npart, sizeof *part, by_ref);
	qsort(net, s.nnet, sizeof *net, by_name);
	printf("# netlist of %s, from schnet\n", slash ? slash + 1 : argv[i]);
	for (size_t j = 0; j < s.npart; j++) {
		write_part(&s.part[part[j]]);
	}
	for (size_t k = 0; k < s.nwidth; k++) {
		printf("class %s width %g\n", s.width[k].klass,
		       s.width[k].width);
	}
	for (size_t k = 0; k < s.nrule; k++) {
		printf("rule %s %s\n", s.rule[k].name, s.rule[k].value);
	}
	for (size_t t = 0; t < s.nnet; t++) {
		write_net(&s.net[net[t]]);
	}
	for (size_t t = 0; t < s.nnet; t++) {
		const struct sch_net *v = &s.net[net[t]];

		if (v->volt && v->nend) {
			printf("volt %s %s\n", v->name, v->volt);
		}
	}
	for (size_t t = 0; t < s.nnet; t++) {
		const struct sch_net *v = &s.net[net[t]];
		size_t n = 0;

		for (size_t m = 0; m < s.nmark; m++) {
			n += s.mark[m].kind <= SCH_FLAG &&
			     s.mark[m].net == net[t];
		}
		if (n && v->nend) {
			printf("labels %s %zu\n", v->name, n);
		}
	}
	for (size_t j = 0; j < s.npart; j++) {
		write_lone(&s.part[part[j]]);
	}
	write_groups(&s);
	rev = sch_rev(&s);
	if (rev) {
		printf("rev %s\n", rev);
	}
	write_titles(&s);
	faults += s.nfault > before;
	for (size_t m = 0; m < s.nmark; m++) {
		if (s.mark[m].kind == SCH_LAYOUT) {
			printf("layout %s %s\n",
			       s.mark[m].name ? s.mark[m].name : "-",
			       s.mark[m].text);
		}
	}
	for (size_t m = 0; m < s.nmark; m++) {
		if (s.mark[m].kind == SCH_NOTE) {
			printf("note %s %s\n",
			       s.mark[m].name ? s.mark[m].name : "-",
			       s.mark[m].text);
		} else if (s.mark[m].kind == SCH_TEXT) {
			printf("text %s\n", s.mark[m].text);
		}
	}
	for (size_t k = 0; k < s.nrequire; k++) {
		printf("%s", k ? " " : "require ");
		field_put(stdout, s.require[k]);
		printf("%s", k + 1 == s.nrequire ? "\n" : "");
	}
	free(part);
	free(net);
	sch_free(&s);
	return faults > 0 || fflush(stdout) != 0;
}
