// SPDX-License-Identifier: GPL-3.0-only
// util.c -- Errors, memory, arrays, words and whole-file reading
// Copyright (c) 2026 Jakob Kastelic

#include "util.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { DECIMAL_BASE = 10 }; // The base of decimal numbers.

void *xmalloc(size_t n)
{
	void *p = malloc(n ? n : 1);

	if (!p) {
		die("out of memory");
	}
	return p;
}

void *xcalloc(size_t n, size_t size)
{
	void *p = calloc(n ? n : 1, size ? size : 1);

	if (!p) {
		die("out of memory");
	}
	return p;
}

void *xrealloc(void *p, size_t n)
{
	void *q = realloc(p, n ? n : 1);

	if (!q) {
		die("out of memory");
	}
	return q;
}

char *xstrdup(const char *s)
{
	size_t n = strlen(s) + 1;
	char *p = xmalloc(n);

	memcpy(p, s, n);
	return p;
}

enum {
	READ_CHUNK = 65536, // The first buffer of stream_text,
	LINE_FIRST = 128 // and of get_line.
};

// Reads f from where it is to its end into a new string, a NUL after;
// ferror(f) tells whether a read failed.
static char *read_rest(FILE *f)
{
	size_t cap = READ_CHUNK;
	size_t n = 0;
	char *b = xmalloc(cap);

	for (;;) {
		size_t want = 0;
		size_t k = 0;

		if (cap - n < 2) {
			cap *= 2;
			b = xrealloc(b, cap);
		}
		want = cap - n - 1;
		k = fread(b + n, 1, want, f);
		n += k;
		if (k < want) {
			break;
		}
	}
	b[n] = 0;
	return b;
}

long get_line(char **line, size_t *cap, FILE *in)
{
	size_t n = 0;
	int c = 0;

	while ((c = getc(in)) != EOF) {
		if (n + 2 > *cap) {
			*cap = *cap ? 2 * *cap : LINE_FIRST;
			*line = xrealloc(*line, *cap);
		}
		(*line)[n++] = (char)c;
		if (c == '\n') {
			break;
		}
	}
	if (!n) {
		return -1;
	}
	(*line)[n] = 0;
	return (long)n;
}

char *token(char **s, const char *delim)
{
	char *t = *s + strspn(*s, delim);
	char *end = t + strcspn(t, delim);

	if (!*t) {
		*s = t;
		return NULL;
	}
	*s = *end ? end + 1 : end;
	*end = 0;
	return t;
}

FILE *text_stream(const char *text, size_t len)
{
	FILE *f = tmpfile();

	if (f && (fwrite(text, 1, len, f) != len || fflush(f) != 0 ||
		  fseek(f, 0, SEEK_SET) != 0)) {
		(void)fclose(f);
		return NULL;
	}
	return f;
}

int stream_rewind(FILE *f)
{
	return !ferror(f) && fflush(f) == 0 && fseek(f, 0, SEEK_SET) == 0;
}

char *stream_text(FILE *f)
{
	char *t = NULL;
	int bad = !stream_rewind(f);

	if (!bad) {
		t = read_rest(f);
		bad = ferror(f);
	}
	if (fclose(f) != 0 || bad) {
		free(t);
		return NULL;
	}
	return t;
}

// A conversion of a format of scan: suppressed, its width (0 none), and
// its letter.
struct conv {
	int skip;
	size_t width;
	char kind;
};

// The conversion at *fmt, past its %, which is set to its letter.
static struct conv conv_at(const char **fmt)
{
	struct conv c = { 0, 0, 0 };
	const char *f = *fmt;

	if (*f == '*') {
		c.skip = 1;
		f++;
	}
	while (isdigit((unsigned char)*f)) {
		c.width = (c.width * DECIMAL_BASE) + (size_t)(*f - '0');
		f++;
	}
	if (*f == 'l') {
		f++;
	}
	c.kind = *f;
	*fmt = f;
	return c;
}

// Reads the word at *p, a run of up to c->width bytes but blanks, into
// the array of the next argument unless suppressed; *p is set past it.
static int scan_word(const char **p, const struct conv *c, va_list *ap)
{
	const char *s = *p;
	char *out = c->skip ? NULL : va_arg(*ap, char *);
	size_t n = 0;

	while (s[n] && !isspace((unsigned char)s[n]) &&
	       (!c->width || n < c->width)) {
		n++;
	}
	if (!n) {
		return 0;
	}
	if (out) {
		memcpy(out, s, n);
		out[n] = 0;
	}
	*p = s + n;
	return 1;
}

// Reads the number at *p by the conversion c into the next argument
// unless suppressed; *p is set past it.  Returns 0 if there is none.
static int scan_number(const char **p, const struct conv *c, va_list *ap)
{
	char *end = NULL;

	if (c->kind == 'd') {
		long v = strtol(*p, &end, DECIMAL_BASE);

		if (end == *p) {
			return 0;
		}
		if (!c->skip) {
			*va_arg(*ap, int *) = (int)v;
		}
	} else {
		double v = strtod(*p, &end);

		if (end == *p) {
			return 0;
		}
		if (!c->skip) {
			*va_arg(*ap, double *) = v;
		}
	}
	*p = end;
	return 1;
}

int scan(const char **in, const char *fmt, ...)
{
	va_list ap;
	const char *s = *in;
	const char *p = s;
	int got = 0;

	va_start(ap, fmt);
	for (; *fmt; fmt++) {
		struct conv c = { 0, 0, 0 };
		int ok = 0;

		if (isspace((unsigned char)*fmt)) {
			while (isspace((unsigned char)*p)) {
				p++;
			}
			continue;
		}
		if (*fmt != '%') {
			if (*p != *fmt) {
				break;
			}
			p++;
			continue;
		}
		fmt++;
		c = conv_at(&fmt);
		if (c.kind == 'n') {
			*va_arg(ap, int *) = (int)(p - s);
			continue;
		}
		while (isspace((unsigned char)*p)) {
			p++;
		}
		ok = c.kind == 's' ? scan_word(&p, &c, &ap) :
				     scan_number(&p, &c, &ap);
		if (!ok) {
			break;
		}
		got += !c.skip;
	}
	va_end(ap);
	*in = p;
	return got;
}

enum {
	HEX = 16, // The base of the digits of a %XX.
	DEL = 0x7f // The byte DEL.
};

void field_put(FILE *out, const char *s)
{
	for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
		if (*p <= ' ' || *p == DEL || *p == '%' || *p == '=' ||
		    *p == '#') {
			(void)fprintf(out, "%%%02X", (unsigned)*p);
		} else {
			(void)putc(*p, out);
		}
	}
}

// The value of the hex digit c, or -1.
static int hex_digit(int c)
{
	static const char digits[] = "0123456789ABCDEF";
	const char *at = c ? strchr(digits, toupper(c)) : NULL;

	return at ? (int)(at - digits) : -1;
}

int field_unput(char *s)
{
	char *to = s;

	for (const char *p = s; *p; p++) {
		int hi = 0;
		int lo = 0;

		if (*p != '%') {
			*to++ = *p;
			continue;
		}
		hi = hex_digit((unsigned char)p[1]);
		lo = hi < 0 ? -1 : hex_digit((unsigned char)p[2]);
		if (lo < 0 || !(hi || lo)) {
			return 0;
		}
		*to++ = (char)((hi * HEX) + lo);
		p += 2;
	}
	*to = 0;
	return 1;
}

void csv_put(FILE *out, const char *s)
{
	if (!strpbrk(s, ",\"\r\n")) {
		(void)fputs(s, out);
		return;
	}
	(void)putc('"', out);
	for (const char *p = s; *p; p++) {
		if (*p == '"') {
			(void)putc('"', out);
		}
		(void)putc(*p, out);
	}
	(void)putc('"', out);
}

char *shown_value(const char *ref, const char *value)
{
	static const char letter[] = "PNUM"; // Of the prefixes, in turn.
	static const char *const prefix[] = { "p", "n", "\316\274", "m" };
	size_t nl = strspn(ref, "ABCDEFGHIJKLMNOPQRSTUVWXYZ");
	size_t n = strspn(value, "0123456789.");
	const char *u = strchr(letter, value[n]);
	const char *dot = strchr(value, '.');
	char *s = NULL;
	size_t size = 0;

	if (nl != 1 || (*ref != 'C' && *ref != 'L') ||
	    !strspn(value, "0123456789") ||
	    (dot && dot != strrchr(value, '.')) ||
	    (value[n] && (!u || value[n + 1]))) {
		return xstrdup(value);
	}
	size = n + strlen("\316\274F") + 1;
	s = xmalloc(size);
	(void)snprintf(s, size, "%.*s%s%c", (int)n, value,
		       value[n] ? prefix[u - letter] : "",
		       *ref == 'C' ? 'F' : 'H');
	return s;
}

const char *const mpn_key[MPN_KEYS] = { "mpn",	     "maker",  "jlcpcb",
					"datasheet", "errata", "status" };

int mpn_word(const char *w)
{
	for (int k = 0; k < MPN_KEYS; k++) {
		if (!strcmp(w, mpn_key[k])) {
			return k;
		}
	}
	return -1;
}

int mpn_tested(const struct mpn *m)
{
	return m->v[MPN_STATUS] && !strcmp(m->v[MPN_STATUS], "tested");
}

size_t mpn_chosen(const struct mpn *m, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (mpn_tested(&m[i])) {
			return i;
		}
	}
	return 0;
}

void mpn_free(struct mpn *m, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		for (int k = 0; k < MPN_KEYS; k++) {
			free(m[i].v[k]);
		}
	}
	free(m);
}
