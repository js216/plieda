// SPDX-License-Identifier: GPL-3.0-only
// util.h -- Errors, memory, arrays, words, whole-file reading, logos
// Copyright (c) 2026 Stanford Research Systems, Inc.

#ifndef UTIL_H
#define UTIL_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

enum { WHERE_LEN = 4200 }; // Room for a path and a line number.

// NONE is the index of no face, or of no parent.
#define NONE SIZE_MAX

// A string of an array of strings.
struct str {
	char *s;
};

// Appends x to the array v of n items with room for cap.
#define PUSH(v, n, cap, x)                                         \
	do {                                                       \
		if ((n) == (cap)) {                                \
			(cap) = (cap) ? 2 * (cap) : 16;            \
			(v) = xrealloc((v), (cap) * sizeof(*(v))); \
		}                                                  \
		(v)[(n)++] = (x);                                  \
	} while (0)

// Prints a message and a newline to stderr and goes on.  The format is
// the literal at the call site, so the compiler checks it.  A failed
// write to stderr goes unchecked: the message has nowhere else to go.
#define warn(...)                                                  \
	((void)fflush(stdout), (void)fprintf(stderr, __VA_ARGS__), \
	 (void)fputc('\n', stderr))

// Prints a message as warn does and exits.  As a macro, the exit is
// visible in every caller and to the analyzer.
#define die(...) (warn(__VA_ARGS__), exit(EXIT_FAILURE))

// Formats into the array buf, or dies if the text does not fit.
#define xsnprintf(buf, ...)                                            \
	do {                                                           \
		int xsn_k = snprintf((buf), sizeof(buf), __VA_ARGS__); \
		if (xsn_k < 0 || (size_t)xsn_k >= sizeof(buf))         \
			die("a text is too long for its buffer");      \
	} while (0)

void *xmalloc(size_t n);
void *xcalloc(size_t n, size_t size);
void *xrealloc(void *p, size_t n);
char *xstrdup(const char *s);

// Reads the next line of in, its newline kept, into *line, its room
// *cap, grown as needed, a NUL after it; returns its length, or -1 at
// the end of in or on an error.  As POSIX getline.
long get_line(char **line, size_t *cap, FILE *in);

// Splits the next token off *s in place, at a character of delim, and
// moves *s past it; returns the token, or NULL if *s holds no more.  As
// strtok_r, *s its state.
char *token(char **s, const char *delim);

// A temporary file holding the len bytes of text, at its start, or NULL
// if it cannot be made.
FILE *text_stream(const char *text, size_t len);
// Takes the temporary file f, all written, back to its start to be read;
// returns 0 if a write failed or it cannot.
int stream_rewind(FILE *f);
// Reads the temporary file f, all written, back from its start and
// closes it: its text, a NUL after, a new string; NULL if a write or the
// read failed.
char *stream_text(FILE *f);

// Reads *in by fmt as sscanf does, for the conversions %lf, %d and %Ns
// (each of them suppressed with a *, as %*f) and %n, and the blanks and
// other characters between them: each number by strtod or strtol, its
// end checked.  Returns the number of conversions assigned; *in is set
// past what it read.
int scan(const char **in, const char *fmt, ...);

// Reads the count of a part's hotvias (sch(5)), all of word w, into
// *v: a whole number, 1 or more, of decimal digits alone; returns 0 if
// it is none.
int hot_vias(const char *w, int *v);

// Writes s to out as part of a word of a netlist field (netlist(5)):
// each byte that is %, =, #, a blank, a control or DEL as %XX, in
// capital hex digits, the others as they are.
void field_put(FILE *out, const char *s);
// Turns each %XX of s back into its byte, in place; returns 0 if a % is
// not followed by two hex digits, or one stands for NUL.
int field_unput(char *s);

// Writes s to out as a field of a CSV file (RFC 4180): in double
// quotes, each quote doubled, if it holds a comma, a quote or a line
// break; else as it is; each micro sign, mu, ohm sign, capital omega,
// plus-minus and degree sign written in ASCII (u, Ohm, +/-, deg).
void csv_put(FILE *out, const char *s);

// The value of a part as the bill of materials (pcbbom) shows it, in a
// new string: of a capacitor or an
// inductor, the letters of whose designator ref (or its symbol's
// prefix; letters up to its digits) are C or L, a value that is a
// number and a capital P, N, U or M or nothing as the number as
// written, its prefix p, n, mu (U+03BC, in UTF-8) or m, and F or H
// (4.7P as 4.7pF, 10U as 10, mu and F, 22 as 22F); any other value as
// it is.
char *shown_value(const char *ref, const char *value);

// The words of an mpn of a part (sch(5), netlist(5)): mpn and its
// name, then each subfield's.
enum {
	MPN_NAME,
	MPN_MAKER,
	MPN_SUPPLIER,
	MPN_DATASHEET,
	MPN_ERRATA,
	MPN_DOCS,
	MPN_STATUS,
	MPN_KEYS
};
extern const char *const mpn_key[MPN_KEYS];

// An mpn: the text of each of its words, NULL where it says none.
struct mpn {
	char *v[MPN_KEYS];
};

// The index of the word w among mpn_key, or -1.
int mpn_word(const char *w);
// The index of the chosen of the n mpns m, by preference: the first
// tested, else the first; 0 for none.
size_t mpn_chosen(const struct mpn *m, size_t n);
// Frees the texts of the n mpns m, and m.
void mpn_free(struct mpn *m, size_t n);

// The line and poly records of the logo file at path (schsym(5)), its
// drawing the largest that fits the slot x0 y0 x1 y1 of a sheet and
// centred in it, in the points of the sheet: new strings, *n of them.
// Dies if it cannot read the file, on a record of another kind, and on
// a logo of no width and no height.
char **logo_place(const char *path, const double slot[4], size_t *n);

#endif
