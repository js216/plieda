// SPDX-License-Identifier: GPL-3.0-only
// trun.c -- Run a program within a budget of time and memory
// Copyright (c) 2026 Stanford Research Systems, Inc.

// trun CPU MB program [arg]...
//
// Runs the program and exits with its exit status.  CPU is its budget
// of processor time, in seconds (user and system), MB its budget of
// memory, its largest resident size in megabytes.  A run over either
// budget is told on stderr, "trun: PROGRAM: over budget: ...", and
// exits 125 whatever the program's status; a run killed by a signal
// (a crash, a trap of the sanitizer, or the hard limits below) is told
// "trun: PROGRAM: killed by signal N" and exits 126; a program that
// cannot be run exits 127.  The hard limits, where the kernel stops
// the program so that a runaway run ends, are 4 times the budget of
// time and a second more, and 4 times that of memory (of its address
// space) and 64 MB more, or TRUN_MAXMB megabytes where that is set in
// the environment and lower.  With TRUN_LOG set in the environment,
// each run appends a line to that file: the program's name, its
// processor time in seconds, its memory in megabytes and its exit
// status.

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

static const char *base(const char *s)
{
	const char *b = strrchr(s, '/');
	return b ? b + 1 : s;
}

int main(int argc, char **argv)
{
	if (argc < 4) {
		fputs("usage: trun CPU MB program [arg]...\n", stderr);
		return 127;
	}
	double cpu = strtod(argv[1], NULL), mb = strtod(argv[2], NULL);
	if (cpu <= 0 || mb <= 0) {
		fputs("trun: budgets must be over 0\n", stderr);
		return 127;
	}
	const char *name = base(argv[3]);
	pid_t pid = fork();
	if (pid < 0) {
		fprintf(stderr, "trun: fork: %s\n", strerror(errno));
		return 127;
	}
	if (!pid) {
		struct rlimit t, m;
		t.rlim_cur = t.rlim_max = (rlim_t)(4 * cpu + 1);
		double hard = 4 * mb + 64;
		const char *max = getenv("TRUN_MAXMB");
		if (max && strtod(max, NULL) > 0 && strtod(max, NULL) < hard) {
			hard = strtod(max, NULL);
		}
		m.rlim_cur = m.rlim_max = (rlim_t)(hard * 1048576);
		setrlimit(RLIMIT_CPU, &t);
		setrlimit(RLIMIT_AS, &m);
		execvp(argv[3], argv + 3);
		fprintf(stderr, "trun: %s: %s\n", argv[3], strerror(errno));
		_exit(127);
	}
	int st;
	while (waitpid(pid, &st, 0) < 0) {
		if (errno != EINTR) {
			fprintf(stderr, "trun: wait: %s\n", strerror(errno));
			return 127;
		}
	}
	struct rusage ru;
	getrusage(RUSAGE_CHILDREN, &ru);
	double used =
		(double)ru.ru_utime.tv_sec + (double)ru.ru_utime.tv_usec / 1e6 +
		(double)ru.ru_stime.tv_sec + (double)ru.ru_stime.tv_usec / 1e6;
	double rss = (double)ru.ru_maxrss / 1024;
	int code = WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st);
	const char *log = getenv("TRUN_LOG");
	if (log && *log) {
		FILE *f = fopen(log, "a");
		if (f) {
			fprintf(f, "%s %.3f %.1f %d\n", name, used, rss, code);
			fclose(f);
		}
	}
	if (WIFSIGNALED(st)) {
		fprintf(stderr, "trun: %s: killed by signal %d (%s)\n", name,
			WTERMSIG(st), strsignal(WTERMSIG(st)));
		return 126;
	}
	if (used > cpu || rss > mb) {
		fprintf(stderr,
			"trun: %s: over budget: %.2f s of %.2f, %.0f MB of %.0f\n",
			name, used, cpu, rss, mb);
		return 125;
	}
	return code;
}
