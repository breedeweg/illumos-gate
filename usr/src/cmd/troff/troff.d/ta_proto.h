/*
 * This file and its contents are supplied under the terms of the
 * Common Development and Distribution License ("CDDL"), version 1.0.
 * You may only use this file in accordance with the terms of version
 * 1.0 of the CDDL.
 *
 * A full copy of the text of the CDDL should have accompanied this
 * source.  A copy of the CDDL is also available via the Internet at
 * http://www.illumos.org/license/CDDL.
 */

/*
 * Declarations of ta's own functions (ta.c and draw.c), and the libc headers
 * they need, so that LP64 callers don't assume an int return value.
 * Generated from the function definitions with gcc -aux-info; K&R
 * definitions get declarations without a parameter list.  Included before
 * draw.c's function-like macros (hgoto, abs, max, ...).
 */

#ifndef _TA_PROTO_H
#define	_TA_PROTO_H

#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/wait.h>

extern int callunix(char *line);
extern int conicarc(int x, int y, int x0, int y0, int x1, int y1, int a, int b);
extern int conv(FILE *fp);
extern int devcntrl(FILE *fp);
extern int dist(int x1, int y1, int x2, int y2);
extern void done(void);
extern int drawarc(int dx1, int dy1, int dx2, int dy2);
extern int drawcirc(int d);
extern int drawellip(int a, int b);
extern int drawline(int dx, int dy, char *s);
extern int drawwig(char *s);
extern int error(int f, char *fmt, ...);
extern int fileinit(void);
extern int fontprint(int i);
extern char *getstr(char *p, char *temp);
extern int hflush(void);
extern int hgoto(int n);
extern int hmot(int n);
extern int in_olist(int n);
extern int loadcode(int n, int nw);
extern int loadfont(int n, char *s);
extern int outlist(char *s);
extern int put1(int c);
extern int put1s(char *s);
extern int putdot(int x, int y);
extern int putpage(void);
extern int readch(void);
extern int setfont(int n);
extern int setsize(int n);
extern int t_font(char *s);
extern int t_fp(int n, char *s);
extern int t_init(int reinit);
extern int t_newline(void);
extern int t_page(int n);
extern int t_pop(void);
extern int t_push(void);
extern int t_reset(int c);
extern int t_size(int n);
extern int t_text(char *s);
extern int t_trailer(void);
extern int vgoto(int n);
extern int vmot(int n);

#endif /* _TA_PROTO_H */
