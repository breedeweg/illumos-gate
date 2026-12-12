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
 * Declarations of tbl's own functions, so that LP64 callers don't assume an
 * int return value and truncate pointers and longs.  Generated from the
 * function definitions with gcc -aux-info.  K&R definitions get declarations
 * without a parameter list, which keeps their old argument promotions;
 * prototyped definitions keep their prototypes.
 */

#ifndef _TBL_PROTO_H
#define	_TBL_PROTO_H

#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <libintl.h>

extern int allh(int i);
extern int *alocv(int n);
extern void backrest(char *cp);
extern void badsig(int sig);
extern int barent(char *s);
extern void checkuse(void);
extern void choochar(void);
extern char *chspace(void);
extern void cleanfc(void);
extern int ctspan(int i, int c);
extern int ctype(int il, int ic);
extern void deftail(void);
extern int digit(int x);
extern int domore(char *dataln);
extern void drawline(int i, int cl, int cr, int lintype, int noheight, int shortl);
extern void drawvert(int start, int end, int c, int lwid);
extern void endoff(void);
extern void error(char *s);
extern int filler(char *s);
extern int fspan(int i, int c);
extern void fullwide(int i, int lintype);
extern void funnies(int stl, int lin);
extern int get1char(void);
extern int get_text(char *sp, int ilin, int icol, char *fn, char *sz);
extern void getcomm(void);
extern char *gets1(char *s, int len);
extern void getspec(void);
extern void getstop(void);
extern void gettbl(void);
extern void ifdivert(void);
extern int ifline(char *s);
extern int ineqn(char *s, char *p);
extern int interh(int i, int c);
extern int interv(int i, int c);
extern int lefdata(int i, int c);
extern int left(int i, int c, int *lwidp);
extern int letter(int ch);
extern int lspan(int i, int c);
extern void makeline(int i, int c, int lintype);
extern char *maknew(char *str);
extern void maktab(void);
extern int match(char *s1, char *s2);
extern int max(int a, int b);
extern int midbar(int i, int c);
extern int midbcol(int i, int c);
extern int min(int a, int b);
extern void need(void);
extern int next(int i);
extern int nodata(int il);
extern int numb(char *str);
extern int oneh(int lin);
extern void permute(void);
extern int point(char *s);
extern int prefix(char *small, char *big);
extern int prev(int i);
extern void putfont(char *fn);
extern void putline(int i, int nl);
extern void putsize(char *s);
extern void puttext(char *s, char *fn, char *size);
extern void readspec(void);
extern int real(char *s);
extern void release(void);
extern void restline(void);
extern void rstofill(void);
extern void runout(void);
extern void runtabs(int lform, int ldata);
extern void savefill(void);
extern void saveline(void);
extern void setinp(int argc, char **argv);
extern int swapin(void);
extern void tableput(void);
extern int tbl(int argc, char **argv);
extern void tcopy(char *s, char *t);
extern int thish(int i, int c);
extern void tohcol(int ic);
extern void un1getc(int c);
extern void untext(void);
extern int up1(int i);
extern int vspand(int ir, int ij, int ifform);
extern int vspen(char *s);
extern void wide(char *s, char *fn, char *size);
extern void yetmore(void);

#endif /* _TBL_PROTO_H */
