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
 * Declarations of eqn and neqn's own functions, so that LP64 callers don't assume an
 * int return value and truncate pointers and longs.  Generated from the
 * function definitions with gcc -aux-info.  K&R definitions get declarations
 * without a parameter list, which keeps their old argument promotions;
 * prototyped definitions keep their prototypes.
 */

#ifndef _EQN_PROTO_H
#define	_EQN_PROTO_H

#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <libintl.h>

extern void boverb(int p1, int p2);
extern void brack(int m, char *t, char *c, char *b);
extern void bshiftb(int p1, int dir, int p2);
extern void column(int type, int p1);
extern int cstr(char *s, int quote, int maxs);
extern void define(int type);
extern void delim(void);
extern void diacrit(int p1, int type);
extern int eqn(int argc, char **argv);
extern void eqnbox(int p1, int p2, int lu);
extern void error(int fatal, char *s1, ...);
extern void fatbox(int p);
extern void font(int p1, int p2);
extern void fromto(int p1, int p2, int p3);
extern void funny(int n);
extern void getstr(char *s, int n);
extern void globfont(void);
extern void globsize(void);
extern int gtc(void);
extern void include(void);
extern void init_tbl(void);
extern void integral(int p, int p1, int p2);
extern void lineup(int p1);
extern tbl *lookup(tbl **tblp, char *name, char *defn);
extern void lpile(int type, int p1, int p2);
extern void mark(int p1);
extern void matrix(int p1);
extern int max(int i, int j);
extern void move(int dir, int amt, int p);
extern void name4(int c1, int c2);
extern void nrwid(int n1, int p, int n2);
extern int oalloc(void);
extern void ofree(int n);
extern int openinfile(void);
extern void paren(int leftc, int p1, int rightc);
extern void pbstr(char *str);
extern void putout(int p1);
extern void roman(int c);
extern void setfont(char ch1);
extern void setintegral(void);
extern void setps(int p);
extern void setsize(char *p);
extern void shift(int p1);
extern void shift2(int p1, int p2, int p3);
extern void shim(void);
extern void size(int p1, int p2);
extern void space(void);
extern void sqrt(int p2);
extern char *strsave(char *s);
extern void text(int t, char *p1);
extern int trans(int c, char *p1);
extern void yyerror(char *s);
extern int yyparse(void);
extern int yylex(void);

#endif /* _EQN_PROTO_H */
