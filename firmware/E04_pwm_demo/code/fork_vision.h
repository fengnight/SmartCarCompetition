#ifndef FORK_VISION_H
#define FORK_VISION_H
#include "fork_ctrl.h"

/* Rows ordered from the car to the horizon. A stripe is a complete
 * left/right edge pair, not an individual edge of the white guide line. */
typedef struct { int left, right; } fork_row_t;
#define FORK_ROWS 16
static int fork_abs(int x) { return x < 0 ? -x : x; }

/* Clockwise polygon tangent to a straight road on the vehicle's right.
 * Look for a widening pair AFTER the junction, independently of the
 * converging pair before it (which can be the longer run). */
static void polygon_geometry(const fork_row_t *r, int anchor, fork_frame_t *f)
{
    for (int i=0; i<=9; ++i) {
        int x=r[i].left, y=r[i].right;
        if (x<0 || y-x<10 || y-x>42 || fork_abs(x-anchor)>32) continue;
        int j=i;
        while (j<i+4 && r[j+1].left>=0 &&
               r[j+1].right-r[j+1].left >= r[j].right-r[j].left-2 &&
               fork_abs(r[j+1].left-r[j].left)<=10 &&
               fork_abs(r[j+1].right-r[j].right)<=17) ++j;
        int dx=r[j].left-x, dy=r[j].right-y;
        if (j-i<2 || dy-dx<10 || dy<12) continue;
        f->branch_x=(y+3*r[j].right)/4;
        f->road_x=(x+3*r[j].left)/4;
        /* Returning along the last diagonal, the road also bends right,
         * but less sharply than the branch that would start another lap. */
        f->hex_exit=dx>=2*(j-i) && x>=anchor-6;
        if (fork_abs(dx)>j-i || i<2) return;
        /* A lone spur is insufficient. Require a second leg approaching
         * the same straight stripe from the right below the vertex. */
        for (int k=i-2; k>=0 && k>=i-7; --k) {
            if (r[k].left<0 || r[k+1].left<0 ||
                fork_abs(r[k].left-x)>9 || fork_abs(r[k+1].left-x)>9) continue;
            if (r[k+1].right-r[k+1].left>=10 &&
                r[k].right-r[k+1].right>=3 && r[k].right-r[k+1].right<=17 &&
                r[k+1].right-x<=48) {
                f->hex_entry=1;
                f->hex_exit=0;
                return;
            }
        }
        return;
    }
}

static fork_frame_t fork_geometry(const fork_row_t *rows, int anchor)
{
    fork_frame_t f = {.target={-1,-1}, .common=-1};
    polygon_geometry(rows,anchor,&f);
    int i, single = 0, near = -1, far = -1, run = 0, best = 0;
    for (i=0; i<FORK_ROWS; ++i) {
        int l=rows[i].left, r=rows[i].right;
        if (l >= 0 && r < 0) ++single;
        if (l < 0 || r-l < 10) { run=0; continue; }
        if (run && (fork_abs(l-rows[i-1].left)>16 ||
                    fork_abs(r-rows[i-1].right)>16)) run=0;
        if (++run > best) { best=run; near=i-run+1; far=i; }
    }
    f.clear = single >= 8 && best < 2 && rows[0].left >= 0;
    if (best < 3) return f;
    int n=near, a=far;
    int gap0=rows[n].right-rows[n].left, gap1=rows[a].right-rows[a].left;
    int stem=n-1;
    while (stem>=0 && rows[stem].left<0 && n-stem<=2) --stem;
    int x=stem>=0 ? rows[stem].left : anchor;
    /* Keep tracking the two arms even after the shared stem leaves the image. */
    if (gap1-gap0 >= 12 && rows[a].left <= rows[n].left-4 &&
        rows[a].right >= rows[n].right+4) {
        int j=n+6 < a ? n+6 : a;
        f.paired=1;
        f.target[0]=(rows[n].left+3*rows[j].left)/4;
        f.target[1]=(rows[n].right+3*rows[j].right)/4;
        f.entry = stem>=0 && rows[stem].right<0 && n-stem<=3 && gap0<=36 &&
                  fork_abs(x-anchor)<=30 && fork_abs(2*x-rows[n].left-rows[n].right)<=24 &&
                  rows[a].left<x-6 && rows[a].right>x+6;
    }
    /* A merge narrows with distance. Require a real continuation above it. */
    if (gap0-gap1>=12 && gap1<=38) {
        int j=a+1, sum=0, count=0;
        while (j<FORK_ROWS && rows[j].left<0 && j<=a+3) ++j;
        if (j<FORK_ROWS && fork_abs(2*rows[j].left-rows[a].left-rows[a].right)<=38) {
            for (; j<FORK_ROWS && count<4; ++j) {
                if (rows[j].left<0 || rows[j].right>=0) break;
                sum+=rows[j].left;
                ++count;
            }
            if (count>=2) { f.merge=1; f.common=sum/count; }
        }
    }
    if (!f.paired && !f.merge && best>=4 && near<=1) {
        /* When the common stem is behind us both arms can appear parallel. */
        f.paired=1;
        f.target[0]=rows[near+2].left;
        f.target[1]=rows[near+2].right;
    }
    return f;
}

#ifdef FORK_CAMERA
/* Both camera implementations include this after their AT_X definition. */
static fork_frame_t fork_scan(int anchor)
{
    fork_row_t rows[FORK_ROWS];
    for (int i=0; i<FORK_ROWS; ++i) {
        int start=-1, a=-1, b=-1, extra=0;
        for (int x=4; x<=183; ++x) {
            int edge=AT_X(x,116-i*6);
            if (edge==BINARY_LEFT) {
                if (start<0 || x-start>4) start=x;
            } else if (edge==BINARY_RIGHT && start>=0) {
                if (x-start>=3 && x-start<=30) {
                    int mid=(x+start)/2;
                    if (a<0) a=mid;
                    else if (b<0) b=mid;
                    else extra=1;
                }
                start=-1;
            }
        }
        rows[i]=(fork_row_t){extra ? -1 : a, extra ? -1 : b};
    }
    return fork_geometry(rows,anchor);
}
#endif
#endif
