#ifndef FORK_VISION_H
#define FORK_VISION_H
#include "fork_ctrl.h"

/* Rows ordered from the car to the horizon. A stripe is a complete
 * left/right edge pair, not an individual edge of the white guide line. */
typedef struct { int left, right; } fork_row_t;
#define FORK_ROWS 16
static int fork_abs(int x) { return x < 0 ? -x : x; }

/* The two legs can be fused with the through stripe over most of the
 * image. Keep the original 16-row Y scan; only polygons use the horizon. */
#define POLYGON_ROWS 20
static int paired_row(fork_row_t r)
{
    return r.left>=0 && r.right-r.left>=10;
}

static void polygon_geometry(const fork_row_t *r, int anchor, fork_frame_t *f)
{
    /* Use the slower moving stripe as the road. The other stripe must
     * approach it below the vertex and diverge above it on the SAME side. */
    for (int a=0; a+1<POLYGON_ROWS; ++a) {
        if (!paired_row(r[a])) continue;
        int b=a;
        while (b+1<POLYGON_ROWS && b-a<4 && paired_row(r[b+1]) &&
               fork_abs(r[b+1].left-r[b].left)<=17 &&
               fork_abs(r[b+1].right-r[b].right)<=17 &&
               r[b+1].right-r[b+1].left>=r[b].right-r[b].left-1) ++b;
        if (b==a) continue;
        int dl=r[b].left-r[a].left, dr=r[b].right-r[a].right;
        if (dr-dl<3 || (b-a>=2 && dr-dl<4)) continue;
        int side=dr > -dl ? 1 : -1;
        int road=side>0 ? r[a].left : r[a].right;
        int shift=side>0 ? dl : -dr;
        if (fork_abs(shift)>10*(b-a)) continue;
        if (!f->branch_x && a<=10 && fork_abs(road-anchor)<=40) {
            f->branch_x=side>0 ? r[b].right : r[b].left;
            f->road_x=side>0 ? r[b].left : r[b].right;
            if (shift>=2*(b-a) && dr-dl>=9 && b-a>=2)
                f->hex_exit=side;
        }
        if (fork_abs(shift)>2*(b-a) || r[a].right-r[a].left>42) continue;
        for (int k=a-3;k>=0 && k>=a-15;--k) {
            if (!paired_row(r[k]) || !paired_row(r[k+1]) || !paired_row(r[k+2])) continue;
            int base=side>0 ? r[k].left : r[k].right;
            int end=side>0 ? r[k+2].left : r[k+2].right;
            int approach=side>0 ? r[k].right-r[k+2].right : r[k+2].left-r[k].left;
            if (fork_abs(end-base)>5 || approach<5 || approach>34 ||
                r[k].right-r[k].left-(r[k+2].right-r[k+2].left)<5 ||
                fork_abs(base-anchor)>50 || fork_abs(road-end)>2*(a-k)+5) continue;
            f->hex_entry=side;
            f->hex_exit=0;
            f->branch_x=side>0 ? r[b].right : r[b].left;
            f->road_x=side>0 ? r[b].left : r[b].right;
            return;
        }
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
    fork_row_t rows[POLYGON_ROWS];
    for (int i=0; i<POLYGON_ROWS; ++i) {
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
