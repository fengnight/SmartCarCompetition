#include "track.h"
#include <stdlib.h>
#include <math.h>

typedef struct {
    int type;       /* 0=直线 1=左转圆弧 2=右转圆弧 */
    float len;      /* 直线长度(m) 或 圆弧半径(m) */
    float angle;    /* 圆弧角度(rad) */
} seg_t;

/* 默认赛道：总长约 9 米，包含直道、90度弯、S 弯 */
static const seg_t k_segs[] = {
    {0, 2.00f, 0.0f},
    {1, 0.60f, 1.5707963f},
    {0, 1.20f, 0.0f},
    {2, 0.60f, 1.5707963f},
    {0, 1.50f, 0.0f},
    {1, 0.80f, 0.7853982f},
    {2, 0.80f, 1.5707963f},
    {0, 2.00f, 0.0f},
};
#define SEG_COUNT ((int)(sizeof(k_segs)/sizeof(k_segs[0])))

#define TRACK_STEP 0.01f
#define TRACK_MAX_POINTS 4000

void track_build_default(track_t *t)
{
    t->pts = (track_point_t *)malloc(sizeof(track_point_t) * TRACK_MAX_POINTS);
    t->count = 0;
    t->total_len = 0.0f;

    float x = 0.0f, y = 0.0f, heading = 0.0f;

    for (int s = 0; s < SEG_COUNT; s++) {
        const seg_t *sg = &k_segs[s];
        float length = (sg->type == 0) ? sg->len : (sg->len * sg->angle);
        int n = (int)(length / TRACK_STEP);
        if (n < 1) n = 1;
        for (int i = 0; i < n && t->count < TRACK_MAX_POINTS; i++) {
            t->pts[t->count].x = x;
            t->pts[t->count].y = y;
            t->pts[t->count].heading = heading;
            t->count++;

            if (sg->type == 0) {
                x += TRACK_STEP * cosf(heading);
                y += TRACK_STEP * sinf(heading);
            } else {
                float dth = TRACK_STEP / sg->len;
                if (sg->type == 1) heading += dth; else heading -= dth;
                x += TRACK_STEP * cosf(heading);
                y += TRACK_STEP * sinf(heading);
            }
            t->total_len += TRACK_STEP;
        }
    }
}

void track_free(track_t *t)
{
    free(t->pts);
    t->pts = NULL;
    t->count = 0;
}

int track_nearest(const track_t *t, float x, float y, int hint)
{
    int best = 0;
    float best_d = 1e30f;
    int lo = 0, hi = t->count - 1;
    if (hint >= 0) {
        lo = hint - 80; hi = hint + 80;
        if (lo < 0) lo = 0;
        if (hi >= t->count) hi = t->count - 1;
    }
    for (int i = lo; i <= hi; i++) {
        float dx = t->pts[i].x - x;
        float dy = t->pts[i].y - y;
        float d = dx * dx + dy * dy;
        if (d < best_d) { best_d = d; best = i; }
    }
    if (hint >= 0 && (best == lo || best == hi) && (lo > 0 || hi < t->count - 1)) {
        for (int i = 0; i < t->count; i++) {
            float dx = t->pts[i].x - x;
            float dy = t->pts[i].y - y;
            float d = dx * dx + dy * dy;
            if (d < best_d) { best_d = d; best = i; }
        }
    }
    return best;
}

int track_sample(const track_t *t, float s, float *x, float *y, float *heading)
{
    if (s < 0.0f) s = 0.0f;
    if (s >= t->total_len) s = t->total_len - 0.001f;
    int i = (int)(s / TRACK_STEP);
    if (i < 0) i = 0;
    if (i >= t->count) i = t->count - 1;
    *x = t->pts[i].x;
    *y = t->pts[i].y;
    *heading = t->pts[i].heading;
    return i;
}
