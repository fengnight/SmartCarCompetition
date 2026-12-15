#ifndef TRACK_H
#define TRACK_H

/* track.h —— 赛道几何模型（只在电脑仿真里用）
 * 把赛道拆成 直线 + 圆弧 的拼接，采样成一条密集中心线。 */

typedef struct {
    float x, y;
    float heading;
} track_point_t;

typedef struct {
    track_point_t *pts;
    int count;
    float total_len;
} track_t;

void track_build_default(track_t *t);
void track_free(track_t *t);
int  track_nearest(const track_t *t, float x, float y, int hint);
int  track_sample(const track_t *t, float s, float *x, float *y, float *heading);

#endif /* TRACK_H */
