#ifndef RING_VISION_H
#define RING_VISION_H

/* A ring entrance branches off a continuing stem. Check the vertical
 * center-line samples above the near, inboard end of the candidate arm.
 * Use only rows populated in this frame by get_center_line(). */
static inline int ring_stem_continues(const int *center, int top, int bottom,
                                     int step, int anchor_x, const int arm[5])
{
    int arm_y = -1;
    for (int i = 0; i < 5; ++i) {
        if (arm[i] >= 0) {
            arm_y = arm[i];
            break;
        }
    }
    if (arm_y < 0) return 0;
    int consecutive = 0;
    for (int y = bottom; y >= top; y -= step) {
        if (y > arm_y - 8) continue;
        if (center[y] >= 0 && center[y] >= anchor_x - 16 &&
            center[y] <= anchor_x + 16) {
            if (++consecutive >= 3) return 1;
        } else {
            consecutive = 0;
        }
    }
    return 0;
}

static inline int ring_entrance_side(int arc_side, int stem_continues, int crossing)
{
    return stem_continues && !crossing ? arc_side : 0;
}

/* Each side is sampled from the center outward. A ring entrance should have
 * one curved arm. Two populated arms remain ambiguous (e.g. a crossing). */
static inline int ring_vision_side(int left_count, int right_count,
                                   int left_curve, int right_curve)
{
    if (left_count >= 3 && right_count >= 3) return 0;
    if (left_count >= 3 && right_count <= 2 && left_curve == 1) return -1;
    if (right_count >= 3 && left_count <= 2 && right_curve == 1) return 1;
    return 0;
}

#endif
