#ifndef RING_VISION_H
#define RING_VISION_H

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
