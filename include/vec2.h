#ifndef VEC2_H
#define VEC2_H

typedef struct {
    double x;
    double y;
} Vec2;

static inline Vec2 v2(double x, double y) {
    Vec2 a; a.x = x; a.y = y; return a;
}

static inline Vec2 v2_add(Vec2 a, Vec2 b) {
    return v2(a.x + b.x, a.y + b.y);
}

static inline Vec2 v2_sub(Vec2 a, Vec2 b) {
    return v2(a.x - b.x, a.y - b.y);
}

static inline Vec2 v2_scale(Vec2 a, double s) {
    return v2(a.x * s, a.y * s);
}

static inline double v2_dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}

static inline Vec2 v2_perp(Vec2 a) {
    return v2(-a.y, a.x);
}

#endif /* VEC2_H */
