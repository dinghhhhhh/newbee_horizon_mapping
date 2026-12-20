#ifndef UTILS_MACROS_H
#define UTILS_MACROS_H

#define PI_M (3.14159265358)
#define G_m_s2 (9.81)
#define NUM_MATCH_POINTS (5)

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]
#define SKEW_SYM_MATRX(v) 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0

#endif  // UTILS_MACROS_H
