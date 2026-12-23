// Limit the jerk of Z moves by smoothing the position of the Z steppers
//
// This file may be distributed under the terms of the GNU GPLv3 license.

// The output is the average of the original position over a window of
// +-half_time around the requested time, with the triangular weight
//   (half_time - |u|) / half_time^2
// The trapezoidal velocity profile of the look-ahead queue changes the
// acceleration (and at corners also the velocity) in an instant.  The
// average spreads such a change of the acceleration by dA and of the
// velocity by dV, so that
//   jerk <= dA / half_time + dV / half_time^2
// At a standstill and at a constant velocity the position is unchanged.

#include <math.h> // fabs
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "trapq.h" // struct move

struct z_jerk_stepper {
    struct stepper_kinematics sk;
    struct stepper_kinematics *orig_sk;
    double half_time;
    int bypass;
};

// Integrate weight * (position - ref) from u=a to u=b (relative to the center
// of the window), all of it within move 'm' and on one side of the center.
// The integrand is a cubic polynomial: two-point Gauss quadrature is exact.
static double
integrate_part(struct z_jerk_stepper *zs, struct move *m, double center
               , double ref, double a, double b)
{
    if (b <= a)
        return 0.;
    struct stepper_kinematics *osk = zs->orig_sk;
    double mid = .5 * (a + b), r = .5 * (b - a), g = r * 0.57735026918962576451;
    double u1 = mid - g, u2 = mid + g;
    double p1 = osk->calc_position_cb(osk, m, center + u1) - ref;
    double p2 = osk->calc_position_cb(osk, m, center + u2) - ref;
    return r * (p1 * (zs->half_time - fabs(u1))
                + p2 * (zs->half_time - fabs(u2)));
}

static double
z_jerk_calc_position(struct stepper_kinematics *sk, struct move *m
                     , double move_time)
{
    struct z_jerk_stepper *zs = container_of(sk, struct z_jerk_stepper, sk);
    double ref = zs->orig_sk->calc_position_cb(zs->orig_sk, m, move_time);
    double half_time = zs->half_time;
    if (zs->bypass || !half_time)
        return ref;
    // Find the move that contains the start of the window
    double center = move_time;
    while (center - half_time < 0.) {
        m = list_prev_entry(m, node);
        center += m->move_t;
    }
    // Integrate each move until the end of the window
    double sum = 0.;
    for (;;) {
        double start = fmax(-half_time, -center);
        double end = fmin(half_time, m->move_t - center);
        sum += integrate_part(zs, m, center, ref, start, fmin(end, 0.));
        sum += integrate_part(zs, m, center, ref, fmax(start, 0.), end);
        if (m->move_t - center >= half_time)
            break;
        center -= m->move_t;
        m = list_next_entry(m, node);
    }
    return ref + sum / (half_time * half_time);
}

// Set the averaging time.  Only call this with all steps generated.
void __visible
z_jerk_set_half_time(struct stepper_kinematics *sk, double half_time)
{
    struct z_jerk_stepper *zs = container_of(sk, struct z_jerk_stepper, sk);
    zs->half_time = half_time;
    sk->gen_steps_pre_active = zs->orig_sk->gen_steps_pre_active + half_time;
    sk->gen_steps_post_active = zs->orig_sk->gen_steps_post_active + half_time;
}

// Turn the smoothing off and on.  Only call this with all steps generated.
void __visible
z_jerk_set_bypass(struct stepper_kinematics *sk, int bypass)
{
    struct z_jerk_stepper *zs = container_of(sk, struct z_jerk_stepper, sk);
    zs->bypass = bypass;
}

int __visible
z_jerk_set_sk(struct stepper_kinematics *sk
              , struct stepper_kinematics *orig_sk)
{
    struct z_jerk_stepper *zs = container_of(sk, struct z_jerk_stepper, sk);
    if (orig_sk->active_flags != AF_Z || orig_sk->post_cb)
        return -1;
    zs->orig_sk = orig_sk;
    sk->calc_position_cb = z_jerk_calc_position;
    sk->active_flags = orig_sk->active_flags;
    sk->commanded_pos = orig_sk->commanded_pos;
    sk->last_flush_time = orig_sk->last_flush_time;
    sk->last_move_time = orig_sk->last_move_time;
    return 0;
}

struct stepper_kinematics * __visible
z_jerk_alloc(void)
{
    struct z_jerk_stepper *zs = malloc(sizeof(*zs));
    memset(zs, 0, sizeof(*zs));
    return &zs->sk;
}
