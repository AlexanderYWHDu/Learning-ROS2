/* Lesson 17. Host-only model with virtual time. No serial, ROS or GPIO. */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

enum { TIMEOUT_MS = 300 };
typedef enum { LOCKED, WAIT_ZERO, ARMED } Mode;
typedef struct {
    Mode mode;
    uint32_t last_ms, session, seq;
    float m2, m4;  /* Signed targets in RPS, not measured speeds. */
} Guard;

typedef struct {
    uint32_t session, seq;  /* Proposed fields, not in the stock speed frame. */
    float m2, m4;
} Pair;

static void lock(Guard *g)
{
    g->mode = LOCKED;
    g->m2 = g->m4 = 0;
}

/* Independent periodic check. Must run even if receive() is never called. */
static void tick(Guard *g, uint32_t now)
{
    if (g->mode != LOCKED && (uint32_t)(now - g->last_ms) >= TIMEOUT_MS)
        lock(g);
}

/* Explicit local action only. Session numbers unique within this simulation. */
static void request_arm(Guard *g, uint32_t now)
{
    if (g->mode != LOCKED || g->session == UINT32_MAX)
        return;
    ++g->session;
    g->seq = 0;
    g->last_ms = now;
    g->mode = WAIT_ZERO;
}

/* Single-threaded simulation of complete, decoded wheel pairs. */
static void receive(Guard *g, uint32_t now, Pair p)
{
    tick(g, now);  /* Never let a late arrival hide a missed deadline. */
    if (g->mode == LOCKED || p.session != g->session || p.seq <= g->seq)
        return;
    if (!isfinite(p.m2) || !isfinite(p.m4) ||
        fabsf(p.m2) > 0.30f || fabsf(p.m4) > 0.30f) {
        lock(g);
        return;
    }
    if (g->mode == WAIT_ZERO && (p.m2 != 0 || p.m4 != 0)) {
        lock(g);
        return;
    }
    g->mode = ARMED;
    g->last_ms = now;
    g->seq = p.seq;
    g->m2 = p.m2;
    g->m4 = p.m4;
}

static void show(const Guard *g, unsigned ms, const char *event)
{
    const char *names[] = {"LOCKED", "WAIT_ZERO", "ARMED"};
    printf("%3u ms  %-18s  %-9s  M2=%+.3f  M4=%+.3f\n",
           ms, event, names[g->mode], g->m2, g->m4);
}

static void expect_locked(Guard g)
{
    assert(g.mode == LOCKED && g.m2 == 0 && g.m4 == 0);
}

int main(void)
{
    Guard g = {0};
    Pair zero = {1, 1, 0, 0};
    Pair forward = {1, 2, -0.237545f, +0.237545f};
    Pair next = {1, 3, -0.237545f, +0.237545f};

    receive(&g, 0, forward);
    expect_locked(g);
    request_arm(&g, 0);
    show(&g, 0, "local arm request");
    receive(&g, 10, zero);
    assert(g.mode == ARMED);
    show(&g, 10, "fresh zero");
    receive(&g, 50, forward);
    assert(g.m2 == forward.m2 && g.m4 == forward.m4);
    show(&g, 50, "forward");
    Guard running = g;

    for (unsigned t = 60; t <= 350; t += 10) {
        if (t == 300) {
            receive(&g, t, forward);
            show(&g, t, "duplicate seq=2");
        }
        tick(&g, t);
        if (t < 350)
            assert(g.mode == ARMED && g.last_ms == 50);
    }
    expect_locked(g);
    show(&g, 350, "timeout");
    receive(&g, 360, next);
    expect_locked(g);
    show(&g, 360, "link returns");
    request_arm(&g, 400);
    receive(&g, 410, zero);
    assert(g.mode == WAIT_ZERO);
    show(&g, 410, "old session zero");
    receive(&g, 420, (Pair){2, 1, 0, 0});
    assert(g.mode == ARMED && g.m2 == 0 && g.m4 == 0);
    show(&g, 420, "new session zero");

    g = running;
    tick(&g, 349);
    assert(g.mode == ARMED);
    receive(&g, 350, next);  /* Deadline, before the scheduled tick. */
    expect_locked(g);
    g = running;
    receive(&g, 100, (Pair){1, 3, 0, 0});
    assert(g.mode == ARMED && g.m2 == 0 && g.m4 == 0 && g.last_ms == 100);
    for (int i = 0; i < 3; ++i) {
        g = running;
        float bad[] = {NAN, INFINITY, -0.31f};
        receive(&g, 70, (Pair){1, 3, -0.20f, bad[i]});
        expect_locked(g);
    }
    g = (Guard){0};
    request_arm(&g, 0);
    receive(&g, 10, forward);
    expect_locked(g);
    request_arm(&g, 20);
    tick(&g, 320);
    expect_locked(g);

    g = running;
    g.last_ms = UINT32_MAX - 99;
    tick(&g, 199);
    assert(g.mode == ARMED);
    tick(&g, 200);
    expect_locked(g);
    puts("All offline guard checks passed.");
    return 0;
}
