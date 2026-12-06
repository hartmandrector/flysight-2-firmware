// tests/test_pps_label.c
//
// PPS edge labelling from NAV-PVT (TIME-SYNC.md, Part B2).
// Reference values computed independently (Python datetime, GPS epoch
// 1980-01-06, UTC-based time of week).

#include <stdio.h>
#include <stdlib.h>
#include "mock_stm32.h"

#include "../FlySight/time.c"
#include "../FlySight/pps_label.h"

#define TEST(name) \
    printf("Testing: %s\n", #name); \
    test_##name(); \
    printf("  passed\n");

#define ASSERT_EQ(expected, actual) \
    if ((long long)(expected) != (long long)(actual)) { \
        printf("  FAIL line %d: expected %lld, got %lld\n", __LINE__, \
               (long long)(expected), (long long)(actual)); \
        exit(1); \
    }

// 2026-12-05 22:05:29 UTC: week 2447, UTC-based TOW 597929 s
#define T_YEAR 2026
#define T_MON  12
#define T_DAY  5
#define T_HOUR 22
#define T_MIN  5
#define T_SEC  29
#define T_WEEK 2447
#define T_TOW  597929LL

#define MS_PER_WEEK (604800LL * 1000)

static int64_t pvtMs(uint8_t sec, int32_t nano)
{
    return FS_PPS_UtcMs(T_YEAR, T_MON, T_DAY, T_HOUR, T_MIN, sec, nano);
}

static void test_utc_ms_matches_tim_tp_convention(void)
{
    // Same instant TIM-TP reported as week 2447, towMS 597929000 in RAW.UBX
    ASSERT_EQ((int64_t)T_WEEK * MS_PER_WEEK + T_TOW * 1000, pvtMs(T_SEC, 0));
    ASSERT_EQ((int64_t)T_WEEK * MS_PER_WEEK + T_TOW * 1000 + 749, pvtMs(T_SEC, 749981000));
}

static void test_negative_nano(void)
{
    // sec = 30, nano = -0.2 s is 29.8 s
    ASSERT_EQ(pvtMs(T_SEC, 800000000), pvtMs(T_SEC + 1, -200000000));
}

static void test_edge_after_pvt(void)
{
    // PVT epoch at :29.750 parsed 60 ms late; edge is the :30 second
    uint64_t parse = 10000000;
    uint64_t edge = parse - 60000 + 250000;
    uint32_t towMS = 0; uint16_t week = 0;

    ASSERT_EQ(PPS_LABEL_OK, FS_PPS_Label(pvtMs(T_SEC, 750000000), parse, edge, &towMS, &week));
    ASSERT_EQ(T_WEEK, week);
    ASSERT_EQ((T_TOW + 1) * 1000, towMS);
}

static void test_edge_before_pvt(void)
{
    // PVT epoch at :30.200 parsed 50 ms late; edge (:30) happened earlier
    uint64_t parse = 10000000;
    uint64_t edge = parse - 50000 - 200000;
    uint32_t towMS = 0; uint16_t week = 0;

    ASSERT_EQ(PPS_LABEL_OK, FS_PPS_Label(pvtMs(T_SEC + 1, 200000000), parse, edge, &towMS, &week));
    ASSERT_EQ((T_TOW + 1) * 1000, towMS);
}

static void test_latency_near_half_second_rejected(void)
{
    // 450 ms delivery latency: estimate 450 ms early, too close to ambiguous
    uint64_t parse = 10000000;
    uint64_t edge = parse - 450000 + 250000;
    uint32_t towMS = 0; uint16_t week = 0;

    ASSERT_EQ(PPS_LABEL_OFF_GRID, FS_PPS_Label(pvtMs(T_SEC, 750000000), parse, edge, &towMS, &week));
}

static void test_latency_over_half_second_not_mislabelled(void)
{
    // 600 ms latency would round to the previous second; must be rejected,
    // not labelled one second early
    uint64_t parse = 10000000;
    uint64_t edge = parse - 600000 + 250000;
    uint32_t towMS = 0; uint16_t week = 0;

    ASSERT_EQ(PPS_LABEL_OFF_GRID, FS_PPS_Label(pvtMs(T_SEC, 750000000), parse, edge, &towMS, &week));
}

static void test_stale_pvt(void)
{
    uint64_t parse = 10000000;
    uint32_t towMS = 0; uint16_t week = 0;

    ASSERT_EQ(PPS_LABEL_STALE, FS_PPS_Label(pvtMs(T_SEC, 0), parse, parse + 2000000, &towMS, &week));
    ASSERT_EQ(PPS_LABEL_STALE, FS_PPS_Label(pvtMs(T_SEC, 0), parse, parse - 2000000, &towMS, &week));
}

static void test_week_rollover(void)
{
    // PVT at Sat 23:59:59.900, edge at Sun 00:00:00 -> week 2448, TOW 0
    int64_t ms = FS_PPS_UtcMs(2026, 12, 5, 23, 59, 59, 900000000);
    uint64_t parse = 10000000;
    uint64_t edge = parse - 40000 + 100000;
    uint32_t towMS = 1; uint16_t week = 0;

    ASSERT_EQ(PPS_LABEL_OK, FS_PPS_Label(ms, parse, edge, &towMS, &week));
    ASSERT_EQ(2448, week);
    ASSERT_EQ(0, towMS);
}

static void test_locked_requires_recent_tim_tp(void)
{
    uint64_t edge = 10000000;
    uint64_t announced[2] = { edge - 900000, edge - 1900000 };
    uint64_t nextParsed[2] = { edge + 20000, edge - 980000 };
    uint64_t missed[2] = { edge - 2400000, edge - 3400000 };
    uint64_t stopped[2] = { edge - 3000000, edge - 4000000 };
    uint64_t firstAfter[2] = { edge + 20000, 0 };

    ASSERT_EQ(0, FS_PPS_Locked(0, announced, edge));      // never seen
    ASSERT_EQ(1, FS_PPS_Locked(2, announced, edge));      // announced this edge
    ASSERT_EQ(1, FS_PPS_Locked(2, nextParsed, edge));     // next one already parsed
    ASSERT_EQ(1, FS_PPS_Locked(2, missed, edge));         // one TIM-TP missed
    ASSERT_EQ(0, FS_PPS_Locked(2, stopped, edge));        // stopped
    ASSERT_EQ(0, FS_PPS_Locked(1, firstAfter, edge));     // first TIM-TP follows this edge
}

static void test_chain_consistency(void)
{
    int64_t ms = pvtMs(T_SEC, 0);
    uint64_t t = 10000000;

    ASSERT_EQ(1, FS_PPS_Consistent(ms, t, ms + 1000, t + 1000003));     // next second
    ASSERT_EQ(1, FS_PPS_Consistent(ms, t, ms + 600000, t + 600060000)); // 10 min gap, 100 ppm
    ASSERT_EQ(0, FS_PPS_Consistent(ms, t, ms + 600000, t + 600200000)); // 333 ppm
    ASSERT_EQ(0, FS_PPS_Consistent(ms, t, ms, t + 294364));            // same second again
    ASSERT_EQ(0, FS_PPS_Consistent(ms, t, ms + 1000, t + 1294364));    // phase jump
    ASSERT_EQ(0, FS_PPS_Consistent(ms, t, ms + 1000, t + 2000000));    // wrong second
}

static void test_unlocked_pulse_recording(void)
{
    // E:/26-12-06/00-20-44: NAV-PVT had valid RTC time (tAcc 0.66 ms, no fix)
    // while the pulse ran ~294 ms early. These edges were accepted as delivery
    // latency, then the locked edge repeated the label. Without TIM-TP the
    // early edges are now skipped; the locked one chains to its successor.
    // PVT for the second before, parsed 40 ms after its epoch
    uint64_t parse = 9992803 - 1000000 + 40000;
    uint32_t towMS = 0; uint16_t week = 0;

    // Bad edge passes the latency window (334 ms early), so only the lock
    // gate can reject it
    ASSERT_EQ(PPS_LABEL_OK, FS_PPS_Label(pvtMs(T_SEC - 1, 0), parse, 9698430, &towMS, &week));
    ASSERT_EQ(T_TOW * 1000, towMS);
    uint64_t none[2] = { 0, 0 };
    ASSERT_EQ(0, FS_PPS_Locked(0, none, 9698430));

    // First TIM-TP announced the 9.992803 edge; the following edge chains
    uint64_t first[2] = { 9992803 - 700000, 0 };
    ASSERT_EQ(1, FS_PPS_Locked(1, first, 9992803));
    ASSERT_EQ(1, FS_PPS_Consistent(pvtMs(T_SEC, 0), 9992803, pvtMs(T_SEC + 1, 0), 10992805));

    // Had the early chain been accepted, the locked edge is caught as a jump
    ASSERT_EQ(0, FS_PPS_Consistent(pvtMs(T_SEC, 0), 9698448, pvtMs(T_SEC, 0), 9992803));
}

int main(void)
{
    printf("Starting PPS label tests...\n\n");

    TEST(utc_ms_matches_tim_tp_convention);
    TEST(negative_nano);
    TEST(edge_after_pvt);
    TEST(edge_before_pvt);
    TEST(latency_near_half_second_rejected);
    TEST(latency_over_half_second_not_mislabelled);
    TEST(stale_pvt);
    TEST(week_rollover);
    TEST(locked_requires_recent_tim_tp);
    TEST(chain_consistency);
    TEST(unlocked_pulse_recording);

    printf("\nAll tests passed!\n");
    return 0;
}
