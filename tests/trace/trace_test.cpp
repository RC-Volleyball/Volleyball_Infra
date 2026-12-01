#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>
#include <vector>

#include "vbi/trace.hpp"

namespace {

vbi::MsgHeader make_header(uint64_t seq, uint64_t trace_id) {
    vbi::MsgHeader hdr;
    hdr.seq = seq;
    hdr.trace_id = trace_id;
    hdr.sensor_ts_ns = vbi::now_boottime_ns();
    hdr.pub_ts_ns = hdr.sensor_ts_ns;
    hdr.source_hash = vbi::fnv1a_64("trace_unit_test");
    return hdr;
}

#if !VBI_TRACING_ENABLED

TEST(TraceOffTest, CompileTimeNoOpHasZeroSideEffects) {
    static_assert(!vbi::trace::enabled());
    static_assert(!vbi::trace::session_active());
    EXPECT_FALSE(vbi::trace::enabled());
    EXPECT_TRUE(vbi::trace::init({true, 64U}));
    EXPECT_FALSE(vbi::trace::enabled());
    EXPECT_FALSE(vbi::trace::session_active());
    EXPECT_FALSE(vbi::trace::wait_for_session(1U));

    int side_effects = 0;
    auto bump = [&side_effects]() -> uint64_t {
        ++side_effects;
        return 99U;
    };
    VBI_TRACE_SCOPE("vbi.pipeline", "noop_scope", bump());
    EXPECT_EQ(side_effects, 0);

    const auto hdr = make_header(1U, 100U);
    vbi::trace::on_publish("/noop", hdr);
    vbi::trace::on_receive("/noop", hdr);
    EXPECT_EQ(vbi::trace::export_pending(128U), 0U);

    const auto stats = vbi::trace::statistics();
    EXPECT_EQ(stats.recorded, 0U);
    EXPECT_EQ(stats.exported, 0U);
    EXPECT_EQ(stats.dropped_capacity, 0U);
    EXPECT_EQ(stats.dropped_contention, 0U);

    vbi::trace::shutdown();
}

#else

TEST(TraceOnTest, InitExportAndShutdownLifecycle) {
    vbi::trace::TraceOptions opts;
    opts.in_process = true;
    opts.ring_capacity = 64U;
    ASSERT_TRUE(vbi::trace::init(opts));
    EXPECT_TRUE(vbi::trace::enabled());
    EXPECT_TRUE(vbi::trace::session_active());
    EXPECT_TRUE(vbi::trace::wait_for_session(100U));

    {
        VBI_TRACE_SCOPE("vbi.pipeline", "detect", 777U);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    const auto hdr = make_header(1U, 777U);
    vbi::trace::on_publish("/ball", hdr);
    vbi::trace::on_receive("/ball", hdr);

    auto stats = vbi::trace::statistics();
    EXPECT_EQ(stats.recorded, 4U);
    EXPECT_EQ(stats.exported, 0U);
    EXPECT_EQ(stats.dropped_capacity, 0U);
    EXPECT_EQ(stats.dropped_contention, 0U);

    EXPECT_EQ(vbi::trace::export_pending(128U), 4U);
    stats = vbi::trace::statistics();
    EXPECT_EQ(stats.exported, 4U);
    EXPECT_EQ(vbi::trace::export_pending(128U), 0U);

    vbi::trace::shutdown();
    EXPECT_FALSE(vbi::trace::enabled());
    EXPECT_FALSE(vbi::trace::session_active());
}

TEST(TraceOnTest, RejectsInvalidCapacity) {
    EXPECT_FALSE(vbi::trace::init({true, 0U}));
    EXPECT_FALSE(vbi::trace::init({true, vbi::trace::kMaxRingCapacity + 1U}));
    EXPECT_FALSE(vbi::trace::enabled());
}

TEST(TraceOnTest, RingOverflowDropsWithoutBlocking) {
    vbi::trace::TraceOptions opts;
    opts.in_process = true;
    opts.ring_capacity = 8U;
    ASSERT_TRUE(vbi::trace::init(opts));

    for (uint64_t i = 1U; i <= 20U; ++i) {
        vbi::trace::on_publish("/overflow", make_header(i, 1000U + i));
    }

    auto stats = vbi::trace::statistics();
    EXPECT_EQ(stats.recorded, 8U);
    EXPECT_EQ(stats.dropped_capacity, 12U);
    EXPECT_EQ(stats.dropped_contention, 0U);

    EXPECT_EQ(vbi::trace::export_pending(4U), 4U);
    EXPECT_EQ(vbi::trace::export_pending(16U), 4U);

    stats = vbi::trace::statistics();
    EXPECT_EQ(stats.exported, 8U);

    for (uint64_t i = 21U; i <= 24U; ++i) {
        vbi::trace::on_receive("/overflow", make_header(i, 1000U + i));
    }
    EXPECT_EQ(vbi::trace::export_pending(16U), 4U);
    EXPECT_EQ(vbi::trace::statistics().recorded, 12U);

    vbi::trace::shutdown();
}

TEST(TraceOnTest, ZeroDeadlockUnderContention) {
    vbi::trace::TraceOptions opts;
    opts.in_process = true;
    opts.ring_capacity = 16384U;
    ASSERT_TRUE(vbi::trace::init(opts));

    constexpr std::size_t kThreads = 8U;
    constexpr std::size_t kIters = 1000U;
    std::atomic<bool> start{false};
    std::atomic<bool> done{false};
    std::vector<std::thread> workers;
    workers.reserve(kThreads);

    for (std::size_t t = 0U; t < kThreads; ++t) {
        workers.emplace_back([t, &start] {
            while (!start.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            for (std::size_t i = 0U; i < kIters; ++i) {
                const uint64_t id = static_cast<uint64_t>(t * kIters + i + 1U);
                vbi::trace::on_publish("/contention", make_header(id, id));
            }
        });
    }

    std::thread exporter([&start, &done] {
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        while (!done.load(std::memory_order_acquire)) {
            vbi::trace::export_pending(256U);
            std::this_thread::yield();
        }
    });

    start.store(true, std::memory_order_release);
    for (auto& w : workers) {
        w.join();
    }
    done.store(true, std::memory_order_release);
    exporter.join();

    while (vbi::trace::export_pending(4096U) > 0U) {
    }

    const auto stats = vbi::trace::statistics();
    EXPECT_EQ(stats.recorded + stats.dropped_capacity + stats.dropped_contention,
              kThreads * kIters);
    EXPECT_EQ(stats.exported, stats.recorded);

    vbi::trace::shutdown();
}

TEST(TraceOnTest, ReinitializeAfterShutdown) {
    ASSERT_TRUE(vbi::trace::init({true, 16U}));
    {
        VBI_TRACE_SCOPE("vbi.control", "cycle_a", 1U);
    }
    EXPECT_EQ(vbi::trace::export_pending(32U), 2U);
    vbi::trace::shutdown();

    ASSERT_TRUE(vbi::trace::init({true, 32U}));
    {
        VBI_TRACE_SCOPE("vbi.ros", "bridge_b", 2U);
    }
    EXPECT_EQ(vbi::trace::export_pending(32U), 2U);
    EXPECT_EQ(vbi::trace::statistics().recorded, 2U);
    vbi::trace::shutdown();
}

#endif

} // namespace
