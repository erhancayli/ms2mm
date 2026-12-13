// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm probe: an internal check of the machine we run on, for our own
// verification only. Its output is never published (README, notice 3).
//
// A thread at a high priority waits for a 1 ms periodic timer pulse and
// counts how often the gap between two pulses is much longer than 1 ms.
// Nothing else in ms2mm is involved, so long gaps here mean the whole
// machine paused (on a virtual machine: the host did not run the guest),
// not that the ms2mm chain was slow.
#include <errno.h>
#include <sys/neutrino.h>

#include <algorithm>
#include <cstdio>

#include "protocol.hpp"
#include "roles.hpp"
#include "rt.hpp"

namespace ms2mm::qnx {

int run_probe(int seconds, int priority) {
    constexpr std::int64_t kPeriodNs = 1'000'000;
    if (seconds < 1) {
        seconds = 1;
    }
    if (const int e = set_thread_priority(priority); e != 0) {
        std::fprintf(stderr, "probe: cannot set priority %d (error %d)\n", priority, e);
    }
    const int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    if (chid == -1) {
        std::perror("probe: ChannelCreate");
        return 1;
    }
    PulseTimer timer;
    if (!timer.start(chid, app::kPulseTick, priority, kPeriodNs)) {
        std::perror("probe: timer");
        return 1;
    }
    std::printf("probe: %d s at priority %d, 1 ms timer ... [internal only, do not publish]\n",
                seconds, priority);
    std::fflush(stdout);

    // gap buckets (ms): <=2, <=5, <=10, <=20, >20
    unsigned long long bucket[5] = {0, 0, 0, 0, 0};
    unsigned long long pulses = 0;
    std::int64_t max_gap = 0;
    const std::int64_t start = app::mono_ns();
    const std::int64_t end = start + static_cast<std::int64_t>(seconds) * 1'000'000'000;
    std::int64_t prev = -1;
    for (;;) {
        struct _pulse p;
        const rcvid_t rcvid = MsgReceive(chid, &p, sizeof p, nullptr);
        if (rcvid == -1) {
            if (errno == EINTR) {
                continue;
            }
            std::perror("probe: MsgReceive");
            return 1;
        }
        if (rcvid != 0) {
            MsgError(rcvid, ENOSYS);
            continue;
        }
        const std::int64_t now = app::mono_ns();
        if (prev >= 0) {
            const std::int64_t gap = now - prev;
            max_gap = std::max(max_gap, gap);
            const int b = gap <= 2'000'000 ? 0 : gap <= 5'000'000 ? 1 : gap <= 10'000'000 ? 2
                        : gap <= 20'000'000 ? 3 : 4;
            ++bucket[b];
        }
        prev = now;
        ++pulses;
        if (now >= end) {
            break;
        }
    }
    timer.stop();
    std::printf("probe: [internal only, do not publish]\n");
    std::printf("  pulses %llu   longest gap %.1f ms\n", pulses, static_cast<double>(max_gap) / 1e6);
    std::printf("  gaps <=2 ms %llu   <=5 ms %llu   <=10 ms %llu   <=20 ms %llu   >20 ms %llu\n",
                bucket[0], bucket[1], bucket[2], bucket[3], bucket[4]);
    return 0;
}

}  // namespace ms2mm::qnx
