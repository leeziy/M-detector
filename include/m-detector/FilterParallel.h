#pragma once
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <pthread.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <tbb/global_control.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

namespace md_parallel {
// An arena slot can migrate between OS threads. Keep the name on the TID,
// and release its number only when that thread exits.
inline std::atomic<unsigned> assigned{0};
struct Worker {
    unsigned bit = 0;
    Worker() {
        for (unsigned i = 0; i < 3; ++i) {
            unsigned candidate = 1u << i;
            if (assigned.fetch_or(candidate) & candidate) continue;
            bit = candidate;
            char name[16];
            std::snprintf(name, sizeof name, "md_tbb_%u", i + 1);
            if (pthread_setname_np(pthread_self(), name)) std::abort();
            return;
        }
        // A replacement may arrive before its predecessor has finished exiting.
        char name[16];
        std::snprintf(name, sizeof name, "md_tbb_%d", int(syscall(SYS_gettid)));
        if (pthread_setname_np(pthread_self(), name)) std::abort();
    }
    ~Worker() { if (bit) assigned.fetch_and(~bit); }
};

inline void identify(pthread_t caller) {
    if (!pthread_equal(caller, pthread_self())) {
        static thread_local Worker identity;
    }
}

struct Mark {
    int code;
    explicit Mark(int start): code(start) { syscall(SYS_kill, code, 0); }
    ~Mark() { syscall(SYS_kill, code + 1, 0); }
};

inline tbb::task_arena &arena() {
    static tbb::global_control limit(tbb::global_control::max_allowed_parallelism, 4);
    static tbb::task_arena pool(4, 1);
    return pool;
}

inline void warmup() {
    const auto caller = pthread_self();
    arena().execute([&] {
        tbb::parallel_for(0, 32, [caller](int) {
            identify(caller);
            usleep(1000);
        });
    });
}

// One marker pair per block, including blocks run by the md_filter caller.
template<class Range, class Body>
void each(int marker, const Range &indices, const Body &body) {
    const auto caller = pthread_self();
    arena().execute([&] {
        tbb::parallel_for(tbb::blocked_range<size_t>(0, indices.size(), 256),
            [&](const tbb::blocked_range<size_t> &part) {
                identify(caller);
                Mark mark(marker);
                for (auto i = part.begin(); i != part.end(); ++i) body(indices[i]);
            });
    });
}
}
