#define COMPETITION
// #define SHARED_MEM_TEST
// #define UNALIGNED_THREAD_TEST
// #define UNSAFE_THREAD_TEST
// #define THREAD_INFO
// #define SHM_INFO
// #define MUTEX_INFO

#ifdef MUTEX_INFO

#include <kipr/wombat.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <iostream>
#include <limits>
#include <numeric>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <fstream>

constexpr int TRIALS = 1000;
constexpr int OFFSET_US = 10;
constexpr int MOTOR_SPEED = 1500;

pthread_barrier_t start_barrier;

struct Sample {
    int64_t cmd_gap;
    int64_t m0_latency;
    int64_t m1_latency;
    int64_t motion_gap;
    int64_t mav0_time;
    int64_t mav1_time;
};

struct WorkerResult {
    timespec cmd_before;
    timespec cmd_after;
    timespec motion;
};

static inline int64_t us(const timespec &a, const timespec &b)
{
    return (b.tv_sec - a.tv_sec) * 1000000LL +
           (b.tv_nsec - a.tv_nsec) / 1000LL;
}

static inline timespec now()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return t;
}

void spin_us(int us_delay)
{
    auto start = now();

    while (true)
    {
        auto cur = now();

        if (us(start, cur) >= us_delay)
            break;

        asm volatile("" ::: "memory");
    }
}

void pin_cpu(int cpu)
{
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    pthread_setaffinity_np(pthread_self(),
                           sizeof(set),
                           &set);
}

void realtime(int prio)
{
    sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;

    pthread_setschedparam(
        pthread_self(),
        SCHED_FIFO,
        &sp);
}

struct WorkerArgs
{
    int port;
    int offset;
    int cpu;
    WorkerResult *result;
};

void *worker(void *arg)
{
    WorkerArgs *w = static_cast<WorkerArgs *>(arg);

    pin_cpu(w->cpu);
    realtime(80);

    pthread_barrier_wait(&start_barrier);

    if (w->offset)
        spin_us(w->offset);

    w->result->cmd_before = now();

    mav(w->port, MOTOR_SPEED);

    w->result->cmd_after = now();

    while (gmpc(w->port) == 0)
        asm volatile("" ::: "memory");

    w->result->motion = now();

    return nullptr;
}

struct Stats
{
    double mean;
    double stdev;
    int64_t min;
    int64_t max;
};

Stats compute(const std::vector<int64_t> &v)
{
    Stats s;

    s.min = std::numeric_limits<int64_t>::max();
    s.max = std::numeric_limits<int64_t>::min();

    double sum = 0.0;

    for (auto x : v)
    {
        sum += x;

        if (x < s.min)
            s.min = x;

        if (x > s.max)
            s.max = x;
    }

    s.mean = sum / v.size();

    double var = 0.0;

    for (auto x : v)
    {
        double d = x - s.mean;
        var += d * d;
    }

    s.stdev = std::sqrt(var / v.size());

    return s;
}

void print_stats(const char *name,
                 const std::vector<int64_t> &v)
{
    auto s = compute(v);

    std::cout << name << "\n";
    std::cout << "  mean : " << s.mean << " us\n";
    std::cout << "  std  : " << s.stdev << " us\n";
    std::cout << "  min  : " << s.min << " us\n";
    std::cout << "  max  : " << s.max << " us\n\n";
}

int main()
{
    init();

    pthread_barrier_init(&start_barrier, nullptr, 2);

    std::vector<Sample> samples;

    int collisions = 0;

    std::cout << "Running " << TRIALS
              << " trials with "
              << OFFSET_US
              << " us offset...\n";

    for (int i = 0; i < TRIALS; i++)
    {
        off(1);
        off(0);

        cmpc(0);
        cmpc(1);

        msleep(20);

        WorkerResult r0{};
        WorkerResult r1{};

        WorkerArgs a0{
            .port = 0,
            .offset = 0,
            .cpu = 0,
            .result = &r0};

        WorkerArgs a1{
            .port = 1,
            .offset = OFFSET_US,
            .cpu = 1,
            .result = &r1};

        pthread_t t0;
        pthread_t t1;

        pthread_create(&t0, nullptr, worker, &a0);
        pthread_create(&t1, nullptr, worker, &a1);

        pthread_join(t0, nullptr);
        pthread_join(t1, nullptr);

        off(1);
        off(0);

        int64_t gap = us(r0.cmd_before, r1.cmd_before);

        int64_t lat0 = us(r0.cmd_before, r0.motion);

        int64_t lat1 = us(r1.cmd_before, r1.motion);

        int64_t mgap = us(r0.motion, r1.motion);

        int64_t mav0 = us(r0.cmd_before, r0.cmd_after);

        int64_t mav1 = us(r1.cmd_before, r1.cmd_after);

samples.push_back({
    gap,
    lat0,
    lat1,
    mgap,
    mav0,
    mav1
});

        if (std::abs(mgap) > 1000)
            collisions++;

        if ((i % 100) == 0)
        {
            std::cout << i
                      << "/"
                      << TRIALS
                      << "\r"
                      << std::flush;
        }
    }

    std::ofstream json("results.ndjson");

for (size_t i = 0; i < samples.size(); i++)
{
    auto &s = samples[i];

    json << "{";
    json << "\"trial\":" << i << ",";
    json << "\"command_gap_us\":" << s.cmd_gap << ",";
    json << "\"motion_gap_us\":" << s.motion_gap << ",";
    json << "\"motor0_latency_us\":" << s.m0_latency << ",";
    json << "\"motor1_latency_us\":" << s.m1_latency << ",";
    json << "\"mav0_duration_us\":" << s.mav0_time << ",";
    json << "\"mav1_duration_us\":" << s.mav1_time;
    json << "}\n";
}

json.close();

    std::cout << "\n\n";

    std::vector<int64_t> cmd_gap;
std::vector<int64_t> motion_gap;
std::vector<int64_t> m0_latency;
std::vector<int64_t> m1_latency;
std::vector<int64_t> mav0_time;
std::vector<int64_t> mav1_time;

for (auto &s : samples)
{
    cmd_gap.push_back(s.cmd_gap);
    motion_gap.push_back(s.motion_gap);
    m0_latency.push_back(s.m0_latency);
    m1_latency.push_back(s.m1_latency);
    mav0_time.push_back(s.mav0_time);
    mav1_time.push_back(s.mav1_time);
}

    std::cout << "Collisions (>1 ms motion gap): "
              << collisions
              << " / "
              << TRIALS
              << " ("
              << (100.0 * collisions / TRIALS)
              << "%)\n";

    pthread_barrier_destroy(&start_barrier);

    off(1);
    off(0);

    return 0;
}

#endif

#ifdef SHM_INFO
#include "bridge/bridge.h"
#include "driving/driving.h"
#include "proprietary/robot_specs.h"
#include <iostream>
#include <chrono>
using namespace SHM_FUNCTIONS;
using namespace NEXUS_FRONTEND;
using namespace PROPRIETARY;

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <iostream>
#include <limits>
#include <numeric>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <fstream>

constexpr int TRIALS = 1000;
constexpr int OFFSET_US = 10;
constexpr int MOTOR_SPEED = 1500;

pthread_barrier_t start_barrier;

struct Sample {
    int64_t cmd_gap;
    int64_t m0_latency;
    int64_t m1_latency;
    int64_t motion_gap;
    int64_t mav0_time;
    int64_t mav1_time;
};

struct WorkerResult {
    timespec cmd_before;
    timespec cmd_after;
    timespec motion;
};

static inline int64_t us(const timespec &a, const timespec &b)
{
    return (b.tv_sec - a.tv_sec) * 1000000LL +
           (b.tv_nsec - a.tv_nsec) / 1000LL;
}

static inline timespec now()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return t;
}

void spin_us(int us_delay)
{
    auto start = now();

    while (true)
    {
        auto cur = now();

        if (us(start, cur) >= us_delay)
            break;

        asm volatile("" ::: "memory");
    }
}

void pin_cpu(int cpu)
{
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    pthread_setaffinity_np(pthread_self(),
                           sizeof(set),
                           &set);
}

void realtime(int prio)
{
    sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;

    pthread_setschedparam(
        pthread_self(),
        SCHED_FIFO,
        &sp);
}

struct WorkerArgs
{
    int port;
    int offset;
    int cpu;
    WorkerResult *result;
};

void *worker(void *arg)
{
    WorkerArgs *w = static_cast<WorkerArgs *>(arg);

    pin_cpu(w->cpu);
    realtime(80);

    pthread_barrier_wait(&start_barrier);

    if (w->offset)
        spin_us(w->offset);

    w->result->cmd_before = now();

    mav(w->port, MOTOR_SPEED);

    w->result->cmd_after = now();

    while (gmpc(w->port) == 0)
        asm volatile("" ::: "memory");

    w->result->motion = now();

    return nullptr;
}

struct Stats
{
    double mean;
    double stdev;
    int64_t min;
    int64_t max;
};

Stats compute(const std::vector<int64_t> &v)
{
    Stats s;

    s.min = std::numeric_limits<int64_t>::max();
    s.max = std::numeric_limits<int64_t>::min();

    double sum = 0.0;

    for (auto x : v)
    {
        sum += x;

        if (x < s.min)
            s.min = x;

        if (x > s.max)
            s.max = x;
    }

    s.mean = sum / v.size();

    double var = 0.0;

    for (auto x : v)
    {
        double d = x - s.mean;
        var += d * d;
    }

    s.stdev = std::sqrt(var / v.size());

    return s;
}

void print_stats(const char *name,
                 const std::vector<int64_t> &v)
{
    auto s = compute(v);

    std::cout << name << "\n";
    std::cout << "  mean : " << s.mean << " us\n";
    std::cout << "  std  : " << s.stdev << " us\n";
    std::cout << "  min  : " << s.min << " us\n";
    std::cout << "  max  : " << s.max << " us\n\n";
}

int main()
{
    init();

    pthread_barrier_init(&start_barrier, nullptr, 2);

    std::vector<Sample> samples;

    int collisions = 0;

    std::cout << "Running " << TRIALS
              << " trials with "
              << OFFSET_US
              << " us offset...\n";

    for (int i = 0; i < TRIALS; i++)
    {
        off(1);
        off(0);

        cmpc(0);
        cmpc(1);

        msleep(20);

        WorkerResult r0{};
        WorkerResult r1{};

        WorkerArgs a0{
            .port = 0,
            .offset = 0,
            .cpu = 0,
            .result = &r0};

        WorkerArgs a1{
            .port = 1,
            .offset = OFFSET_US,
            .cpu = 1,
            .result = &r1};

        pthread_t t0;
        pthread_t t1;

        pthread_create(&t0, nullptr, worker, &a0);
        pthread_create(&t1, nullptr, worker, &a1);

        pthread_join(t0, nullptr);
        pthread_join(t1, nullptr);

        off(1);
        off(0);

        int64_t gap = us(r0.cmd_before, r1.cmd_before);

        int64_t lat0 = us(r0.cmd_before, r0.motion);

        int64_t lat1 = us(r1.cmd_before, r1.motion);

        int64_t mgap = us(r0.motion, r1.motion);

        int64_t mav0 = us(r0.cmd_before, r0.cmd_after);

        int64_t mav1 = us(r1.cmd_before, r1.cmd_after);

samples.push_back({
    gap,
    lat0,
    lat1,
    mgap,
    mav0,
    mav1
});

        if (std::abs(mgap) > 1000)
            collisions++;

        if ((i % 100) == 0)
        {
            std::cout << i
                      << "/"
                      << TRIALS
                      << "\r"
                      << std::flush;
        }
    }

    std::ofstream json("results.ndjson");

for (size_t i = 0; i < samples.size(); i++)
{
    auto &s = samples[i];

    json << "{";
    json << "\"trial\":" << i << ",";
    json << "\"command_gap_us\":" << s.cmd_gap << ",";
    json << "\"motion_gap_us\":" << s.motion_gap << ",";
    json << "\"motor0_latency_us\":" << s.m0_latency << ",";
    json << "\"motor1_latency_us\":" << s.m1_latency << ",";
    json << "\"mav0_duration_us\":" << s.mav0_time << ",";
    json << "\"mav1_duration_us\":" << s.mav1_time;
    json << "}\n";
}

json.close();

    std::cout << "\n\n";

    std::vector<int64_t> cmd_gap;
std::vector<int64_t> motion_gap;
std::vector<int64_t> m0_latency;
std::vector<int64_t> m1_latency;
std::vector<int64_t> mav0_time;
std::vector<int64_t> mav1_time;

for (auto &s : samples)
{
    cmd_gap.push_back(s.cmd_gap);
    motion_gap.push_back(s.motion_gap);
    m0_latency.push_back(s.m0_latency);
    m1_latency.push_back(s.m1_latency);
    mav0_time.push_back(s.mav0_time);
    mav1_time.push_back(s.mav1_time);
}

    std::cout << "Collisions (>1 ms motion gap): "
              << collisions
              << " / "
              << TRIALS
              << " ("
              << (100.0 * collisions / TRIALS)
              << "%)\n";

    pthread_barrier_destroy(&start_barrier);

    off(1);
    off(0);

    return 0;
}

#endif

#ifdef THREAD_INFO

#include <kipr/wombat.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <iostream>
#include <limits>
#include <numeric>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <fstream>

constexpr int TRIALS = 1000;
constexpr int OFFSET_US = 10;
constexpr int MOTOR_SPEED = 1500;

pthread_barrier_t start_barrier;

struct Sample {
    int64_t cmd_gap;
    int64_t m0_latency;
    int64_t m1_latency;
    int64_t motion_gap;
    int64_t mav0_time;
    int64_t mav1_time;
};

struct WorkerResult {
    timespec cmd_before;
    timespec cmd_after;
    timespec motion;
};

static inline int64_t us(const timespec &a, const timespec &b)
{
    return (b.tv_sec - a.tv_sec) * 1000000LL +
           (b.tv_nsec - a.tv_nsec) / 1000LL;
}

static inline timespec now()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return t;
}

void spin_us(int us_delay)
{
    auto start = now();

    while (true)
    {
        auto cur = now();

        if (us(start, cur) >= us_delay)
            break;

        asm volatile("" ::: "memory");
    }
}

void pin_cpu(int cpu)
{
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    pthread_setaffinity_np(pthread_self(),
                           sizeof(set),
                           &set);
}

void realtime(int prio)
{
    sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;

    pthread_setschedparam(
        pthread_self(),
        SCHED_FIFO,
        &sp);
}

struct WorkerArgs
{
    int port;
    int offset;
    int cpu;
    WorkerResult *result;
};

void *worker(void *arg)
{
    WorkerArgs *w = static_cast<WorkerArgs *>(arg);

    pin_cpu(w->cpu);
    realtime(80);

    pthread_barrier_wait(&start_barrier);

    if (w->offset)
        spin_us(w->offset);

    w->result->cmd_before = now();

    mav(w->port, MOTOR_SPEED);

    w->result->cmd_after = now();

    while (gmpc(w->port) == 0)
        asm volatile("" ::: "memory");

    w->result->motion = now();

    return nullptr;
}

struct Stats
{
    double mean;
    double stdev;
    int64_t min;
    int64_t max;
};

Stats compute(const std::vector<int64_t> &v)
{
    Stats s;

    s.min = std::numeric_limits<int64_t>::max();
    s.max = std::numeric_limits<int64_t>::min();

    double sum = 0.0;

    for (auto x : v)
    {
        sum += x;

        if (x < s.min)
            s.min = x;

        if (x > s.max)
            s.max = x;
    }

    s.mean = sum / v.size();

    double var = 0.0;

    for (auto x : v)
    {
        double d = x - s.mean;
        var += d * d;
    }

    s.stdev = std::sqrt(var / v.size());

    return s;
}

void print_stats(const char *name,
                 const std::vector<int64_t> &v)
{
    auto s = compute(v);

    std::cout << name << "\n";
    std::cout << "  mean : " << s.mean << " us\n";
    std::cout << "  std  : " << s.stdev << " us\n";
    std::cout << "  min  : " << s.min << " us\n";
    std::cout << "  max  : " << s.max << " us\n\n";
}

int main()
{
    ao();

    pthread_barrier_init(&start_barrier, nullptr, 2);

    std::vector<Sample> samples;

    int collisions = 0;

    std::cout << "Running " << TRIALS
              << " trials with "
              << OFFSET_US
              << " us offset...\n";

    for (int i = 0; i < TRIALS; i++)
    {
        ao();

        cmpc(0);
        cmpc(1);

        msleep(20);

        WorkerResult r0{};
        WorkerResult r1{};

        WorkerArgs a0{
            .port = 0,
            .offset = 0,
            .cpu = 0,
            .result = &r0};

        WorkerArgs a1{
            .port = 1,
            .offset = OFFSET_US,
            .cpu = 1,
            .result = &r1};

        pthread_t t0;
        pthread_t t1;

        pthread_create(&t0, nullptr, worker, &a0);
        pthread_create(&t1, nullptr, worker, &a1);

        pthread_join(t0, nullptr);
        pthread_join(t1, nullptr);

        ao();

        int64_t gap = us(r0.cmd_before, r1.cmd_before);

        int64_t lat0 = us(r0.cmd_before, r0.motion);

        int64_t lat1 = us(r1.cmd_before, r1.motion);

        int64_t mgap = us(r0.motion, r1.motion);

        int64_t mav0 = us(r0.cmd_before, r0.cmd_after);

        int64_t mav1 = us(r1.cmd_before, r1.cmd_after);

samples.push_back({
    gap,
    lat0,
    lat1,
    mgap,
    mav0,
    mav1
});

        if (std::abs(mgap) > 1000)
            collisions++;

        if ((i % 100) == 0)
        {
            std::cout << i
                      << "/"
                      << TRIALS
                      << "\r"
                      << std::flush;
        }
    }

    std::ofstream json("results.ndjson");

for (size_t i = 0; i < samples.size(); i++)
{
    auto &s = samples[i];

    json << "{";
    json << "\"trial\":" << i << ",";
    json << "\"command_gap_us\":" << s.cmd_gap << ",";
    json << "\"motion_gap_us\":" << s.motion_gap << ",";
    json << "\"motor0_latency_us\":" << s.m0_latency << ",";
    json << "\"motor1_latency_us\":" << s.m1_latency << ",";
    json << "\"mav0_duration_us\":" << s.mav0_time << ",";
    json << "\"mav1_duration_us\":" << s.mav1_time;
    json << "}\n";
}

json.close();

    std::cout << "\n\n";

    std::vector<int64_t> cmd_gap;
std::vector<int64_t> motion_gap;
std::vector<int64_t> m0_latency;
std::vector<int64_t> m1_latency;
std::vector<int64_t> mav0_time;
std::vector<int64_t> mav1_time;

for (auto &s : samples)
{
    cmd_gap.push_back(s.cmd_gap);
    motion_gap.push_back(s.motion_gap);
    m0_latency.push_back(s.m0_latency);
    m1_latency.push_back(s.m1_latency);
    mav0_time.push_back(s.mav0_time);
    mav1_time.push_back(s.mav1_time);
}

    std::cout << "Collisions (>1 ms motion gap): "
              << collisions
              << " / "
              << TRIALS
              << " ("
              << (100.0 * collisions / TRIALS)
              << "%)\n";

    pthread_barrier_destroy(&start_barrier);

    ao();

    return 0;
}

#endif


#ifdef UNSAFE_THREAD_TEST

#include <iostream>
#include <chrono>
#include <thread>
#include <kipr/wombat.h>

void threadExec() {
    cmpc(0);
    while (gmpc(0) != 0);

    auto start_time = std::chrono::high_resolution_clock::now();

    mav(0, 1500);

    while (gmpc(0) == 0) {
        asm volatile("yield" ::: "memory");
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    
    mav(0, 0);

    auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
    double elapsed_ms = elapsed_us / 1000.0;

    std::cout << "Direct Thread Driver Latency: " << elapsed_us << " microseconds (" << elapsed_ms << " ms)" << std::endl;
}

int main() {

    std::thread worker(threadExec);
    worker.join();

    return 0;
}

#endif

#ifdef UNALIGNED_THREAD_TEST

#include <iostream>
#include <chrono>
#include <thread>
#include <atomic>
#include <kipr/wombat.h>

std::atomic<bool> g_running{true};
std::atomic<int32_t> g_motor_position{0};

void naiveSensorBroker() {
    while (g_running.load(std::memory_order_relaxed)) {
        g_motor_position.store(gmpc(0), std::memory_order_release);
    }
}

int main() {
    cmpc(0);
    while (gmpc(0) != 0);

    g_motor_position.store(0);
    std::thread brokerThread(naiveSensorBroker);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto start_time = std::chrono::high_resolution_clock::now();

    mav(0, 1500);

    while (g_motor_position.load(std::memory_order_acquire) == 0) asm volatile("yield" ::: "memory");

    auto end_time = std::chrono::high_resolution_clock::now();
    
    mav(0, 0);
    g_running.store(false);
    if (brokerThread.joinable()) {
        brokerThread.join();
    }

    auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
    double elapsed_ms = elapsed_us / 1000.0;

    std::cout << "Threaded Round-Trip Latency: " << elapsed_us << " microseconds (" << elapsed_ms << " ms)" << std::endl;

    return 0;
}

#endif

#ifdef SHARED_MEM_TEST
#include "bridge/bridge.h"
#include "driving/driving.h"
#include "proprietary/robot_specs.h"
#include <iostream>
#include <chrono>
using namespace SHM_FUNCTIONS;
using namespace NEXUS_FRONTEND;
using namespace PROPRIETARY;

int main(){
    init();
    cmpc(0);
    while(!gmpc(0) == 0);
    auto start_time = std::chrono::high_resolution_clock::now();
    mav(0, 1500);
    while(gmpc(0) == 0);
    mav(0, 0);
    auto end_time = std::chrono::high_resolution_clock::now();

    auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
    double elapsed_ms = elapsed_us / 1000.0;

std::cout << "Total Round-Trip Latency: " << elapsed_us << " microseconds (" << elapsed_ms << " ms)" << std::endl;

    return 0;
}
#endif

#ifdef COMPETITION

#include "bridge/bridge.h"
#include "driving/driving.h"
#include "proprietary/robot_specs.h"
#include <iostream>

#define a 'a'
#define b 'b'
#define c 'c'

using namespace SHM_FUNCTIONS;
using namespace NEXUS_FRONTEND;
using namespace PROPRIETARY;

int main() {

    clear_fb();
    
    init();

    enable_servos();
    #ifdef ARM_BOT
    set_servo_position(CLAW_PORT, CLAW_CLOSED);
    set_servo_position(BASE_PORT, BASE_START_POS);
    set_servo_position(JOINT_PORT, JOINT_START_POS);
    #endif
    #ifdef CONE_BOT
    set_servo_position(CONE_HOLDER_PORT, CONE_HOLDER_UP);
    #endif

    for (int i = 0; i < 4; i ++) { cmpc(i); off(i); }



    while (true) {
        std::cout << "Program Menu" << std::endl << std::flush;
        set_button_text(a, "HIDDEN");
        set_button_text(c, "HIDDEN");
        set_button_text(b, "Run Program");

        while (!isInputAvailable()) msleep(50);


        if (b_button()) {
            std::cout << "Running main program" << std::endl;
            PROPRIETARY::main();
        }
    }


    mav(0, 0);
    mav(1, 0);
    msleep(50);
    destruct();
    return 0;
}

#endif