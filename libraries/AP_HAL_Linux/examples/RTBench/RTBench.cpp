/*
  measure the parts of the Linux HAL that matter for real-time use. Run it as
  root on a PREEMPT_RT kernel. Without root it still runs, but the threads are
  not real-time and the tests that need priorities or a clock step are skipped.

  each line is one result, times are in microseconds
 */
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <AP_HAL_Linux/AP_HAL_Linux.h>
#include <AP_HAL_Linux/Semaphores.h>
#include <AP_HAL_Linux/Thread.h>
#include <AP_HAL_Linux/CANSocketIface.h>

#include <algorithm>
#include <alloca.h>
#include <atomic>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using namespace Linux;

static uint64_t now_us()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000;
}

static void spin_us(uint32_t us)
{
    const uint64_t end = now_us() + us;
    while (now_us() < end) {}
}

static void report(const char *name, uint32_t *v, uint32_t n)
{
    if (n == 0) {
        printf("%-24s no samples\n", name);
        return;
    }
    std::sort(v, v+n);
    uint64_t sum = 0;
    for (uint32_t i=0; i<n; i++) {
        sum += v[i];
    }
    printf("%-24s n=%u mean=%u p50=%u p99=%u p99.9=%u max=%u\n",
           name, unsigned(n), unsigned(sum/n), unsigned(v[n/2]), unsigned(v[uint64_t(n)*99/100]),
           unsigned(v[uint64_t(n)*999/1000]), unsigned(v[n-1]));
    fflush(stdout);
}

// a plain thread with a priority, pinned to one CPU
struct Worker {
    pthread_t thread;
    AP_HAL::MemberProc proc;
    bool start(AP_HAL::MemberProc _proc, int prio, int cpu)
    {
        proc = _proc;
        pthread_attr_t attr;
        pthread_attr_init(&attr);
        if (geteuid() == 0) {
            struct sched_param param = { .sched_priority = prio };
            pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
            pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
            pthread_attr_setschedparam(&attr, &param);
        }
        if (cpu >= 0) {
            cpu_set_t set;
            CPU_ZERO(&set);
            CPU_SET(cpu, &set);
            pthread_attr_setaffinity_np(&attr, sizeof(set), &set);
        }
        const bool ok = pthread_create(&thread, &attr, entry, this) == 0;
        pthread_attr_destroy(&attr);
        return ok;
    }
    static void *entry(void *arg)
    {
        ((Worker *)arg)->proc();
        return nullptr;
    }
    void join() { pthread_join(thread, nullptr); }
};

/*
  a 1kHz PeriodicThread. One run of 50 takes 1.2ms, so the next one starts
  late. After this the runs should be back on the 1ms grid
 */
class BenchPeriodic : public PeriodicThread {
public:
    BenchPeriodic() : PeriodicThread(FUNCTOR_BIND_MEMBER(&BenchPeriodic::tick, void)) {}
    static const uint32_t N = 10000;
    uint32_t v[N];
    uint64_t t[N];
    std::atomic<uint32_t> count{0};
    void tick()
    {
        const uint32_t i = count;
        if (i < N) {
            t[i] = now_us();
            if (i % 50 == 49) {
                spin_us(1200);
            }
            count = i + 1;
        }
    }
    void result()
    {
        for (uint32_t i=1; i<N; i++) {
            v[i-1] = abs(int64_t(t[i] - t[i-1]) - 1000);
        }
        report("periodic 1kHz interval", v, N-1);
        printf("%-24s %d us in %u periods\n", "periodic 1kHz shift",
               int(int64_t(t[N-1] - t[0]) - int64_t(N-1) * 1000), unsigned(N));
    }
};

static BenchPeriodic periodic;

/*
  time from give() in one thread to the return of take(timeout) in another
 */
class BenchLock {
public:
    HAL_Semaphore sem;
    std::atomic<bool> held;
    std::atomic<uint64_t> t_give;
    uint32_t v[500];
    void holder()
    {
        for (uint32_t i=0; i<ARRAY_SIZE(v); i++) {
            sem.take_blocking();
            held = true;
            usleep(2000);
            t_give = now_us();
            sem.give();
            while (held) {
                usleep(100);
            }
        }
    }
    void waiter()
    {
        for (uint32_t i=0; i<ARRAY_SIZE(v); i++) {
            while (!held) {
                usleep(100);
            }
            v[i] = 0;
            if (sem.take(100)) {
                v[i] = now_us() - t_give;
                sem.give();
            }
            held = false;
        }
    }
    void run()
    {
        Worker a, b;
        a.start(FUNCTOR_BIND_MEMBER(&BenchLock::holder, void), 10, -1);
        b.start(FUNCTOR_BIND_MEMBER(&BenchLock::waiter, void), 12, -1);
        a.join();
        b.join();
        report("take(timeout) latency", v, ARRAY_SIZE(v));
    }
};

static BenchLock lock;

/*
  priority inversion on one CPU. A low thread holds the lock and needs 2ms of
  CPU, a middle thread needs 30ms of CPU, a high thread wants the lock. With
  priority inheritance the high thread waits 2ms, without it 32ms
 */
class BenchInversion {
public:
    HAL_Semaphore sem;
    std::atomic<bool> held;
    uint32_t v[20];
    uint32_t idx;
    void low()
    {
        sem.take_blocking();
        held = true;
        spin_us(2000);
        sem.give();
    }
    void middle()
    {
        spin_us(30000);
    }
    void high()
    {
        const uint64_t t0 = now_us();
        const bool ok = sem.take(1000);
        v[idx] = now_us() - t0;
        if (ok) {
            sem.give();
        }
    }
    void run()
    {
        for (idx=0; idx<ARRAY_SIZE(v); idx++) {
            Worker l, m, h;
            held = false;
            l.start(FUNCTOR_BIND_MEMBER(&BenchInversion::low, void), 2, 1);
            while (!held) {
                usleep(50);
            }
            h.start(FUNCTOR_BIND_MEMBER(&BenchInversion::high, void), 12, 1);
            m.start(FUNCTOR_BIND_MEMBER(&BenchInversion::middle, void), 8, 1);
            l.join();
            m.join();
            h.join();
        }
        report("inversion take(timeout)", v, ARRAY_SIZE(v));
    }
};

static BenchInversion inversion;

/*
  a 50ms wait on a binary semaphore while the wall clock is set back by 2s, as
  a GPS or a time service does it
 */
class BenchClockStep {
public:
    HAL_BinarySemaphore sem;
    uint32_t v[1];
    void waiter()
    {
        const uint64_t t0 = now_us();
        IGNORE_RETURN(sem.wait(50000));
        v[0] = now_us() - t0;
    }
    static void step(int sec)
    {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += sec;
        clock_settime(CLOCK_REALTIME, &ts);
    }
    void run()
    {
        Worker w;
        w.start(FUNCTOR_BIND_MEMBER(&BenchClockStep::waiter, void), 12, -1);
        usleep(10000);
        step(-2);
        w.join();
        step(2);
        report("50ms wait, clock step", v, 1);
    }
};

static BenchClockStep clock_step;

/*
  first use of a deep stack in the main thread
 */
static void __attribute__((noinline)) bench_stack()
{
    struct rusage before, after;
    const uint32_t size = 200000;
    getrusage(RUSAGE_SELF, &before);
    const uint64_t t0 = now_us();
    volatile uint8_t *stack = (volatile uint8_t *)alloca(size);
    for (int32_t i=size-1; i>=0; i-=1024) {
        stack[i] = 0;
    }
    uint32_t dt = now_us() - t0;
    getrusage(RUSAGE_SELF, &after);
    report("first use of 200kB stack", &dt, 1);
    printf("%-24s minor=%ld major=%ld\n", "page faults",
           after.ru_minflt - before.ru_minflt, after.ru_majflt - before.ru_majflt);
}

#if HAL_NUM_CAN_IFACES
/*
  a CAN reader as in CANSensor::loop(). A second interface object on the same
  bus sends 200 frames per second with the time of transmission
 */
class BenchCAN {
public:
    HAL_CANIface tx{0};
    HAL_CANIface rx{0};
    HAL_BinarySemaphore rx_event;
    uint32_t v[2000];
    uint32_t n;
    std::atomic<bool> done;
    void sender()
    {
        for (uint32_t i=0; i<ARRAY_SIZE(v); i++) {
            usleep(5000);
            const uint64_t t = now_us();
            AP_HAL::CANFrame f(0x123 | AP_HAL::CANFrame::FlagEFF, (const uint8_t *)&t, 8);
            tx.send(f, AP_HAL::micros64() + 10000, 0);
        }
        usleep(100000);
        done = true;
    }
    void receiver()
    {
        while (!done) {
            bool read_select = true, write_select = false;
            rx.select(read_select, write_select, nullptr, AP_HAL::micros64() + 20000);
            if (!read_select) {
                continue;
            }
            AP_HAL::CANFrame f;
            uint64_t t_rx;
            AP_HAL::CANIface::CanIOFlags flags {};
            if (rx.receive(f, t_rx, flags) == 1 && f.dlc == 8 && n < ARRAY_SIZE(v)) {
                uint64_t t;
                memcpy(&t, f.data, 8);
                v[n++] = now_us() - t;
            }
        }
    }
    void run()
    {
        if (!tx.init(1000000) || !rx.init(1000000)) {
            printf("%-24s no CAN interface\n", "CAN receive latency");
            return;
        }
        rx.set_event_handle(&rx_event);
        Worker a, b;
        b.start(FUNCTOR_BIND_MEMBER(&BenchCAN::receiver, void), 15, -1);
        a.start(FUNCTOR_BIND_MEMBER(&BenchCAN::sender, void), 14, -1);
        a.join();
        b.join();
        printf("%-24s sent=%u received=%u\n", "CAN frames", unsigned(ARRAY_SIZE(v)), unsigned(n));
        report("CAN receive latency", v, n);
    }
};
#endif

void setup()
{
}

void loop()
{
    const bool root = geteuid() == 0;
    printf("RTBench: %s\n", root ? "real-time threads" : "no root, threads are not real-time");

    bench_stack();

    periodic.set_rate(1000);
    periodic.start("bench", SCHED_FIFO, 15);
    while (periodic.count < BenchPeriodic::N) {
        usleep(10000);
    }
    periodic.stop();
    periodic.join();
    periodic.result();

    lock.run();
    if (root) {
        inversion.run();
        clock_step.run();
    }
#if HAL_NUM_CAN_IFACES
    static BenchCAN can;
    can.run();
#endif
    fflush(stdout);
    _exit(0);
}

AP_HAL_MAIN();
