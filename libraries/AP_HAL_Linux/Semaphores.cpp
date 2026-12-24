#include <AP_HAL/AP_HAL.h>

#include "Semaphores.h"

#include <errno.h>
#include <linux/futex.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

extern const AP_HAL::HAL& hal;

using namespace Linux;

// time on CLOCK_MONOTONIC after a delay. This clock does not jump when the
// wall clock is set
static struct timespec monotonic_deadline(uint64_t delay_us)
{
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += delay_us / 1000000U;
    ts.tv_nsec += (delay_us % 1000000U) * 1000U;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    return ts;
}

// construct a semaphore
Semaphore::Semaphore()
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&_lock, &attr);
}

bool Semaphore::give()
{
    return pthread_mutex_unlock(&_lock) == 0;
}

bool Semaphore::take(uint32_t timeout_ms)
{
    if (timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER) {
        return pthread_mutex_lock(&_lock) == 0;
    }
    if (take_nonblocking()) {
        return true;
    }
#if defined(__GLIBC__) && __GLIBC_PREREQ(2, 30)
    // wait in the kernel, so that the thread that holds the lock inherits our
    // priority. Older kernels can not do this with a monotonic clock for a
    // mutex with priority inheritance and give EINVAL
    const struct timespec ts = monotonic_deadline(timeout_ms * 1000ULL);
    const int ret = pthread_mutex_clocklock(&_lock, CLOCK_MONOTONIC, &ts);
    if (ret != EINVAL) {
        return ret == 0;
    }
#endif
    uint64_t start = AP_HAL::micros64();
    do {
        hal.scheduler->delay_microseconds(200);
        if (take_nonblocking()) {
            return true;
        }
    } while ((AP_HAL::micros64() - start) < timeout_ms*1000);
    return false;
}

bool Semaphore::take_nonblocking()
{
    return pthread_mutex_trylock(&_lock) == 0;
}

/*
  binary semaphore on a futex. There is no lock, so a thread with a low
  priority that is preempted in signal() can not block a real-time thread
 */

static_assert(sizeof(std::atomic<uint32_t>) == sizeof(uint32_t), "futex needs a plain 32 bit word");
static_assert(ATOMIC_INT_LOCK_FREE == 2, "futex needs an atomic without a lock");

BinarySemaphore::BinarySemaphore(bool initial_state) :
    AP_HAL::BinarySemaphore(initial_state),
    pending(initial_state)
{
}

bool BinarySemaphore::wait_until(const struct timespec *deadline)
{
    while (pending.exchange(0) == 0) {
        // the kernel only sleeps if pending is still zero. The timeout of
        // FUTEX_WAIT_BITSET is an absolute time on CLOCK_MONOTONIC
        if (syscall(SYS_futex, &pending, FUTEX_WAIT_BITSET_PRIVATE, 0,
                    deadline, nullptr, FUTEX_BITSET_MATCH_ANY) != 0 &&
            errno != EAGAIN && errno != EINTR) {
            // timeout. Take a signal that came at the last moment
            return pending.exchange(0) != 0;
        }
    }
    return true;
}

bool BinarySemaphore::wait(uint32_t timeout_us)
{
    if (pending.exchange(0) != 0) {
        return true;
    }
    const struct timespec ts = monotonic_deadline(timeout_us);
    return wait_until(&ts);
}

bool BinarySemaphore::wait_blocking(void)
{
    return wait_until(nullptr);
}

void BinarySemaphore::signal(void)
{
    if (pending.exchange(1) == 0) {
        syscall(SYS_futex, &pending, FUTEX_WAKE_PRIVATE, 1, nullptr, nullptr, 0);
    }
}
