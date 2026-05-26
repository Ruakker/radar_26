/**
 * @file rtthread_posix.c
 * @brief RT-Thread API POSIX compatibility layer — implementations
 *
 * Provides POSIX-based implementations of all RT-Thread APIs used by RefSystem_V2:
 *   - Thread  → pthread
 *   - Semaphore → POSIX sem
 *   - Mutex → pthread_mutex (recursive)
 *   - Timer → dedicated thread per timer
 *   - Serial device → POSIX termios + reader thread
 */

#ifdef __linux__

#include "rtthread_posix.h"
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <unistd.h>
#include <stdio.h>
#include <signal.h>

/* Forward declarations for referee logger (defined in referee_logger.cpp) */
extern void ref_log_serial_rx(const uint8_t *data, size_t len);
extern void ref_log_serial_tx(const uint8_t *data, size_t len);

/* ======================== Tick ======================== */

rt_tick_t rt_tick_get(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (rt_tick_t)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u);
}

/* ======================== Thread ======================== */

static void *thread_entry_wrapper(void *arg)
{
    /* Pack the RT-Thread entry function and parameter */
    struct { void (*entry)(void *); void *param; } *ctx = arg;
    void (*entry)(void *) = ctx->entry;
    void *param = ctx->param;
    free(ctx);
    entry(param);
    return NULL;
}

rt_thread_t rt_thread_create(const char *name,
                             void (*entry)(void *parameter),
                             void       *parameter,
                             rt_size_t   stack_size,
                             rt_uint8_t  priority,
                             rt_uint32_t tick)
{
    (void)name; (void)stack_size; (void)priority; (void)tick;

    struct { void (*entry)(void *); void *param; } *ctx = malloc(sizeof(*ctx));
    if (!ctx) return 0;
    ctx->entry = entry;
    ctx->param = parameter;

    pthread_t tid;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&tid, &attr, thread_entry_wrapper, ctx) != 0) {
        free(ctx);
        pthread_attr_destroy(&attr);
        return 0;
    }
    pthread_attr_destroy(&attr);
    return tid;
}

rt_err_t rt_thread_startup(rt_thread_t thread)
{
    (void)thread;
    return RT_EOK; /* Already started by pthread_create */
}

rt_err_t rt_thread_delay(rt_tick_t tick)
{
    usleep((useconds_t)tick * 1000);
    return RT_EOK;
}

rt_err_t rt_thread_mdelay(rt_uint32_t ms)
{
    usleep((useconds_t)ms * 1000);
    return RT_EOK;
}

/* ======================== Semaphore (dynamic) ======================== */

rt_sem_t rt_sem_create(const char *name, rt_uint32_t init, rt_uint8_t flag)
{
    (void)name; (void)flag;
    struct rt_semaphore *s = malloc(sizeof(struct rt_semaphore));
    if (!s) return NULL;
    if (sem_init(&s->sem, 0, init) != 0) { free(s); return NULL; }
    return s;
}

/* ======================== Semaphore (static) ======================== */

rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name,
                     rt_uint32_t init, rt_uint8_t flag)
{
    (void)name; (void)flag;
    if (sem_init(&sem->sem, 0, init) != 0) return RT_ERROR;
    return RT_EOK;
}

rt_err_t rt_sem_take(rt_sem_t sem, rt_int32_t timeout)
{
    sem_t *s = &sem->sem;
    if (timeout == RT_WAITING_FOREVER) {
        while (sem_wait(s) == -1 && errno == EINTR) continue;
        return RT_EOK;
    }
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec  += timeout / 1000;
    ts.tv_nsec += (timeout % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    while (sem_timedwait(s, &ts) == -1) {
        if (errno == EINTR) continue;
        return RT_ERROR;
    }
    return RT_EOK;
}

rt_err_t rt_sem_release(rt_sem_t sem)
{
    if (sem_post(&sem->sem) != 0) return RT_ERROR;
    return RT_EOK;
}

/* ======================== Mutex ======================== */

rt_mutex_t rt_mutex_create(const char *name, rt_uint8_t flag)
{
    (void)name; (void)flag;
    pthread_mutex_t *m = malloc(sizeof(pthread_mutex_t));
    if (!m) return NULL;
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(m, &attr);
    pthread_mutexattr_destroy(&attr);
    return m;
}

rt_err_t rt_mutex_take(rt_mutex_t mutex, rt_int32_t timeout)
{
    (void)timeout;
    if (pthread_mutex_lock(mutex) != 0) return RT_ERROR;
    return RT_EOK;
}

rt_err_t rt_mutex_release(rt_mutex_t mutex)
{
    if (pthread_mutex_unlock(mutex) != 0) return RT_ERROR;
    return RT_EOK;
}

/* ======================== Timer ======================== */

static void *timer_thread_entry(void *arg)
{
    struct rt_timer *timer = (struct rt_timer *)arg;

    while (timer->running) {
        usleep((useconds_t)timer->period_ms * 1000);
        if (!timer->running) break;
        timer->callback(timer->parameter);
        if (!timer->is_periodic) break;
    }
    return NULL;
}

rt_err_t rt_timer_init(struct rt_timer *timer, const char *name,
                       void (*callback)(void *parameter),
                       void *parameter,
                       rt_tick_t time, rt_uint8_t flag)
{
    timer->name       = name;
    timer->callback   = callback;
    timer->parameter  = parameter;
    timer->period_ms  = (uint32_t)time;
    timer->is_periodic = (flag & RT_TIMER_FLAG_PERIODIC) ? 1 : 0;
    timer->running    = 0;
    timer->thread     = 0;
    return RT_EOK;
}

rt_err_t rt_timer_start(struct rt_timer *timer)
{
    timer->running = 1;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&timer->thread, &attr, timer_thread_entry, timer) != 0) {
        timer->running = 0;
        pthread_attr_destroy(&attr);
        return RT_ERROR;
    }
    pthread_attr_destroy(&attr);
    return RT_EOK;
}

/* ======================== Serial Device ======================== */

typedef struct {
    int                 fd;
    char                dev_name[128];
    int                 baud_rate;
    rt_tx_complete_cb   tx_complete;
    rt_rx_indicate_cb   rx_indicate;
    pthread_t           rx_thread;
    volatile int        rx_running;
} serial_dev_t;

static serial_dev_t g_serial = { .fd = -1 };
static pthread_mutex_t g_write_lock = PTHREAD_MUTEX_INITIALIZER;

/* User config — set before RefSystem_Init() */
static char g_dev_name[128] = "/dev/ttyUSB0";
static int  g_baud_rate     = 115200;

void Ref_System_SetSerial(const char *dev_name, int baud_rate)
{
    if (dev_name) {
        strncpy(g_dev_name, dev_name, sizeof(g_dev_name) - 1);
        g_dev_name[sizeof(g_dev_name) - 1] = '\0';
    }
    g_baud_rate = baud_rate;
}

static speed_t baud_to_speed(int baud)
{
    switch (baud) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:     return B115200;
    }
}

/* RX reader thread — reads serial data and feeds to protocol parser */
static void *serial_rx_thread(void *arg)
{
    serial_dev_t *dev = (serial_dev_t *)arg;
    uint8_t buf[1024];

    while (dev->rx_running) {
        ssize_t n = read(dev->fd, buf, sizeof(buf));
        if (n > 0) {
            ref_log_serial_rx(buf, (size_t)n);
            /* Feed to DJI protocol parser */
            extern void DJI_ProtocolParse(uint8_t *SrcData, uint16_t srcSize);
            DJI_ProtocolParse(buf, (uint16_t)n);
            /* Also call rx_indicate callback if registered */
            if (dev->rx_indicate) {
                dev->rx_indicate((rt_device_t)dev, (rt_size_t)n);
            }
        } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
            break; /* Fatal error */
        }
    }
    return NULL;
}

rt_device_t rt_device_find(const char *name)
{
    (void)name; /* On Linux, always use the device configured via Ref_System_SetSerial() */
    const char *dev = g_dev_name;

    /* If already open with same name, return existing handle */
    if (g_serial.fd >= 0 && strcmp(g_serial.dev_name, dev) == 0)
        return (rt_device_t)&g_serial;

    /* Close previous if different */
    if (g_serial.fd >= 0) {
        g_serial.rx_running = 0;
        close(g_serial.fd);
        g_serial.fd = -1;
    }

    strncpy(g_serial.dev_name, dev, sizeof(g_serial.dev_name) - 1);
    g_serial.dev_name[sizeof(g_serial.dev_name) - 1] = '\0';

    /* Open serial port */
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "[rtthread_posix] Failed to open %s: %s\n", dev, strerror(errno));
        return NULL;
    }

    /* Configure serial port */
    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd, &tty) != 0) {
        fprintf(stderr, "[rtthread_posix] tcgetattr failed: %s\n", strerror(errno));
        close(fd);
        return NULL;
    }

    cfsetospeed(&tty, baud_to_speed(g_baud_rate));
    cfsetispeed(&tty, baud_to_speed(g_baud_rate));

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; /* 8 data bits */
    tty.c_cflag &= ~PARENB;                      /* No parity */
    tty.c_cflag &= ~CSTOPB;                      /* 1 stop bit */
    tty.c_cflag |= CLOCAL | CREAD;               /* Enable receiver */

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);      /* No flow control */
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP |
                      INLCR | IGNCR | ICRNL);     /* Raw input */

    tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN); /* Raw mode */
    tty.c_oflag &= ~OPOST;                        /* Raw output */

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        fprintf(stderr, "[rtthread_posix] tcsetattr failed: %s\n", strerror(errno));
        close(fd);
        return NULL;
    }

    /* Flush */
    tcflush(fd, TCIOFLUSH);

    g_serial.fd           = fd;
    g_serial.baud_rate    = g_baud_rate;
    g_serial.tx_complete  = NULL;
    g_serial.rx_indicate  = NULL;
    g_serial.rx_running   = 0;

    /* Start RX reader thread */
    g_serial.rx_running = 1;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&g_serial.rx_thread, &attr, serial_rx_thread, &g_serial) != 0) {
        fprintf(stderr, "[rtthread_posix] Failed to create RX thread\n");
        g_serial.rx_running = 0;
    }
    pthread_attr_destroy(&attr);

    return (rt_device_t)&g_serial;
}

rt_size_t rt_device_write(rt_device_t dev, rt_uint32_t pos,
                          const void *buffer, rt_size_t size)
{
    (void)pos;
    serial_dev_t *sdev = (serial_dev_t *)dev;
    if (!sdev || sdev->fd < 0) return 0;

    pthread_mutex_lock(&g_write_lock);

    ref_log_serial_tx((const uint8_t *)buffer, size);

    const uint8_t *buf = (const uint8_t *)buffer;
    size_t remaining = size;

    while (remaining > 0) {
        ssize_t n = write(sdev->fd, buf, remaining);
        if (n > 0) {
            buf       += n;
            remaining -= n;
        } else if (n == 0) {
            /* tty 写缓冲区满（非阻塞fd），短暂等待后重试一次 */
            usleep(1000);
            n = write(sdev->fd, buf, remaining);
            if (n > 0) {
                buf       += n;
                remaining -= n;
            } else {
                break;
            }
        } else { /* n < 0 */
            if (errno == EINTR)  continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                usleep(1000);
                continue;
            }
            break; /* 真实错误 */
        }
    }

    rt_size_t written = (rt_size_t)(size - remaining);

    pthread_mutex_unlock(&g_write_lock);

    /* 始终触发回调，保证 RefSendTimer 重启 → send_sem 释放，防止死锁 */
    if (sdev->tx_complete) {
        sdev->tx_complete(dev, (void *)buffer);
    }

    return written;
}

rt_err_t rt_device_set_tx_complete(rt_device_t dev,
                                   rt_err_t (*tx_done)(rt_device_t, void *))
{
    serial_dev_t *sdev = (serial_dev_t *)dev;
    if (sdev) sdev->tx_complete = tx_done;
    return RT_EOK;
}

rt_err_t rt_device_set_rx_indicate(rt_device_t dev,
                                   rt_err_t (*rx_ind)(rt_device_t, rt_size_t))
{
    serial_dev_t *sdev = (serial_dev_t *)dev;
    if (sdev) sdev->rx_indicate = rx_ind;
    return RT_EOK;
}

/* ======================== Ref_Data_Receive_Init (Linux) ======================== */

rt_err_t Ref_Data_Receive_Init(void)
{
    /* On Linux: open serial port via rt_device_find, which also starts RX thread */
    rt_device_t dev = rt_device_find(g_dev_name);
    if (!dev) return RT_ERROR;

    /* Set the RX indicate callback (same as ARM: DJI_Callback) */
    /* Note: DJI_ProtocolParse is already called inside the RX thread */
    return RT_EOK;
}

#endif /* __linux__ */
