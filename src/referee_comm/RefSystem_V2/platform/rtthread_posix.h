/**
 * @file rtthread_posix.h
 * @brief RT-Thread API POSIX compatibility layer — declarations
 *
 * This header replaces <rtthread.h> on Linux. Include paths: -Iplatform
 * ensures the compiler finds this before any real RT-Thread headers.
 */
#ifndef __RTTHREAD_POSIX_H__
#define __RTTHREAD_POSIX_H__

#ifdef __linux__

#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <semaphore.h>

/* ======================== Type definitions ======================== */
/* Use #ifndef guards for types that may already be #defined as macros
   by other headers (e.g. drv_RefReceive.h, drv_send_UI.h).            */

typedef long        rt_err_t;
typedef uint32_t    rt_tick_t;
typedef uint32_t    rt_size_t;
typedef pthread_t   rt_thread_t;
/* rt_sem_t: defined after struct rt_semaphore below */
typedef pthread_mutex_t *rt_mutex_t;

typedef int32_t     rt_int32_t;

/* rt_device_t: must be a #define (not typedef) because library headers
   also #define it. Using #ifndef avoids redefinition warnings. */
#ifndef rt_device_t
#define rt_device_t void*
#endif

/* rt_uint8_t/16/32: may already be #defined by drv_send_UI.h (Win32 block) */
#ifndef rt_uint8_t
typedef unsigned char   rt_uint8_t;
#endif
#ifndef rt_uint16_t
typedef unsigned short  rt_uint16_t;
#endif
#ifndef rt_uint32_t
typedef unsigned int    rt_uint32_t;
#endif

/* ======================== Constants ======================== */

#define RT_EOK              0
#define RT_ERROR           -1
#define RT_EFULL           -2
#define RT_NULL             NULL
#define RT_TRUE             1

#define RT_WAITING_FOREVER  (-1)

#define RT_IPC_FLAG_FIFO    0x00
#define RT_IPC_FLAG_PRIO    0x01

#define RT_TIMER_FLAG_ONE_SHOT      0x00
#define RT_TIMER_FLAG_PERIODIC      0x01
#define RT_TIMER_FLAG_SOFT_TIMER    0x02

#define TICK_PER_SECOND     1000

/* Thread defaults (ignored on Linux, kept for compilation) */
#ifndef REF_THREAD_STACK_DJI
#define REF_THREAD_STACK_DJI    2048
#endif
#ifndef REF_THREAD_PRIO_DJI
#define REF_THREAD_PRIO_DJI     7
#endif
#ifndef REF_THREAD_TICK_DJI
#define REF_THREAD_TICK_DJI     10
#endif

/* Board serial name — used by drv_RefSend.c; rt_device_find() on Linux
   uses the name configured via Ref_System_SetSerial() regardless. */
#ifndef BSP_REF_USART_NAME
#define BSP_REF_USART_NAME      "posix_serial"
#endif

/* Struct packing — guarded to avoid redefinition from drv_RefReceive.h */
#ifndef __packed
#define __packed __attribute__((packed))
#endif

/* ======================== Struct definitions ======================== */

/* Timer control block */
struct rt_timer {
    const char     *name;
    void          (*callback)(void *parameter);
    void           *parameter;
    uint32_t        period_ms;
    uint8_t         is_periodic;
    volatile uint8_t running;
    pthread_t       thread;
};

/* Semaphore control block (static allocation wrapper) */
struct rt_semaphore {
    sem_t sem;
};
typedef struct rt_semaphore *rt_sem_t;

/* Mutex control block (static allocation wrapper) */
struct rt_mutex {
    pthread_mutex_t mutex;
};

/* ======================== Device layer ======================== */

typedef rt_err_t (*rt_tx_complete_cb)(rt_device_t dev, void *buffer);
typedef rt_err_t (*rt_rx_indicate_cb)(rt_device_t dev, rt_size_t size);

/**
 * @brief Configure serial port before calling RefSystem_Init()
 *        Must be called BEFORE any rt_device_find() / RefSystem_Init().
 * @param dev_name  e.g. "/dev/ttyUSB0"
 * @param baud_rate e.g. 115200
 */
void Ref_System_SetSerial(const char *dev_name, int baud_rate);

/* ======================== API declarations ======================== */

/* Tick */
rt_tick_t rt_tick_get(void);

/* Thread */
rt_thread_t rt_thread_create(const char *name,
                             void (*entry)(void *parameter),
                             void       *parameter,
                             rt_size_t   stack_size,
                             rt_uint8_t  priority,
                             rt_uint32_t tick);
rt_err_t    rt_thread_startup(rt_thread_t thread);
rt_err_t    rt_thread_delay(rt_tick_t tick);
rt_err_t    rt_thread_mdelay(rt_uint32_t ms);

/* Semaphore — dynamic (rt_sem_create) */
rt_sem_t    rt_sem_create(const char *name, rt_uint32_t init, rt_uint8_t flag);
/* Semaphore — static (rt_sem_init on struct rt_semaphore) */
rt_err_t    rt_sem_init(struct rt_semaphore *sem, const char *name,
                        rt_uint32_t init, rt_uint8_t flag);
rt_err_t    rt_sem_take(rt_sem_t sem, rt_int32_t timeout);
rt_err_t    rt_sem_release(rt_sem_t sem);

/* Mutex */
rt_mutex_t  rt_mutex_create(const char *name, rt_uint8_t flag);
rt_err_t    rt_mutex_take(rt_mutex_t mutex, rt_int32_t timeout);
rt_err_t    rt_mutex_release(rt_mutex_t mutex);

/* Timer */
rt_err_t    rt_timer_init(struct rt_timer *timer, const char *name,
                          void (*callback)(void *parameter),
                          void *parameter,
                          rt_tick_t time, rt_uint8_t flag);
rt_err_t    rt_timer_start(struct rt_timer *timer);

/* Device */
rt_device_t rt_device_find(const char *name);
rt_size_t   rt_device_write(rt_device_t dev, rt_uint32_t pos,
                            const void *buffer, rt_size_t size);
rt_err_t    rt_device_set_tx_complete(rt_device_t dev,
                                      rt_err_t (*tx_done)(rt_device_t, void *));
rt_err_t    rt_device_set_rx_indicate(rt_device_t dev,
                                      rt_err_t (*rx_ind)(rt_device_t, rt_size_t));

/* Receive init (Linux version — opens serial + starts RX thread) */
rt_err_t Ref_Data_Receive_Init(void);

#endif /* __linux__ */
#endif /* __RTTHREAD_POSIX_H__ */
