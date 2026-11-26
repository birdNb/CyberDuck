/*
 * WS2812 单总线：直接位bang TLMM。
 * 40 针 PIN_22 = GPIO_57。
 * 本机没有 /dev/mem 时，改映射 /dev/ws2812_tlmm（同一块 TLMM）。
 *
 * 位流只发一整帧。重复发送或半帧复位都会让灯珠逐帧变色，看起来就像闪烁。
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#define TLMM_PHYS 0x0f100000ULL
#define TLMM_MAP_SIZE 0x100000
#define GPIO_STRIDE 0x1000
#define GPIO_CTL 0x0
#define GPIO_IO 0x4
#define OUT_BIT 1
#define OE_BIT 9
#define MUX_BIT 2
#define DRV_BIT 6
#define EGPIO_BIT 12

/* 引脚上要看到的脉宽。0 码约 320ns，1 码约 900ns，中间留出判决间隙。 */
#define T0H_NS 320
#define T0L_NS 900
#define T1H_NS 900
#define T1L_NS 350
#define RESET_NS 300000

static char errbuf[256];
static int chip_fd = -1;
static int line_fd = -1;
static int mem_fd = -1;
static int nleds;
static int took_uart;
static void *tlmm;
static volatile uint32_t *io_reg;
static volatile uint32_t *ctl_reg;
static uint64_t cntfrq;
static uint64_t t0h, t0l, t1h, t1l, treset;
static uint64_t edge_cost;
static int rt_ready;

const char *ws2812_error(void) { return errbuf; }

static void set_err(const char *msg) {
    snprintf(errbuf, sizeof(errbuf), "%s: %s", msg, strerror(errno));
}

static inline uint64_t ticks(void) {
    uint64_t t;
    asm volatile("mrs %0, cntvct_el0" : "=r"(t));
    return t;
}

static inline uint64_t ns_to_ticks(uint64_t ns) {
    return (ns * cntfrq) / 1000000000ULL;
}

static inline void wait_until(uint64_t deadline) {
    while ((int64_t)(deadline - ticks()) > 0)
        ;
}

static inline void gpio_hi(void) {
    *io_reg = (1u << OUT_BIT);
}

static inline void gpio_lo(void) {
    *io_reg = 0;
}

static uint64_t measure_edge(void);

static int unbind_debug_uart(void) {
    int fd = open("/sys/bus/platform/drivers/qcom_geni_serial/unbind", O_WRONLY);
    if (fd < 0)
        return -1;
    ssize_t n = write(fd, "994000.serial", 13);
    close(fd);
    return n == 13 ? 0 : -1;
}

static int request_gpio_line(int chip, int line) {
    char path[64];
    snprintf(path, sizeof(path), "/dev/gpiochip%d", chip);
    chip_fd = open(path, O_RDONLY);
    if (chip_fd < 0) {
        set_err("open gpiochip");
        return -1;
    }

    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof(req));
    req.offsets[0] = (uint32_t)line;
    req.num_lines = 1;
    req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED;
    strncpy(req.consumer, "ws2812", sizeof(req.consumer) - 1);

    if (ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
        set_err("request GPIO line");
        close(chip_fd);
        chip_fd = -1;
        return -1;
    }
    line_fd = req.fd;
    return 0;
}

static int map_tlmm(int line) {
    off_t map_off = (off_t)TLMM_PHYS;

    mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (mem_fd < 0) {
        mem_fd = open("/dev/ws2812_tlmm", O_RDWR | O_SYNC);
        map_off = 0;
    }
    if (mem_fd < 0) {
        set_err("open TLMM map (需要 root，并加载 ws2812_tlmm)");
        return -1;
    }
    tlmm = mmap(NULL, TLMM_MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd,
                map_off);
    if (tlmm == MAP_FAILED) {
        set_err("mmap TLMM");
        tlmm = NULL;
        return -1;
    }
    uintptr_t base = (uintptr_t)tlmm + (uintptr_t)line * GPIO_STRIDE;
    ctl_reg = (volatile uint32_t *)(base + GPIO_CTL);
    io_reg = (volatile uint32_t *)(base + GPIO_IO);

    uint32_t ctl = *ctl_reg;
    ctl &= ~(0x7u << MUX_BIT);
    ctl &= ~(1u << EGPIO_BIT);
    ctl |= (1u << OE_BIT);
    ctl &= ~0x3u;
    ctl = (ctl & ~(0x7u << DRV_BIT)) | (7u << DRV_BIT);
    *ctl_reg = ctl;
    asm volatile("dsb sy" ::: "memory");
    gpio_lo();
    return 0;
}

static void setup_realtime(void) {
    (void)mlockall(MCL_CURRENT | MCL_FUTURE);
    struct sched_param sp = {.sched_priority = 90};
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0)
        rt_ready = 1;
    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    if (ncpu > 2) {
        cpu_set_t set;
        CPU_ZERO(&set);
        /* 倒数第二个核中断最少，位流不容易被 IRQ 拉长。 */
        CPU_SET((int)ncpu - 2, &set);
        (void)sched_setaffinity(0, sizeof(set), &set);
    }
}

int ws2812_open(int chip, int line, int led_count) {
    errbuf[0] = 0;
    if (led_count < 1 || led_count > 1024) {
        snprintf(errbuf, sizeof(errbuf), "invalid led count");
        return -1;
    }
    nleds = led_count;
    took_uart = 0;
    rt_ready = 0;

    asm volatile("mrs %0, cntfrq_el0" : "=r"(cntfrq));
    if (cntfrq == 0)
        cntfrq = 19200000;
    t0h = ns_to_ticks(T0H_NS);
    t0l = ns_to_ticks(T0L_NS);
    t1h = ns_to_ticks(T1H_NS);
    t1l = ns_to_ticks(T1L_NS);
    if (t0h < 2)
        t0h = 2;
    if (t1h < t0h + 6)
        t1h = t0h + 6;
    treset = ns_to_ticks(RESET_NS);

    if (request_gpio_line(chip, line) != 0) {
        if (line == 22 && unbind_debug_uart() == 0) {
            took_uart = 1;
            usleep(50000);
            if (request_gpio_line(chip, line) != 0)
                return -1;
        } else {
            return -1;
        }
    }

    if (map_tlmm(line) != 0)
        return -1;

    setup_realtime();
    edge_cost = measure_edge();
    return 0;
}

/* 立刻拉高再拉低时，两次读计数器的间隔。真正的高电平要扣掉这段开销。 */
static uint64_t measure_edge(void) {
    uint64_t best = ~0ull;
    for (int i = 0; i < 32; i++) {
        gpio_hi();
        uint64_t a = ticks();
        gpio_lo();
        uint64_t b = ticks();
        if (b > a && (b - a) < best)
            best = b - a;
        wait_until(ticks() + ns_to_ticks(2000));
    }
    if (best == ~0ull || best < 1)
        best = 1;
    if (best > ns_to_ticks(200))
        best = ns_to_ticks(200);
    return best;
}

static void send_bit(int one) {
    uint64_t high = one ? t1h : t0h;
    uint64_t low = one ? t1l : t0l;
    uint64_t wh = high > edge_cost ? high - edge_cost : 0;
    uint64_t wl = low > edge_cost ? low - edge_cost : 0;
    uint64_t t0;

    gpio_hi();
    t0 = ticks();
    if (wh)
        wait_until(t0 + wh);
    gpio_lo();
    t0 = ticks();
    if (wl)
        wait_until(t0 + wl);
}

static void show_once(const uint8_t *grb) {
    const int nbytes = nleds * 3;

    gpio_lo();
    wait_until(ticks() + treset);

    for (int i = 0; i < nbytes; i++) {
        uint8_t byte = grb[i];
        send_bit((byte >> 7) & 1);
        send_bit((byte >> 6) & 1);
        send_bit((byte >> 5) & 1);
        send_bit((byte >> 4) & 1);
        send_bit((byte >> 3) & 1);
        send_bit((byte >> 2) & 1);
        send_bit((byte >> 1) & 1);
        send_bit(byte & 1);
    }
    gpio_lo();
}

void ws2812_show(const uint8_t *grb) {
    sigset_t block, old;
    int masked = 0;

    if (!io_reg || !grb)
        return;

    /* 位流期间挡住信号。中途不要掐断重来，半帧复位会被灯珠锁成杂色。 */
    sigfillset(&block);
    if (pthread_sigmask(SIG_BLOCK, &block, &old) == 0)
        masked = 1;

    show_once(grb);

    if (masked)
        pthread_sigmask(SIG_SETMASK, &old, NULL);
}

void ws2812_hold_low(void) {
    if (io_reg)
        gpio_lo();
}

void ws2812_close(void) {
    if (io_reg)
        gpio_lo();
    if (tlmm && tlmm != MAP_FAILED) {
        munmap(tlmm, TLMM_MAP_SIZE);
        tlmm = NULL;
    }
    if (mem_fd >= 0) {
        close(mem_fd);
        mem_fd = -1;
    }
    if (line_fd >= 0) {
        close(line_fd);
        line_fd = -1;
    }
    if (chip_fd >= 0) {
        close(chip_fd);
        chip_fd = -1;
    }
    io_reg = NULL;
    ctl_reg = NULL;
}
