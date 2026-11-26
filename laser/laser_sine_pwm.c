/*
 * Soft-PWM laser on Dragon Q6A GPIO_106（原板载风扇脚，现接激光灯）。
 * 亮度 0..100 按正弦变化，默认周期 3 s。
 *
 * Usage: sudo ./laser_sine_pwm [chip] [line] [period_s] [pwm_hz]
 * Default: gpiochip4 line 106, 3 s, 200 Hz
 *
 * 运行前需释放内核 gpio-fan（见 start.sh）。
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static volatile int running = 1;

static void on_signal(int sig) {
    (void)sig;
    running = 0;
}

static double monotonic_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

static void sleep_s(double s) {
    if (s <= 0)
        return;
    struct timespec ts;
    ts.tv_sec = (time_t)s;
    ts.tv_nsec = (long)((s - (double)ts.tv_sec) * 1e9);
    nanosleep(&ts, NULL);
}

int main(int argc, char **argv) {
    const char *chip_path = "/dev/gpiochip4";
    unsigned line = 106;
    double period_s = 3.0;
    double pwm_hz = 200.0;

    if (argc >= 2)
        chip_path = argv[1];
    if (argc >= 3)
        line = (unsigned)atoi(argv[2]);
    if (argc >= 4)
        period_s = atof(argv[3]);
    if (argc >= 5)
        pwm_hz = atof(argv[4]);
    if (period_s <= 0.1)
        period_s = 3.0;
    if (pwm_hz < 20.0)
        pwm_hz = 20.0;

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    int chip = open(chip_path, O_RDONLY);
    if (chip < 0) {
        perror("open gpiochip");
        return 1;
    }

    struct gpiohandle_request req;
    memset(&req, 0, sizeof(req));
    req.lineoffsets[0] = line;
    req.flags = GPIOHANDLE_REQUEST_OUTPUT;
    req.default_values[0] = 0;
    req.lines = 1;
    strncpy(req.consumer_label, "laser-sine", sizeof(req.consumer_label) - 1);

    if (ioctl(chip, GPIO_GET_LINEHANDLE_IOCTL, &req) < 0) {
        perror("GPIO_GET_LINEHANDLE_IOCTL");
        close(chip);
        return 1;
    }
    close(chip);

    const double pwm_period = 1.0 / pwm_hz;
    const double two_pi = 8.0 * atan(1.0);
    double t0 = monotonic_s();
    fprintf(stderr,
            "laser soft-PWM: %s line %u, sine 0..100, period=%.2fs, pwm=%.0fHz\n",
            chip_path, line, period_s, pwm_hz);

    while (running) {
        double t = monotonic_s() - t0;
        /* brightness 0..100: 50*(1+sin(2π t / T)) */
        double level = 50.0 * (1.0 + sin(two_pi * t / period_s));
        if (level < 0)
            level = 0;
        if (level > 100)
            level = 100;
        double duty = level / 100.0;

        double high = duty * pwm_period;
        double low = pwm_period - high;

        struct gpiohandle_data data;
        memset(&data, 0, sizeof(data));
        if (high > 0) {
            data.values[0] = 1;
            if (ioctl(req.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0) {
                perror("set high");
                break;
            }
            sleep_s(high);
        }
        if (!running)
            break;
        if (low > 0) {
            data.values[0] = 0;
            if (ioctl(req.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0) {
                perror("set low");
                break;
            }
            sleep_s(low);
        }
    }

    struct gpiohandle_data off;
    memset(&off, 0, sizeof(off));
    ioctl(req.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &off);
    close(req.fd);
    fprintf(stderr, "laser stopped\n");
    return 0;
}
