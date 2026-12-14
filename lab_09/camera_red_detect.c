/*
 * camera_red_detect.c  --  CPE 4700 Lab 09
 *
 * Jetson Orin Nano + IMX219
 *
 * Features:
 *   - Live color video
 *   - Red / green command-card detection (percent of matching pixels)
 *   - Command parser: GREEN -> FORWARD, RED -> STOP,
 *                     no card -> keep state, both colors -> ignored (INVALID)
 *   - Encoder counts and speed from encoder.c
 *   - CSV log every 20 ms (opens directly in Excel / MATLAB)
 *   - Ctrl+C stops the motors and shuts down cleanly
 *   - Prints a status line once per second
 *
 * Build:
 * gcc -O2 -Wall camera_red_detect.c -o camera_red_detect \
 *     $(pkg-config --cflags --libs gstreamer-1.0 gstreamer-app-1.0) \
 *     /home/user-4700/dev/modules/encoder.c /home/user-4700/dev/modules/pwm.c \
 *     -I/home/user-4700/dev/modules -lgpiod -lpthread -lm
 *
 * Run:
 * sudo ./camera_red_detect
 *
 * Output: lab09_log.csv in the current folder (opens in Excel).
 *         It is overwritten each run - rename it to keep an old run.
 */

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <glib-unix.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "encoder.h"
#include "pwm.h"

/* Functions in encoder.c (declared here in case encoder.h leaves them out) */
long   encoder_get_count(int encoder_id);
double encoder_get_speed(int encoder_id);

/****************************************************************/
/* Settings                                                     */
/****************************************************************/
#define WIDTH   960
#define HEIGHT  540

#define RED_THRESHOLD_PCT    5.0    /* valid red card above this %   */
#define GREEN_THRESHOLD_PCT  3.0    /* valid green card above this % */

#define FORWARD_SPEED        0.25   /* target_speed for GREEN (lab handout) */
#define FORWARD_TURN         0.0

#define LOG_PERIOD_MS        20     /* Lab 09 section 10 */

/* Which encoder / PWM channel is which wheel -- check on your robot */
#define LEFT_ENC     0
#define RIGHT_ENC    1
#define LEFT_PWM_CH  0
#define RIGHT_PWM_CH 1

/*
 * Wheel speed from encoder counts:
 * set COUNTS_PER_REV and WHEEL_RADIUS_M for your robot.
 */
#define COUNTS_PER_REV   1320.0     /* PLACEHOLDER - check motor/encoder spec */
#define WHEEL_RADIUS_M   0.034      /* PLACEHOLDER - measure your wheel */

/*
 * Motor output: FORWARD -> ch1 = +0.4, ch0 = -0.4
 * (one motor is mounted reversed). STOP -> both 0.
 */
#define DRIVE_DUTY        0.4

/****************************************************************/
/* Shared state                                                 */
/****************************************************************/
atomic_bool running = true;          /* also used by encoder.c */

typedef enum { COLOR_NONE = 0, COLOR_RED, COLOR_GREEN, COLOR_INVALID } color_t;
typedef enum { STATE_STOP = 0, STATE_FORWARD } robot_mode_t;

static const char *color_name[] = { "NONE", "RED", "GREEN", "INVALID" };
static const char *mode_name[]  = { "STOP", "FORWARD" };

typedef struct
{
    double target_speed;
    double target_turn;
} robot_state_t;

/* Values written by the camera callback, read by the 20 ms loop */
static pthread_mutex_t state_lock = PTHREAD_MUTEX_INITIALIZER;
static double        last_red_pct   = 0.0;
static double        last_green_pct = 0.0;
static double        last_ravg = 0, last_gavg = 0, last_bavg = 0;
static color_t       last_color     = COLOR_NONE;
static robot_mode_t  mode           = STATE_STOP;   /* startup = STOP */
static robot_state_t targets        = { 0.0, 0.0 };
static unsigned long frame_count    = 0;

/* RGB framebuffer */
static uint8_t *pixel_buffer = NULL;
static size_t   buffer_size  = 0;

static GMainLoop *loop = NULL;
static FILE      *log_fp = NULL;
static pthread_t  log_thread;

/****************************************************************/
/* Color command parser (Lab 09 section 8)                      */
/****************************************************************/
static color_t classify(double red_pct, double green_pct)
{
    bool red   = red_pct   > RED_THRESHOLD_PCT;
    bool green = green_pct > GREEN_THRESHOLD_PCT;

    if (red && green) return COLOR_INVALID;   /* ignore invalid combination */
    if (green)        return COLOR_GREEN;
    if (red)          return COLOR_RED;
    return COLOR_NONE;                        /* below threshold: ignore */
}

/* Call with state_lock held */
static void process_color(color_t c, robot_state_t *state)
{
    if (c == COLOR_GREEN)
    {
        mode = STATE_FORWARD;
        state->target_speed = FORWARD_SPEED;
        state->target_turn  = FORWARD_TURN;
    }
    else if (c == COLOR_RED)
    {
        mode = STATE_STOP;
        state->target_speed = 0.0;
        state->target_turn  = 0.0;
    }
    /* NONE or INVALID: keep previous state */
}

/****************************************************************/
/* Camera callback: runs once per frame (about 30 fps)          */
/****************************************************************/
static GstFlowReturn new_sample(GstAppSink *appsink, gpointer user_data)
{
    (void)user_data;
    GstSample *sample = gst_app_sink_pull_sample(appsink);
    if (!sample)
        return GST_FLOW_ERROR;

    GstBuffer *buffer = gst_sample_get_buffer(sample);
    GstMapInfo map;

    if (!gst_buffer_map(buffer, &map, GST_MAP_READ))
    {
        gst_sample_unref(sample);
        return GST_FLOW_ERROR;
    }

    /* (Re)allocate if the frame size changes */
    if (pixel_buffer == NULL || buffer_size != map.size)
    {
        free(pixel_buffer);
        pixel_buffer = malloc(map.size);
        if (!pixel_buffer)
        {
            buffer_size = 0;
            gst_buffer_unmap(buffer, &map);
            gst_sample_unref(sample);
            return GST_FLOW_ERROR;
        }
        buffer_size = map.size;
        printf("Allocated RGB buffer: %zu bytes\n", buffer_size);
    }

    memcpy(pixel_buffer, map.data, map.size);
    gst_buffer_unmap(buffer, &map);
    gst_sample_unref(sample);

    size_t pixels = buffer_size / 3;
    if (pixels == 0)
        return GST_FLOW_OK;

    uint64_t rsum = 0, gsum = 0, bsum = 0;
    size_t red_count = 0, green_count = 0;

    for (size_t i = 0; i < pixels; i++)
    {
        uint8_t r = pixel_buffer[3 * i + 0];
        uint8_t g = pixel_buffer[3 * i + 1];
        uint8_t b = pixel_buffer[3 * i + 2];

        rsum += r;
        gsum += g;
        bsum += b;

        /* Red pixel test */
        if (r > 150 && r > 1.5 * g && r > 1.5 * b)
            red_count++;

        /* Green pixel test */
        if (g > 150 && g > 1.5 * r && g > 1.5 * b)
            green_count++;
    }

    double red_pct   = 100.0 * (double)red_count   / (double)pixels;
    double green_pct = 100.0 * (double)green_count / (double)pixels;
    color_t c = classify(red_pct, green_pct);

    pthread_mutex_lock(&state_lock);
    last_red_pct   = red_pct;
    last_green_pct = green_pct;
    last_ravg = (double)rsum / pixels;
    last_gavg = (double)gsum / pixels;
    last_bavg = (double)bsum / pixels;
    last_color = c;
    process_color(c, &targets);     /* targets change only on a valid card */
    frame_count++;
    pthread_mutex_unlock(&state_lock);

    return GST_FLOW_OK;
}

/****************************************************************/
/* Motor output                                                 */
/****************************************************************/
static void apply_motors(robot_mode_t m, const robot_state_t *t,
                         double *left_pwm, double *right_pwm)
{
    (void)t;
    if (m == STATE_FORWARD)
    {
        *right_pwm =  DRIVE_DUTY;   /* channel 1 */
        *left_pwm  = -DRIVE_DUTY;   /* channel 0 (mounted reversed) */
    }
    else
    {
        *left_pwm  = 0.0;
        *right_pwm = 0.0;
    }
    pwm_set_duty(LEFT_PWM_CH,  *left_pwm);
    pwm_set_duty(RIGHT_PWM_CH, *right_pwm);
}

/****************************************************************/
/* 20 ms loop: motor update + CSV log                           */
/****************************************************************/
static double ts_ms(const struct timespec *a, const struct timespec *start)
{
    return (a->tv_sec - start->tv_sec) * 1000.0 +
           (a->tv_nsec - start->tv_nsec) / 1.0e6;
}

static void *log_loop(void *arg)
{
    (void)arg;
    const double m_per_count = 2.0 * M_PI * WHEEL_RADIUS_M / COUNTS_PER_REV;

    struct timespec start, next, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;

    long prev_l = encoder_get_count(LEFT_ENC);
    long prev_r = encoder_get_count(RIGHT_ENC);
    long enc0_l = prev_l, enc0_r = prev_r;
    double prev_t = 0.0;
    int last_sec = -1;

    while (atomic_load(&running))
    {
        /* Absolute-time sleep: no drift */
        next.tv_nsec += LOG_PERIOD_MS * 1000000L;
        while (next.tv_nsec >= 1000000000L)
        {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if (!atomic_load(&running))
            break;

        clock_gettime(CLOCK_MONOTONIC, &now);
        double t = ts_ms(&now, &start);

        /* Copy latest camera / command values */
        pthread_mutex_lock(&state_lock);
        double red_pct = last_red_pct, green_pct = last_green_pct;
        double ravg = last_ravg, gavg = last_gavg, bavg = last_bavg;
        color_t c = last_color;
        robot_mode_t m = mode;
        robot_state_t tg = targets;
        unsigned long frame = frame_count;
        pthread_mutex_unlock(&state_lock);

        /* Encoders */
        long cl = encoder_get_count(LEFT_ENC);
        long cr = encoder_get_count(RIGHT_ENC);
        double dt = (t - prev_t) / 1000.0;
        double vl = (dt > 0) ? (cl - prev_l) * m_per_count / dt : 0.0;
        double vr = (dt > 0) ? (cr - prev_r) * m_per_count / dt : 0.0;
        double rawl = encoder_get_speed(LEFT_ENC);
        double rawr = encoder_get_speed(RIGHT_ENC);
        prev_l = cl; prev_r = cr; prev_t = t;

        /* Motors */
        double lp, rp;
        apply_motors(m, &tg, &lp, &rp);

        if (log_fp)
        {
            fprintf(log_fp,
                "%.1f,%lu,%.2f,%.2f,%s,%s,%.3f,%.3f,%ld,%ld,%.4f,%.4f,%.1f,%.1f,%.3f,%.3f,%.1f,%.1f,%.1f\n",
                t, frame, red_pct, green_pct, color_name[c], mode_name[m],
                tg.target_speed, tg.target_turn,
                cl - enc0_l, cr - enc0_r, vl, vr, rawl, rawr,
                lp, rp, ravg, gavg, bavg);
        }

        /* Status line once per second */
        int sec = (int)(t / 1000.0);
        if (sec != last_sec)
        {
            last_sec = sec;
            printf("t=%4ds  RED=%5.1f%%  GREEN=%5.1f%%  card=%-7s  state=%-7s  "
                   "encL=%7ld  encR=%7ld  vL=%6.3f  vR=%6.3f m/s\n",
                   sec, red_pct, green_pct, color_name[c], mode_name[m],
                   cl - enc0_l, cr - enc0_r, vl, vr);
            fflush(stdout);
            if (log_fp) fflush(log_fp);
        }
    }

    /* Motors off on exit */
    pwm_set_duty(LEFT_PWM_CH, 0);
    pwm_set_duty(RIGHT_PWM_CH, 0);
    return NULL;
}

/****************************************************************/
/* Ctrl+C                                                       */
/****************************************************************/
static gboolean on_sigint(gpointer data)
{
    (void)data;
    printf("\nStopping...\n");
    atomic_store(&running, false);
    if (loop) g_main_loop_quit(loop);
    return G_SOURCE_REMOVE;
}

/****************************************************************/
/* Bus Callback                                                 */
/****************************************************************/
static gboolean bus_call(GstBus *bus, GstMessage *msg, gpointer data)
{
    (void)bus;
    GMainLoop *l = (GMainLoop *)data;

    switch (GST_MESSAGE_TYPE(msg))
    {
        case GST_MESSAGE_EOS:
            g_main_loop_quit(l);
            break;

        case GST_MESSAGE_ERROR:
        {
            GError *error = NULL;
            gchar *debug = NULL;
            gst_message_parse_error(msg, &error, &debug);
            fprintf(stderr, "\nERROR: %s\n", error->message);
            if (debug)
                fprintf(stderr, "\nDEBUG INFO:\n%s\n", debug);
            g_error_free(error);
            g_free(debug);
            g_main_loop_quit(l);
            break;
        }

        default:
            break;
    }
    return TRUE;
}

/****************************************************************/
/* Main                                                         */
/****************************************************************/
int main(void)
{
    GstElement *pipeline;
    GstElement *sink;
    GstBus *bus;
    GError *err = NULL;
    int ret = 0;

    pwm_init();
    if (encoder_init() < 0)  { fprintf(stderr, "encoder_init failed\n"); pwm_cleanup(); return 1; }

    /* Open the CSV log */
    const char *fname = "lab09_log.csv";
    log_fp = fopen(fname, "w");
    if (!log_fp)
        perror("Could not open log file (continuing without log)");
    else
        fprintf(log_fp,
            "time_ms,frame,red_percent,green_percent,detected_color,robot_state,"
            "target_speed,target_turn,enc_left_counts,enc_right_counts,"
            "vel_left_mps,vel_right_mps,enc_left_speed_raw,enc_right_speed_raw,"
            "left_pwm,right_pwm,r_avg,g_avg,b_avg\n");

    gst_init(NULL, NULL);
    loop = g_main_loop_new(NULL, FALSE);

    const char *pipeline_str =
        "nvarguscamerasrc "
        "sensor-id=1 "
        "wbmode=0 "
        "exposuretimerange=\"10000000 10000000\" "
        "gainrange=\"1 1\" ! "
        "video/x-raw(memory:NVMM),width=1920,height=1080,framerate=30/1 ! "
        "tee name=t "
        /* Color display branch */
        "t. ! queue ! nvvidconv ! "
        "video/x-raw(memory:NVMM),width=960,height=540 ! "
        "nv3dsink sync=false "
        /* RGB processing branch */
        "t. ! queue ! nvvidconv ! "
        "video/x-raw,width=960,height=540,format=BGRx ! "
        "videoconvert ! video/x-raw,format=RGB ! "
        "appsink name=sink emit-signals=true max-buffers=1 drop=true";

    pipeline = gst_parse_launch(pipeline_str, &err);
    if (err)
    {
        fprintf(stderr, "Pipeline Parse Error: %s\n", err->message);
        g_error_free(err);
        ret = 1;
        goto cleanup_hw;
    }
    if (!pipeline)
    {
        fprintf(stderr, "Failed to create pipeline\n");
        ret = 1;
        goto cleanup_hw;
    }

    sink = gst_bin_get_by_name(GST_BIN(pipeline), "sink");
    if (!sink)
    {
        fprintf(stderr, "Could not find appsink\n");
        gst_object_unref(pipeline);
        ret = 1;
        goto cleanup_hw;
    }

    g_signal_connect(sink, "new-sample", G_CALLBACK(new_sample), NULL);

    bus = gst_element_get_bus(pipeline);
    gst_bus_add_watch(bus, bus_call, loop);
    gst_object_unref(bus);

    g_unix_signal_add(SIGINT,  on_sigint, NULL);
    g_unix_signal_add(SIGTERM, on_sigint, NULL);

    printf("\nStarting camera...\n");
    printf("GREEN card (> %.1f%% pixels) -> FORWARD\n", GREEN_THRESHOLD_PCT);
    printf("RED card   (> %.1f%% pixels) -> STOP\n", RED_THRESHOLD_PCT);
    printf("No card keeps the last state. Both colors = ignored.\n");
    printf("Logging every %d ms to %s\n", LOG_PERIOD_MS, log_fp ? fname : "(none)");
    printf("Press Ctrl+C to stop.\n\n");

    pthread_create(&log_thread, NULL, log_loop, NULL);

    gst_element_set_state(pipeline, GST_STATE_PLAYING);
    g_main_loop_run(loop);

    /* Shutdown (Ctrl+C, EOS or pipeline error) */
    atomic_store(&running, false);
    pthread_join(log_thread, NULL);       /* also sets motors to 0 */

    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(sink);
    gst_object_unref(pipeline);

cleanup_hw:
    atomic_store(&running, false);
    pwm_set_duty(LEFT_PWM_CH, 0);
    pwm_set_duty(RIGHT_PWM_CH, 0);

    if (log_fp)
    {
        fclose(log_fp);
        printf("Log saved: %s\n", fname);
    }
    free(pixel_buffer);
    pixel_buffer = NULL;
    if (loop) g_main_loop_unref(loop);

    encoder_cleanup();                    /* worker threads exit when running = false */
    pwm_cleanup();
    return ret;
}