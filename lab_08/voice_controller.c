/*
 * voice_controller.c - Lab 08: drive the robot with spoken commands.
 *
 * Writes lab_08log.csv: one row every 20 ms (opens in Excel / MATLAB).
 * The file is overwritten each run - rename it to keep a run.
 *
 * Build:
 *   gcc -Wall -O2 -I"$VOSK_DIR" voice_controller.c encoder.c pwm.c \
 *       -L"$VOSK_DIR" -Wl,-rpath,"$VOSK_DIR" -lvosk -lasound \
 *       -lgpiod -lpthread -lm -o voice_controller
 * Run:
 *   ./voice_controller ~/vosk-models/vosk-model-small-en-us-0.15
 */

#define _GNU_SOURCE
#include <alsa/asoundlib.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <vosk_api.h>

#include "encoder.h"
#include "pwm.h"

/* Functions in encoder.c (declared here in case encoder.h leaves them out) */
long   encoder_get_count(int encoder_id);
double encoder_get_speed(int encoder_id);

#define MIC_DEVICE "plughw:WMXRXU,0"  /* MOVO receiver, by name (arecord -l) */
#define SPEAKER_DEVICE "plughw:UACDemoV10,0"  /* USB speaker, by name (aplay -l) */
#define FRAMES     1600           /* 0.1 s of audio at 16 kHz     */

#define LOG_FILE       "lab_08log.csv"
#define LOG_PERIOD_MS  20

/* ch0 = left motor, ch1 = right motor; encoder 0 = left, 1 = right
   (check on your robot) */
#define LEFT_CH   0
#define RIGHT_CH  1
#define LEFT_ENC  0
#define RIGHT_ENC 1

static const char grammar[] =
    "[\"forward\", \"reverse\", \"left\", \"right\", "
    "\"fast\", \"slow\", \"stop\", \"[unk]\"]";

/* Same variables the gamepad version used */
int   yvalue = 0;      /* -1 forward, 1 reverse, 0 stopped */
int   xvalue = 0;      /* -1 left,    1 right,   0 straight */
float PWMH   = 0.25;
float PWML   = 0.10;

/* encoder.c uses this flag too */
atomic_bool running = true;
void stop_program(int sig) { (void)sig; running = false; }

/* ---------- Values shared with the log thread ---------- */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static double log_left_pwm  = 0.0;
static double log_right_pwm = 0.0;
static double log_target_speed = 0.0;   /* + forward, - reverse (base PWM) */
static int    log_target_turn  = 0;     /* -1 left, 0 straight, 1 right */
static int    log_mode         = 0;     /* 0 slow, 1 fast */
static char   log_last_cmd[16] = "none";
static char   log_new_cmd[16]  = "";    /* set once per accepted command */
static char   log_heard[64]    = "";    /* raw text from each Vosk result */
static atomic_bool speaking = false;    /* true while espeak is playing */

static void set_motors(double left, double right)
{
    pwm_set_duty(LEFT_CH,  left);
    pwm_set_duty(RIGHT_CH, right);

    pthread_mutex_lock(&lock);
    log_left_pwm  = left;
    log_right_pwm = right;
    log_target_speed = (yvalue == 0) ? 0.0 : (yvalue == -1 ? PWMH : -PWMH);
    log_target_turn  = xvalue;
    log_mode = (PWMH > 0.3f) ? 1 : 0;
    pthread_mutex_unlock(&lock);
}

/* Same output as the original run_motors(), written shorter */
void run_motors(void)
{
    if (yvalue == 0) {
        set_motors(0, 0);
        return;
    }
    float dir   = (yvalue == -1) ? 1.0f : -1.0f;   /* forward = +1 */
    float motor1 = (xvalue ==  1) ? PWML : PWMH;    /* slow side on right turn */
    float motor0 = (xvalue == -1) ? PWML : PWMH;    /* slow side on left turn  */
    set_motors(-dir * motor0,    /* ch0 */
                dir * motor1);   /* ch1 */
}

/* Returns 1 if the word was a valid command, 0 otherwise */
int process_command(const char *word)
{
    if      (strcmp(word, "forward") == 0) { yvalue = -1; xvalue = 0; }
    else if (strcmp(word, "reverse") == 0) { yvalue =  1; xvalue = 0; }
    else if (strcmp(word, "left")    == 0) { if (yvalue == 0) yvalue = -1; xvalue = -1; }
    else if (strcmp(word, "right")   == 0) { if (yvalue == 0) yvalue = -1; xvalue =  1; }
    else if (strcmp(word, "fast")    == 0) { PWMH = 0.40; PWML = 0.15; }
    else if (strcmp(word, "slow")    == 0) { PWMH = 0.25; PWML = 0.10; }
    else if (strcmp(word, "stop")    == 0) { yvalue =  0; xvalue = 0; }
    else return 0;                          /* unknown word or "[unk]" */

    run_motors();

    pthread_mutex_lock(&lock);
    snprintf(log_last_cmd, sizeof log_last_cmd, "%s", word);
    snprintf(log_new_cmd,  sizeof log_new_cmd,  "%s", word);
    pthread_mutex_unlock(&lock);
    return 1;
}

/* Vosk result looks like: { "text" : "forward" }  -> copy out the words */
void get_text(const char *json, char *out, int size)
{
    out[0] = '\0';
    const char *p = strstr(json, "\"text\" : \"");
    if (p == NULL) return;
    p += strlen("\"text\" : \"");

    int n = 0;
    while (p[n] != '"' && p[n] != '\0' && n < size - 1) {
        out[n] = p[n];
        n++;
    }
    out[n] = '\0';
}

/* ---------- 20 ms logging thread ---------- */
static void *log_thread_fn(void *arg)
{
    FILE *fp = (FILE *)arg;
    struct timespec start, next, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;

    long l0 = encoder_get_count(LEFT_ENC), r0 = encoder_get_count(RIGHT_ENC);
    long lp = l0, rp = r0;
    double tprev = 0.0;
    int rows = 0;

    while (running) {
        next.tv_nsec += LOG_PERIOD_MS * 1000000L;
        while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if (!running) break;

        clock_gettime(CLOCK_MONOTONIC, &now);
        double t = (now.tv_sec - start.tv_sec) * 1000.0 +
                   (now.tv_nsec - start.tv_nsec) / 1.0e6;

        char new_cmd[16], last_cmd[16], heard[64];
        pthread_mutex_lock(&lock);
        double lpwm = log_left_pwm, rpwm = log_right_pwm, tspd = log_target_speed;
        int turn = log_target_turn, mode = log_mode;
        snprintf(new_cmd,  sizeof new_cmd,  "%s", log_new_cmd[0] ? log_new_cmd : "none");
        snprintf(last_cmd, sizeof last_cmd, "%s", log_last_cmd);
        snprintf(heard,    sizeof heard,    "%s", log_heard[0] ? log_heard : "none");
        log_new_cmd[0] = '\0';
        log_heard[0]   = '\0';
        pthread_mutex_unlock(&lock);

        long l = encoder_get_count(LEFT_ENC), r = encoder_get_count(RIGHT_ENC);
        double dt = (t - tprev) / 1000.0;
        double lcps = dt > 0 ? (l - lp) / dt : 0.0;     /* counts per second */
        double rcps = dt > 0 ? (r - rp) / dt : 0.0;
        lp = l; rp = r; tprev = t;

        if (fp) {
            fprintf(fp, "%ld,%s,%s,%s,%d,%.3f,%d,%d,%.3f,%.3f,%ld,%ld,%.1f,%.1f,%.3f,%.3f\n",
                    (long)(t + 0.5), new_cmd, last_cmd, heard,
                    atomic_load(&speaking) ? 1 : 0,
                    tspd, turn, mode, lpwm, rpwm,
                    l - l0, r - r0, lcps, rcps,
                    encoder_get_speed(LEFT_ENC), encoder_get_speed(RIGHT_ENC));
            if (++rows % 50 == 0) fflush(fp);           /* save about once a second */
        }
    }
    return NULL;
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        printf("usage: %s <model_path>\n", argv[0]);
        return 1;
    }
    signal(SIGINT, stop_program);

    /* Speech recognizer */
    vosk_set_log_level(-1);
    VoskModel *model = vosk_model_new(argv[1]);
    if (model == NULL) { printf("Could not load model\n"); return 1; }
    VoskRecognizer *rec = vosk_recognizer_new_grm(model, 16000.0f, grammar);
    if (rec == NULL)   { printf("Could not create recognizer\n"); return 1; }

    /* Microphone: 16-bit, mono, 16 kHz */
    snd_pcm_t *mic;
    if (snd_pcm_open(&mic, MIC_DEVICE, SND_PCM_STREAM_CAPTURE, 0) < 0 ||
        snd_pcm_set_params(mic, SND_PCM_FORMAT_S16_LE,
                           SND_PCM_ACCESS_RW_INTERLEAVED,
                           1, 16000, 1, 500000) < 0) {
        printf("Could not open microphone %s\n", MIC_DEVICE);
        return 1;
    }

    snd_pcm_start(mic);                 /* begin capturing audio */

    pwm_init();
    encoder_init();
    run_motors();                       /* start stopped */

    /* CSV log */
    FILE *log_fp = fopen(LOG_FILE, "w");
    if (!log_fp)
        perror("Could not open " LOG_FILE " (continuing without log)");
    else
        fprintf(log_fp, "time_ms,recognized_command,last_command,heard_text,audio_feedback,"
                        "target_speed,target_turn,mode,left_pwm,right_pwm,"
                        "enc_left_counts,enc_right_counts,enc_left_cps,enc_right_cps,"
                        "enc_left_speed,enc_right_speed\n");
    pthread_t log_thread;
    pthread_create(&log_thread, NULL, log_thread_fn, log_fp);

    printf("Listening... say forward, reverse, left, right, fast, slow, stop\n");
    printf("Logging every %d ms to %s\n", LOG_PERIOD_MS, LOG_FILE);

    short audio[FRAMES];
    char text[256];
    int silent = 0;

    while (running) {
        /* Wait at most 0.2 s for audio so Ctrl+C always works */
        int ready = snd_pcm_wait(mic, 200);
        if (ready == 0) {
            if (++silent == 15)         /* about 3 s with no audio */
                printf("No audio from %s - check MIC_DEVICE (arecord -l)\n",
                       MIC_DEVICE);
            continue;
        }
        if (ready < 0) {
            snd_pcm_prepare(mic);
            snd_pcm_start(mic);
            continue;
        }
        silent = 0;

        int frames = snd_pcm_readi(mic, audio, FRAMES);
        if (frames < 0) {               /* buffer overrun etc. -> restart */
            snd_pcm_prepare(mic);
            snd_pcm_start(mic);
            continue;
        }

        if (vosk_recognizer_accept_waveform(rec, (const char *)audio,
                                            frames * 2) != 1)
            continue;                   /* still listening */

        const char *json = vosk_recognizer_result(rec);
        printf("%s\n", json);
        get_text(json, text, sizeof(text));

        /* Log what Vosk heard (spaces -> '+', so it stays one CSV field) */
        pthread_mutex_lock(&lock);
        snprintf(log_heard, sizeof log_heard, "%.63s", text[0] ? text : "(empty)");
        for (char *c = log_heard; *c; c++) if (*c == ' ' || *c == ',') *c = '+';
        pthread_mutex_unlock(&lock);

        /* Result may hold several words, e.g. "forward left" */
        for (char *word = strtok(text, " "); word; word = strtok(NULL, " ")) {
            if (!process_command(word))
                continue;

            printf("COMMAND: %s\n", word);
            /* Speak the command on the USB speaker */
            char say[128];
            snprintf(say, sizeof(say),
                     "espeak -a 200 --stdout %s | aplay -q -D %s 2>/dev/null",
                     word, SPEAKER_DEVICE);
            atomic_store(&speaking, true);
            if (system(say) != 0)       /* waits until speech finishes */
                printf("espeak failed\n");
            atomic_store(&speaking, false);

            /* Throw away audio recorded while the speaker was talking,
               so the robot doesn't hear its own voice */
            snd_pcm_drop(mic);
            snd_pcm_prepare(mic);
            snd_pcm_start(mic);
            vosk_recognizer_reset(rec);
        }
    }

    /* Clean shutdown: motors off first */
    running = false;
    set_motors(0, 0);
    pthread_join(log_thread, NULL);
    if (log_fp) {
        fclose(log_fp);
        printf("Log saved: %s\n", LOG_FILE);
    }
    encoder_cleanup();
    pwm_cleanup();
    snd_pcm_close(mic);
    vosk_recognizer_free(rec);
    vosk_model_free(model);
    printf("\nStopped.\n");
    return 0;
}