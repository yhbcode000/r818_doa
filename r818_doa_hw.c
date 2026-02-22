/*
 * r818_doa_hw.c - Real-time DOA estimation on R818 mic array
 *
 * Runs ON the R818 SoC. Reads all 8 microphone channels from stdin
 * (piped from arecord), computes Direction of Arrival using delay-and-sum
 * beamforming, and sends DOA results over UART to the host (Raspberry Pi).
 *
 * Protocol: Uses the same 0xA5 frame protocol as demo_vtn, so the existing
 * serial handler on the Pi can parse the DOA events without changes.
 *
 * Build (on Pi, using musl for static binary):
 *   /tmp/aarch64-linux-musl-cross/bin/aarch64-linux-musl-gcc -O2 -static \
 *       -o r818_doa_hw r818_doa_hw.c -lm
 *
 * Run on R818:
 *   killall demo_vtn
 *   arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | ./r818_doa_hw
 *
 * Or in log mode (stdout only, no UART):
 *   arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | ./r818_doa_hw --log
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <time.h>

/* ---- Configuration ---- */
#define UART_DEVICE     "/dev/ttyS2"
#define UART_BAUD       B115200

#define NUM_MICS        6
#define TOTAL_CHANNELS  8       /* AC107 has 8 channels, we use first 6 */
#define SAMPLE_RATE     16000
#define FRAME_MS        30
#define FRAME_SAMPLES   (SAMPLE_RATE * FRAME_MS / 1000)  /* 480 */

#define SPEED_OF_SOUND  343.0   /* m/s */
#define ARRAY_RADIUS    0.0325  /* 3.25cm - typical for iFLYTEK 6-mic circle */
#define DOA_STEP        5       /* angular resolution in degrees */
#define DOA_STEPS       (360 / DOA_STEP)

#define OUTPUT_RATE_HZ  30      /* DOA output rate */

/* ---- UART protocol constants ---- */
#define SYNC_BYTE       0xA5
#define USER_ID_BYTE    0x01
#define MSG_HANDSHAKE   0x01
#define MSG_DEVICE      0x04
#define MSG_HOST        0x05
#define MSG_ACK         0xFF
#define HEADER_SIZE     7

/* ---- Noise gate threshold (raw 16-bit sample amplitude) ---- */
#define GATE_THRESHOLD  200

/* ---- Globals ---- */
static volatile int g_running = 1;
static int g_uart_fd = -1;

/* Precomputed mic angles in radians */
static double g_mic_rad[NUM_MICS];

/* Precomputed steering delays: g_delays[theta_idx][mic] in samples */
static double g_delays[DOA_STEPS][NUM_MICS];

/* ---- Signal handler ---- */
static void signal_handler(int sig)
{
    (void)sig;
    g_running = 0;
}

/* ---- Read exactly n bytes from fd (handles partial reads) ---- */
static int read_exact(int fd, void *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, (char *)buf + got, n - got);
        if (r <= 0) {
            if (r == 0) return -1;  /* EOF */
            if (errno == EINTR) continue;
            return -1;
        }
        got += r;
    }
    return 0;
}

/* ---- UART functions ---- */
static int uart_open(const char *dev)
{
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "[DOA] Cannot open %s: %s\n", dev, strerror(errno));
        return -1;
    }

    /* Set to blocking after open */
    fcntl(fd, F_SETFL, 0);

    struct termios tio;
    memset(&tio, 0, sizeof(tio));
    tio.c_cflag = UART_BAUD | CS8 | CLOCAL | CREAD;
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_lflag = 0;
    tio.c_cc[VTIME] = 1;   /* 100ms timeout */
    tio.c_cc[VMIN] = 0;
    tcflush(fd, TCIOFLUSH);
    tcsetattr(fd, TCSANOW, &tio);

    /* Set non-blocking for RX polling */
    fcntl(fd, F_SETFL, O_NONBLOCK);

    return fd;
}

static uint8_t calc_checksum(const uint8_t *data, int len)
{
    uint8_t sum = 0;
    for (int i = 0; i < len; i++)
        sum += data[i];
    return (~sum + 1) & 0xFF;
}

static void uart_send_frame(int fd, uint8_t msg_type,
                            const uint8_t *payload, int payload_len,
                            uint16_t msg_id)
{
    if (fd < 0) return;

    uint8_t frame[HEADER_SIZE + 512 + 1];
    if (payload_len > 512) payload_len = 512;

    int frame_len = HEADER_SIZE + payload_len + 1; /* +1 checksum */

    /* Header */
    frame[0] = SYNC_BYTE;
    frame[1] = USER_ID_BYTE;
    frame[2] = msg_type;
    frame[3] = payload_len & 0xFF;
    frame[4] = (payload_len >> 8) & 0xFF;
    frame[5] = msg_id & 0xFF;
    frame[6] = (msg_id >> 8) & 0xFF;

    /* Payload */
    if (payload_len > 0)
        memcpy(frame + HEADER_SIZE, payload, payload_len);

    /* Checksum */
    frame[frame_len - 1] = calc_checksum(frame, frame_len - 1);

    write(fd, frame, frame_len);
}

static void uart_send_ack(int fd, uint16_t msg_id)
{
    uint8_t payload[] = {0xA5, 0x00, 0x00, 0x00};
    uart_send_frame(fd, MSG_ACK, payload, sizeof(payload), msg_id);
}

static void uart_send_doa(int fd, int angle, double power, uint16_t msg_id)
{
    char json[512];
    int beam = angle / 60;
    int n = snprintf(json, sizeof(json),
        "{\"type\":\"aiui_event\",\"content\":{"
        "\"eventType\":4,"
        "\"arg1\":%d,"
        "\"info\":{\"ivw\":{"
        "\"angle\":%d,"
        "\"power\":%d,"
        "\"beam\":%d,"
        "\"channel\":%d,"
        "\"CMScore\":100"
        "}}}}", beam, angle, (int)power, beam, beam);

    uart_send_frame(fd, MSG_DEVICE, (uint8_t *)json, n, msg_id);
}

/* Handle incoming UART data (handshake requests from host) */
static void uart_handle_rx(int fd)
{
    if (fd < 0) return;
    uint8_t buf[256];
    ssize_t n = read(fd, buf, sizeof(buf));
    if (n <= 0) return;

    /* Scan for handshake or host command frames */
    for (int i = 0; i < n; i++) {
        if (buf[i] == SYNC_BYTE && i + HEADER_SIZE < n) {
            uint8_t uid = buf[i + 1];
            uint8_t mtype = buf[i + 2];
            if (uid == USER_ID_BYTE && mtype == MSG_HANDSHAKE) {
                uint16_t mid = buf[i + 5] | (buf[i + 6] << 8);
                uart_send_ack(fd, mid);
                fprintf(stderr, "[DOA] Handshake ACK sent (msg_id=%d)\n", mid);
            }
        }
    }
}

/* ---- DOA computation ---- */
static void precompute_delays(void)
{
    /* Mic positions: equally spaced on circle, starting from 0 degrees */
    for (int m = 0; m < NUM_MICS; m++) {
        g_mic_rad[m] = m * 2.0 * M_PI / NUM_MICS;
    }

    /* For each test direction, compute per-mic delays in samples */
    for (int ti = 0; ti < DOA_STEPS; ti++) {
        double theta = ti * DOA_STEP * M_PI / 180.0;
        for (int m = 0; m < NUM_MICS; m++) {
            /*
             * Far-field plane wave arriving from direction theta.
             * The propagation delay to mic m relative to array center:
             *   tau_m = (r / c) * cos(theta - alpha_m)
             * In samples:
             *   delay_m = tau_m * fs
             *
             * To steer the beam toward theta, we compensate each mic
             * by delaying it by -delay_m (or advancing by +delay_m).
             */
            g_delays[ti][m] = (ARRAY_RADIUS / SPEED_OF_SOUND)
                              * cos(theta - g_mic_rad[m])
                              * SAMPLE_RATE;
        }
    }
}

/*
 * Compute steered response power for all directions.
 * Returns the angle (degrees) with maximum power.
 */
static int compute_doa(const int16_t mic_data[NUM_MICS][FRAME_SAMPLES],
                       double *out_power, double *beam_powers)
{
    double max_power = -1.0;
    int best_idx = 0;

    for (int ti = 0; ti < DOA_STEPS; ti++) {
        double power = 0.0;

        for (int n = 0; n < FRAME_SAMPLES; n++) {
            double beam_val = 0.0;

            for (int m = 0; m < NUM_MICS; m++) {
                /* Apply delay compensation via linear interpolation */
                double idx = (double)n - g_delays[ti][m];
                if (idx < 0.0) idx = 0.0;
                if (idx >= FRAME_SAMPLES - 1) idx = FRAME_SAMPLES - 2;

                int i0 = (int)idx;
                double frac = idx - i0;

                double sample = mic_data[m][i0] * (1.0 - frac)
                              + mic_data[m][i0 + 1] * frac;
                beam_val += sample;
            }

            power += beam_val * beam_val;
        }

        power /= FRAME_SAMPLES;
        if (beam_powers) beam_powers[ti] = power;

        if (power > max_power) {
            max_power = power;
            best_idx = ti;
        }
    }

    if (out_power) *out_power = max_power;
    return best_idx * DOA_STEP;
}

/* ---- Timing helper ---- */
static double time_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* ---- Main ---- */
int main(int argc, char *argv[])
{
    int log_mode = 0;
    const char *uart_dev = UART_DEVICE;
    int in_fd = STDIN_FILENO;  /* Read raw PCM from stdin */

    /* Parse args */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--log") == 0)
            log_mode = 1;
        else if (strcmp(argv[i], "--uart") == 0 && i + 1 < argc)
            uart_dev = argv[++i];
        else if (strcmp(argv[i], "--help") == 0) {
            fprintf(stderr,
                "Usage: arecord -D hw:1,0 -f S16_LE -r 16000 -c 8 -t raw | %s [opts]\n"
                "  --log   Print DOA to stderr (no UART output)\n"
                "  --uart  UART device (default: %s)\n", argv[0], UART_DEVICE);
            return 0;
        }
    }

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
    signal(SIGPIPE, SIG_IGN);

    fprintf(stderr, "[DOA] R818 Hardware DOA Estimator\n");
    fprintf(stderr, "[DOA] Array: %d mics, radius=%.1fmm, rate=%dHz\n",
            NUM_MICS, ARRAY_RADIUS * 1000, SAMPLE_RATE);
    fprintf(stderr, "[DOA] Frame: %dms (%d samples), resolution: %d deg\n",
            FRAME_MS, FRAME_SAMPLES, DOA_STEP);
    fprintf(stderr, "[DOA] Reading %d-ch S16_LE PCM from stdin\n", TOTAL_CHANNELS);

    /* Precompute steering delays */
    precompute_delays();
    fprintf(stderr, "[DOA] Precomputed %d steering directions\n", DOA_STEPS);

    /* Open UART */
    if (!log_mode) {
        g_uart_fd = uart_open(uart_dev);
        if (g_uart_fd < 0) {
            fprintf(stderr, "[DOA] UART open failed, switching to log mode\n");
            log_mode = 1;
        } else {
            fprintf(stderr, "[DOA] UART opened: %s\n", uart_dev);
        }
    }

    /* Audio buffer: one frame of interleaved 8-channel, 16-bit */
    int frame_bytes = FRAME_SAMPLES * TOTAL_CHANNELS * sizeof(int16_t);
    int16_t *raw_buf = (int16_t *)malloc(frame_bytes);

    /* Deinterleaved per-mic buffers */
    int16_t (*mic_data)[FRAME_SAMPLES] = (int16_t (*)[FRAME_SAMPLES])
        malloc(NUM_MICS * FRAME_SAMPLES * sizeof(int16_t));

    if (!raw_buf || !mic_data) {
        fprintf(stderr, "[DOA] Memory allocation failed\n");
        goto cleanup;
    }

    fprintf(stderr, "[DOA] Starting DOA estimation...\n\n");

    uint16_t msg_id = 0;
    int frame_count = 0;
    double last_output = time_sec();

    /* Accumulate DOA across multiple frames for smoother output */
    double accum_powers[DOA_STEPS];
    memset(accum_powers, 0, sizeof(accum_powers));
    int accum_count = 0;

    while (g_running) {
        /* Read one frame of interleaved audio from stdin */
        if (read_exact(in_fd, raw_buf, frame_bytes) < 0) {
            fprintf(stderr, "[DOA] Input EOF or read error\n");
            break;
        }

        /* Deinterleave: extract channels 0-5 (the 6 mics) */
        for (int n = 0; n < FRAME_SAMPLES; n++) {
            for (int m = 0; m < NUM_MICS; m++) {
                int16_t s = raw_buf[n * TOTAL_CHANNELS + m];
                /* Noise gate: zero out low-amplitude samples */
                if (s > -GATE_THRESHOLD && s < GATE_THRESHOLD) s = 0;
                mic_data[m][n] = s;
            }
        }

        /* Compute DOA for this frame */
        double power;
        double frame_powers[DOA_STEPS];
        compute_doa(mic_data, &power, frame_powers);

        /* Accumulate */
        for (int i = 0; i < DOA_STEPS; i++)
            accum_powers[i] += frame_powers[i];
        accum_count++;
        frame_count++;

        /* Output at target rate */
        double now = time_sec();
        double dt = now - last_output;
        if (dt >= 1.0 / OUTPUT_RATE_HZ) {
            last_output = now;

            /* Find best direction from accumulated powers */
            double max_p = -1;
            int best_angle = 0;
            for (int i = 0; i < DOA_STEPS; i++) {
                double p = accum_powers[i] / accum_count;
                if (p > max_p) {
                    max_p = p;
                    best_angle = i * DOA_STEP;
                }
            }

            /* Reset accumulator */
            memset(accum_powers, 0, sizeof(accum_powers));
            accum_count = 0;

            if (log_mode) {
                fprintf(stderr, "[DOA] angle=%3d  power=%12.0f  frames=%d\n",
                        best_angle, max_p, frame_count);
            } else {
                /* Send over UART */
                uart_send_doa(g_uart_fd, best_angle, max_p, msg_id++);

                /* Poll for incoming UART data (handshake etc.) */
                uart_handle_rx(g_uart_fd);
            }
        }
    }

    fprintf(stderr, "\n[DOA] Shutting down...\n");

cleanup:
    if (g_uart_fd >= 0) close(g_uart_fd);
    free(raw_buf);
    free(mic_data);

    fprintf(stderr, "[DOA] Done.\n");
    return 0;
}
