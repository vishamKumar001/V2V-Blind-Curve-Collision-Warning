/*
 * v2v_blind_curve_warning.c
 *
 * Blind-Curve V2V Collision Warning and Safety Advisory - QNX RTOS component
 * Version 1.0.0 (2026-12-10)
 *
 * QNX 8.0 timestamp-aware V2V collision warning prototype.
 * CTRV (Constant Turn Rate and Velocity) trajectory prediction with
 * message-age compensation and a safety-path advisory for Vehicle A.
 * Companion to the MATLAB digital twin in ../matlab_digital_twin.
 *
 * UDP INPUT:
 * VEHICLE_ID,sequence,x_m,y_m,speed_mps,heading_deg,generation_time_ns
 *
 * UDP OUTPUT:
 * V2V_WARNING,VEHICLE_A,VEHICLE_B,HIGH,min_distance_m,ttc_s,age_A_s,age_B_s
 * V2V_WARNING,VEHICLE_A,VEHICLE_B,CLEAR,min_distance_m,ttc_s,age_A_s,age_B_s
 * V2V_WARNING,VEHICLE_A,VEHICLE_B,STALE,nan,nan,age_A_s,age_B_s
 * V2V_SAFETY_PATH,VEHICLE_A,BRAKE|LEFT|RIGHT,lat_shift_m,decel_mps2,safe_min_dist_m
 *   (sent after each HIGH warning; lat_shift_m > 0 = Vehicle A's right,
 *    < 0 = Vehicle A's left)
 *
 * Safety-path advisory (revision 2026-12-10):
 *   While HIGH, QNX evaluates a fixed set of Vehicle A manoeuvres (brake
 *   in lane, or a smooth shift towards A's own kerb plus braking, after a
 *   0.25 s reaction time) against Vehicle B's CTRV prediction and sends
 *   the lowest-risk one. It is ADVICE for a driver: QNX sends no steering
 *   or brake command. QNX has no road map, so it cannot check road edges;
 *   kerb-side shifts are limited to 2.2 m and shifts towards the oncoming
 *   lane are not offered. The kerb side follows V2V_TRAFFIC_SIDE: LEFT
 *   (default, left-hand traffic as in India) or RIGHT. Set V2V_ADVISORY=0
 *   to disable.
 *
 * Heading convention:
 *   0 degrees   = +X
 *   90 degrees  = +Y
 *   Positive yaw rate = counter-clockwise
 *
 * Clock handling:
 * MATLAB sends TIME_SYNC requests to UDP INPUT_PORT. QNX replies with
 * timestamps from its CLOCK_MONOTONIC clock. MATLAB maps its sender times
 * into the QNX clock domain before sending vehicle packets.
 *
 * This is an experimental research prototype, not a
 * safety-certified vehicle control system.
 *
 * QNX worker priorities (higher number = higher priority): communication
 * 25, state estimation 20, warning output 15, prediction 10. The prediction
 * task follows an absolute CLOCK_MONOTONIC release schedule.
 *
 * Message ages (revision 2026-12-10):
 *   Freshness (STALE) is decided from QNX-local receive time, unchanged.
 *   Prediction propagates each state by its generation-time age
 *   (QNX now - generation_time_ns), which includes network and simulated
 *   channel delay. Falls back to receive age if the timestamp is unusable.
 *   Set V2V_DELAY_COMP=0 to predict with receive age only (old behaviour).
 *   The ageA/ageB fields of V2V_WARNING and CTRV_PRED report the age used
 *   for prediction (HIGH/CLEAR) or the receive age (STALE).
 *
 * Run length: until SIGINT/SIGTERM by default. Set V2V_RUN_SECONDS=<n>
 * for a fixed-length test run.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <inttypes.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <signal.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
/* ---------------------------------------------------------
   CONFIGURATION
   \--------------------------------------------------------- */
#define INPUT_PORT              5000
#define DEFAULT_OUTPUT_HOST     "192.168.93.1"
#define OUTPUT_PORT             5001
#define DIAGNOSTIC_PORT         5002
#define BUFFER_SIZE             256
#define PREDICTION_PERIOD_NS    50000000LL
#define PREDICTION_HORIZON_S    5.0
#define COLLISION_DISTANCE_M    4.0
#define MESSAGE_TIMEOUT_S       0.50
#define RECEIVE_TIMEOUT_MS      100
#define DEFAULT_RUN_SECONDS     0       /* 0 = run until SIGINT/SIGTERM */
#define MAX_COMPENSATION_S      1.0     /* cap on prediction age */
#define FUTURE_TOLERANCE_NS     50000000ULL
/* Safety-path advisory */
#define ADVISORY_REACTION_S     0.25    /* driver reaction before manoeuvre */
#define ADVISORY_STEP_S         0.05
#define ADVISORY_MAX_LAT_ACCEL  5.4     /* m/s^2, about 0.55 g */
#define ADVISORY_BODY_CLEAR_M   2.10    /* 2 x (half-width + buffer) */
#define ADVISORY_HYSTERESIS     2.0     /* score margin before switching */
#define TRAJECTORY_STEP_S       0.02
#define YAW_RATE_MAX_RAD_S      2.0
#define MIN_SAMPLE_INTERVAL_S   0.001
#define MAX_SAMPLE_INTERVAL_S   2.0
#define SMALL_YAW_RATE          1.0e-5
#define VEHICLE_A_ID            "VEHICLE_A"
#define VEHICLE_B_ID            "VEHICLE_B"
#define PI                      3.14159265358979323846
/* ---------------------------------------------------------
   DATA STRUCTURES
   \--------------------------------------------------------- */
typedef struct
{
    int valid;
    unsigned long long sequence;
    unsigned long long generation_time_ns;
    double receive_time_s;
    double x;
    double y;
    double speed;
    double heading_deg;
    double vx;
    double vy;
    /* CTRV state */
    double yaw_rate;
    int yaw_rate_valid;
    /* Previous sample for yaw-rate estimation */
    double previous_heading_deg;
    unsigned long long previous_generation_time_ns;
    int previous_sample_valid;
} VehicleState;
typedef struct
{
    int valid;
    int stale;
    int collision_detected;
    double min_distance;
    double ttc;
    double age_a;
    double age_b;
    unsigned long long cycle;
    /* Safety-path advisory for Vehicle A (valid only with HIGH) */
    int advisory_valid;
    char advisory_direction[8];
    double advisory_lat_shift_m;
    double advisory_decel_mps2;
    double advisory_min_distance_m;
    double advisory_body_clearance_m;
} CollisionResult;
typedef struct
{
    pthread_mutex_t mutex;
    pthread_cond_t state_updated;
    pthread_cond_t result_updated;
    int shutdown_requested;
    VehicleState raw_a;
    VehicleState raw_b;
    VehicleState estimated_a;
    VehicleState estimated_b;
    CollisionResult result;
    unsigned long long result_generation;
} SharedData;
/* ---------------------------------------------------------
   GLOBAL VARIABLES
   \--------------------------------------------------------- */
static SharedData shared_data;
/* Override with V2V_OUTPUT_HOST on the QNX target. */
static char output_host[64] = DEFAULT_OUTPUT_HOST;
static volatile sig_atomic_t signal_shutdown = 0;
static unsigned long long prediction_cycles = 0;
static unsigned long long missed_releases = 0;
static double last_calculation_ms = 0.0;
static double max_calculation_ms = 0.0;
static double total_calculation_ms = 0.0;
static unsigned long long calculation_count = 0;
static double max_release_lateness_ms = 0.0;
static int run_seconds = DEFAULT_RUN_SECONDS;
static int delay_compensation_enabled = 1;
static int advisory_enabled = 1;
/* Side of Vehicle A's own kerb: -1 = left (left-hand traffic, default),
 * +1 = right (right-hand traffic). Set with V2V_TRAFFIC_SIDE. */
static int kerb_sign = -1;
static double max_advisory_ms = 0.0;
static unsigned long long advisory_count = 0;
/* Outcome of publish_raw_state(), used for receive statistics. */
enum
{
    PUBLISH_ACCEPTED = 0,
    PUBLISH_RESTARTED,
    PUBLISH_OUT_OF_ORDER,
    PUBLISH_FUTURE_TIMESTAMP
};
/* ---------------------------------------------------------
   TIME UTILITIES
   \--------------------------------------------------------- */
static double monotonic_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec +
           (double)ts.tv_nsec / 1.0e9;
}
static unsigned long long monotonic_nanoseconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (unsigned long long)ts.tv_sec * 1000000000ULL
           + (unsigned long long)ts.tv_nsec;
}
static struct timespec add_nanoseconds(
    struct timespec value,
    long long nanoseconds)
{
    long long total;
    total = (long long)value.tv_nsec + nanoseconds;
    value.tv_sec += total / 1000000000LL;
    value.tv_nsec = total % 1000000000LL;
    if (value.tv_nsec < 0)
    {
        value.tv_nsec += 1000000000LL;
        value.tv_sec--;
    }
    return value;
}
/* ---------------------------------------------------------
   SHUTDOWN MANAGEMENT
   \--------------------------------------------------------- */
static void signal_handler(int signal_number)
{
    (void)signal_number;
    signal_shutdown = 1;
}
static int is_shutdown(void)
{
    int value;
    pthread_mutex_lock(&shared_data.mutex);
    value = shared_data.shutdown_requested;
    pthread_mutex_unlock(&shared_data.mutex);
    return value || signal_shutdown;
}
static void request_shutdown(void)
{
    pthread_mutex_lock(&shared_data.mutex);
    shared_data.shutdown_requested = 1;
    pthread_cond_broadcast(&shared_data.state_updated);
    pthread_cond_broadcast(&shared_data.result_updated);
    pthread_mutex_unlock(&shared_data.mutex);
}
static int sleep_until_monotonic(struct timespec deadline)
{
    int rc;
    do
    {
        if (is_shutdown())
            return EINTR;
        rc = clock_nanosleep(
            CLOCK_MONOTONIC,
            TIMER_ABSTIME,
            &deadline,
            NULL);
    } while (rc == EINTR);
    return rc;
}
/* ---------------------------------------------------------
   ANGLE UTILITIES
   \--------------------------------------------------------- */
/*
 * Wrap angle to [-180, 180].
 *
 * Example:
 * Previous heading = 359 degrees
 * Current heading  = 1 degree
 *
 * Difference = +2 degrees, not -358 degrees.
 */
static double wrap_degrees(double angle)
{
    while (angle > 180.0)
        angle -= 360.0;
    while (angle < -180.0)
        angle += 360.0;
    return angle;
}
static double degrees_to_radians(double angle)
{
    return angle * PI / 180.0;
}
/* ---------------------------------------------------------
   PACKET VALIDATION
   \--------------------------------------------------------- */
static int parse_timestamp_packet(
    const char *packet,
    char *vehicle_id,
    size_t vehicle_id_size,
    unsigned long long *sequence,
    double *x,
    double *y,
    double *speed,
    double *heading,
    unsigned long long *generation_ns)
{
    int consumed = 0;
    int fields;
    const char *tail;
    fields = sscanf(
        packet,
        "%31[^,],%llu,%lf,%lf,%lf,%lf,%llu%n",
        vehicle_id,
        sequence,
        x,
        y,
        speed,
        heading,
        generation_ns,
        &consumed);
    if (fields != 7 || consumed <= 0)
        return 0;
    if (strlen(vehicle_id) + 1 > vehicle_id_size)
        return 0;
    tail = packet + consumed;
    while (*tail == ' ' ||
           *tail == '\t' ||
           *tail == '\r' ||
           *tail == '\n')
    {
        tail++;
    }
    if (*tail != '\0')
        return 0;
    if (!isfinite(*x) ||
        !isfinite(*y) ||
        !isfinite(*speed) ||
        !isfinite(*heading))
    {
        return 0;
    }
    if (fabs(*x) > 1000000.0 ||
        fabs(*y) > 1000000.0)
    {
        return 0;
    }
    if (*speed < 0.0 || *speed > 200.0)
        return 0;
    if (*heading < 0.0 || *heading >= 360.0)
        return 0;
    if (*sequence == 0 || *generation_ns == 0)
        return 0;
    return 1;
}
/* ---------------------------------------------------------
   YAW-RATE ESTIMATION
   \--------------------------------------------------------- */
/*
 * Estimate yaw rate from two successive heading samples.
 *
 * yaw_rate = angular_difference / time_difference
 *
 * The time difference uses generation timestamps rather
 * than packet reception timestamps.
 */
static void estimate_yaw_rate(
    VehicleState *state,
    double heading_deg,
    unsigned long long generation_ns)
{
    double heading_difference;
    double dt;
    double yaw_rate;
    state->yaw_rate = 0.0;
    state->yaw_rate_valid = 0;
    if (state->previous_sample_valid)
    {
        if (generation_ns >
            state->previous_generation_time_ns)
        {
            dt = (double)(
                generation_ns -
                state->previous_generation_time_ns
            ) / 1.0e9;
            if (dt >= MIN_SAMPLE_INTERVAL_S &&
                dt <= MAX_SAMPLE_INTERVAL_S)
            {
                heading_difference = wrap_degrees(
                    heading_deg -
                    state->previous_heading_deg
                );
                yaw_rate =
                    degrees_to_radians(heading_difference) / dt;
                /*
                 * Reject physically implausible estimates.
                 * A rejected estimate is treated as zero yaw
                 * until a valid successive sample is available.
                 */
                if (isfinite(yaw_rate) &&
                    fabs(yaw_rate) <= YAW_RATE_MAX_RAD_S)
                {
                    state->yaw_rate = yaw_rate;
                    state->yaw_rate_valid = 1;
                }
            }
        }
    }
    /*
     * Store this sample for the next estimate.
     */
    state->previous_heading_deg = heading_deg;
    state->previous_generation_time_ns = generation_ns;
    state->previous_sample_valid = 1;
}
/* ---------------------------------------------------------
   RAW STATE PUBLICATION
   \--------------------------------------------------------- */
static int publish_raw_state(
    const char *vehicle_id,
    unsigned long long sequence,
    unsigned long long generation_ns,
    double x,
    double y,
    double speed,
    double heading,
    double receive_time_s)
{
    VehicleState *target;
    unsigned long long now_ns;
    double radians;
    int outcome = PUBLISH_ACCEPTED;
    now_ns = monotonic_nanoseconds();
    /* Reject timestamps significantly in the future. */
    if (generation_ns > now_ns + FUTURE_TOLERANCE_NS)
        return PUBLISH_FUTURE_TIMESTAMP;
    radians = degrees_to_radians(heading);
    pthread_mutex_lock(&shared_data.mutex);
    if (strcmp(vehicle_id, VEHICLE_A_ID) == 0)
        target = &shared_data.raw_a;
    else
        target = &shared_data.raw_b;
    /*
     * Sequence check.
     * One sender increases both sequence and generation time, so a
     * reordered or duplicated packet has a lower-or-equal sequence AND an
     * older-or-equal generation time: reject it. A lower sequence with a
     * NEWER generation time means the sender restarted its counter (for
     * example a MATLAB scenario reset): accept it as a new stream and
     * discard the old heading sample so no yaw rate spans the restart.
     */
    if (target->valid && sequence <= target->sequence)
    {
        if (generation_ns <= target->generation_time_ns)
        {
            pthread_mutex_unlock(&shared_data.mutex);
            return PUBLISH_OUT_OF_ORDER;
        }
        target->previous_sample_valid = 0;
        outcome = PUBLISH_RESTARTED;
    }
    /*
     * Estimate yaw rate before replacing the previous
     * heading and timestamp.
     */
    estimate_yaw_rate(
        target,
        heading,
        generation_ns
    );
    target->valid = 1;
    target->sequence = sequence;
    target->generation_time_ns = generation_ns;
    target->receive_time_s = receive_time_s;
    target->x = x;
    target->y = y;
    target->speed = speed;
    target->heading_deg = heading;
    target->vx = speed * cos(radians);
    target->vy = speed * sin(radians);
    pthread_cond_signal(&shared_data.state_updated);
    pthread_mutex_unlock(&shared_data.mutex);
    return outcome;
}
/* ---------------------------------------------------------
   COMMUNICATION THREAD
   \--------------------------------------------------------- */
/*
 * MATLAB/QNX monotonic-clock handshake. A request is
 * TIME_SYNC,nonce,matlab_t1_ns. The reply echoes nonce and t1, and carries
 * QNX receive and transmit CLOCK_MONOTONIC nanoseconds. Vehicle-state packet
 * format is unchanged. This exchange runs on the existing UDP input socket.
 */
static int handle_time_sync_request(
    int socket_fd,
    const char *packet,
    const struct sockaddr_in *sender,
    socklen_t sender_length)
{
    unsigned long long nonce;
    unsigned long long matlab_t1_ns;
    unsigned long long qnx_t2_ns;
    unsigned long long qnx_t3_ns;
    char reply[160];
    int consumed = 0;
    int fields;
    const char *tail;
    if (strncmp(packet, "TIME_SYNC,", 10) != 0)
        return 0;
    fields = sscanf(packet, "TIME_SYNC,%llu,%llu%n",
                    &nonce, &matlab_t1_ns, &consumed);
    if (fields != 2 || consumed <= 0)
        return 1;
    tail = packet + consumed;
    while (*tail == ' ' || *tail == '\t' || *tail == '\r' || *tail == '\n')
        tail++;
    if (*tail != '\0')
        return 1;
    qnx_t2_ns = monotonic_nanoseconds();
    qnx_t3_ns = monotonic_nanoseconds();
    (void)snprintf(reply, sizeof(reply),
                   "TIME_SYNC_REPLY,%llu,%llu,%llu,%llu",
                   nonce, matlab_t1_ns, qnx_t2_ns, qnx_t3_ns);
    (void)sendto(socket_fd, reply, strlen(reply), 0,
                 (const struct sockaddr *)sender, sender_length);
    return 1;
}
static void *communication_thread(void *argument)
{
    int socket_fd;
    struct sockaddr_in local_address;
    struct sockaddr_in sender_address;
    socklen_t sender_length;
    struct timeval timeout;
    char buffer[BUFFER_SIZE];
    unsigned long long received_a = 0;
    unsigned long long received_b = 0;
    unsigned long long rejected = 0;
    unsigned long long out_of_order = 0;
    unsigned long long oversized = 0;
    unsigned long long future_timestamp = 0;
    unsigned long long restarts = 0;
    (void)argument;
    socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd < 0)
    {
        perror("[COMM] socket");
        request_shutdown();
        return NULL;
    }
    memset(&timeout, 0, sizeof(timeout));
    timeout.tv_usec = RECEIVE_TIMEOUT_MS * 1000;
    if (setsockopt(
        socket_fd,
        SOL_SOCKET,
        SO_RCVTIMEO,
        &timeout,
        sizeof(timeout)) < 0)
    {
        perror("[COMM] SO_RCVTIMEO");
        close(socket_fd);
        request_shutdown();
        return NULL;
    }
    memset(&local_address, 0, sizeof(local_address));
    local_address.sin_family = AF_INET;
    local_address.sin_addr.s_addr = htonl(INADDR_ANY);
    local_address.sin_port = htons(INPUT_PORT);
    if (bind(
        socket_fd,
        (struct sockaddr *)&local_address,
        sizeof(local_address)) < 0)
    {
        perror("[COMM] bind");
        close(socket_fd);
        request_shutdown();
        return NULL;
    }
    printf("[COMM] Listening on UDP port %d\n", INPUT_PORT);
    while (!is_shutdown())
    {
        int bytes_received;
        char vehicle_id[32];
        unsigned long long sequence;
        unsigned long long generation_ns;
        double x, y, speed, heading;
        double receive_time;
        int outcome;
        memset(buffer, 0, sizeof(buffer));
        sender_length = sizeof(sender_address);
        bytes_received = (int)recvfrom(
            socket_fd,
            buffer,
            sizeof(buffer) - 1,
            0,
            (struct sockaddr *)&sender_address,
            &sender_length
        );
        if (bytes_received < 0)
        {
            if (errno == EWOULDBLOCK ||
                errno == EAGAIN ||
                errno == EINTR)
            {
                continue;
            }
            perror("[COMM] recvfrom");
            continue;
        }
        if (bytes_received == 0)
            continue;
        if (bytes_received >= (int)sizeof(buffer) - 1)
        {
            oversized++;
            continue;
        }
        buffer[bytes_received] = '\0';
        /* Consume clock-sync traffic before the vehicle-state parser. */
        if (handle_time_sync_request(
                socket_fd,
                buffer,
                &sender_address,
                sender_length))
        {
            continue;
        }
        if (!parse_timestamp_packet(
            buffer,
            vehicle_id,
            sizeof(vehicle_id),
            &sequence,
            &x,
            &y,
            &speed,
            &heading,
            &generation_ns))
        {
            rejected++;
            continue;
        }
        if (strcmp(vehicle_id, VEHICLE_A_ID) != 0 &&
            strcmp(vehicle_id, VEHICLE_B_ID) != 0)
        {
            rejected++;
            continue;
        }
        receive_time = monotonic_seconds();
        outcome = publish_raw_state(
            vehicle_id,
            sequence,
            generation_ns,
            x,
            y,
            speed,
            heading,
            receive_time
        );
        if (outcome == PUBLISH_OUT_OF_ORDER)
        {
            out_of_order++;
            continue;
        }
        if (outcome == PUBLISH_FUTURE_TIMESTAMP)
        {
            future_timestamp++;
            continue;
        }
        if (outcome == PUBLISH_RESTARTED)
        {
            restarts++;
            printf("[COMM] %s sequence restarted at %llu "
                   "(sender reset); accepted as a new stream\n",
                   vehicle_id, sequence);
        }
        if (strcmp(vehicle_id, VEHICLE_A_ID) == 0)
            received_a++;
        else
            received_b++;
    }
    close(socket_fd);
    printf("\n[COMM] Communication statistics\n");
    printf("[COMM] Vehicle A accepted: %llu\n", received_a);
    printf("[COMM] Vehicle B accepted: %llu\n", received_b);
    printf("[COMM] Malformed/unknown : %llu\n", rejected);
    printf("[COMM] Oversized         : %llu\n", oversized);
    printf("[COMM] Out-of-order      : %llu\n", out_of_order);
    printf("[COMM] Future timestamp  : %llu\n", future_timestamp);
    printf("[COMM] Sender restarts   : %llu\n", restarts);
    printf("[COMM] Communication thread stopped\n");
    return NULL;
}
/* ---------------------------------------------------------
   STATE ESTIMATION THREAD
   \--------------------------------------------------------- */
static void *state_estimation_thread(void *argument)
{
    unsigned long long last_generation_a = 0;
    unsigned long long last_generation_b = 0;
    (void)argument;
    printf("[EST] CTRV state-estimation thread started\n");
    while (!is_shutdown())
    {
        pthread_mutex_lock(&shared_data.mutex);
        /*
         * Wake on a new generation timestamp rather than a new sequence:
         * after a sender restart a sequence number can repeat, but the
         * generation time is always newer.
         */
        while (!shared_data.shutdown_requested &&
               !signal_shutdown &&
               shared_data.raw_a.generation_time_ns == last_generation_a &&
               shared_data.raw_b.generation_time_ns == last_generation_b)
        {
            pthread_cond_wait(
                &shared_data.state_updated,
                &shared_data.mutex
            );
        }
        if (shared_data.shutdown_requested || signal_shutdown)
        {
            pthread_mutex_unlock(&shared_data.mutex);
            break;
        }
        if (shared_data.raw_a.valid)
        {
            shared_data.estimated_a = shared_data.raw_a;
            last_generation_a = shared_data.raw_a.generation_time_ns;
        }
        if (shared_data.raw_b.valid)
        {
            shared_data.estimated_b = shared_data.raw_b;
            last_generation_b = shared_data.raw_b.generation_time_ns;
        }
        pthread_mutex_unlock(&shared_data.mutex);
    }
    printf("[EST] State-estimation thread stopped\n");
    return NULL;
}
/* ---------------------------------------------------------
   CTRV POSITION PREDICTION
   \--------------------------------------------------------- */
/*
 * Predict vehicle position after time t using CTRV.
 *
 * If yaw rate is unavailable or approximately zero,
 * use the straight-line limit of the CTRV model.
 */
static void predict_ctrv_position(
    const VehicleState *vehicle,
    double t,
    double *predicted_x,
    double *predicted_y)
{
    double heading;
    double yaw_rate;
    heading = degrees_to_radians(vehicle->heading_deg);
    yaw_rate = vehicle->yaw_rate_valid
               ? vehicle->yaw_rate
               : 0.0;
    if (fabs(yaw_rate) < SMALL_YAW_RATE)
    {
        *predicted_x =
            vehicle->x +
            vehicle->speed * cos(heading) * t;
        *predicted_y =
            vehicle->y +
            vehicle->speed * sin(heading) * t;
    }
    else
    {
        double future_heading;
        future_heading = heading + yaw_rate * t;
        *predicted_x =
            vehicle->x +
            (vehicle->speed / yaw_rate) *
            (sin(future_heading) - sin(heading));
        *predicted_y =
            vehicle->y -
            (vehicle->speed / yaw_rate) *
            (cos(future_heading) - cos(heading));
    }
}
/* ---------------------------------------------------------
   CTRV PREDICTION DIAGNOSTIC OUTPUT
   Packet format:
   CTRV_PRED,cycle,now_ns,horizon_s,
   seqA,genA_ns,ageA_s,xA_m,yA_m,
   seqB,genB_ns,ageB_s,xB_m,yB_m
   --------------------------------------------------------- */
static void send_prediction_diagnostics(
    int socket_fd,
    const struct sockaddr_in *destination,
    const VehicleState *a,
    const VehicleState *b,
    double age_a,
    double age_b,
    unsigned long long now_ns,
    unsigned long long cycle)
{
    static const double horizons[3] = {1.0, 2.0, 5.0};
    char message[512];
    int i;
    if (socket_fd < 0 || destination == NULL || a == NULL || b == NULL)
        return;
    for (i = 0; i < 3; ++i)
    {
        double ax, ay, bx, by;
        int length;
        predict_ctrv_position(a, age_a + horizons[i], &ax, &ay);
        predict_ctrv_position(b, age_b + horizons[i], &bx, &by);
        length = snprintf(
            message, sizeof(message),
            "CTRV_PRED,%llu,%llu,%.3f,"
            "%llu,%llu,%.6f,%.6f,%.6f,"
            "%llu,%llu,%.6f,%.6f,%.6f",
            cycle, now_ns, horizons[i],
            a->sequence, a->generation_time_ns, age_a, ax, ay,
            b->sequence, b->generation_time_ns, age_b, bx, by);
        if (length > 0 && (size_t)length < sizeof(message))
            (void)sendto(socket_fd, message, (size_t)length, 0,
                         (const struct sockaddr *)destination,
                         sizeof(*destination));
    }
}
/* ---------------------------------------------------------
   RELATIVE DISTANCE CALCULATION
   \--------------------------------------------------------- */
/*
 * Both vehicle states are expressed at the same current
 * reference time after compensating for their message ages.
 *
 * future_t is measured from that current reference time.
 */
static double calculate_distance_at_time(
    const VehicleState *a,
    const VehicleState *b,
    double age_a,
    double age_b,
    double future_t)
{
    double ax, ay;
    double bx, by;
    double dx, dy;
    predict_ctrv_position(
        a,
        age_a + future_t,
        &ax,
        &ay
    );
    predict_ctrv_position(
        b,
        age_b + future_t,
        &bx,
        &by
    );
    dx = ax - bx;
    dy = ay - by;
    return sqrt(dx * dx + dy * dy);
}
/* ---------------------------------------------------------
   MINIMUM-DISTANCE SEARCH
   \--------------------------------------------------------- */
/*
 * Search the complete prediction horizon using fixed
 * time steps. Refine the best sampled interval using
 * golden-section search.
 *
 * This is a numerical trajectory comparison, not an
 * analytical CV CPA calculation.
 */
static double refine_minimum_distance(
    const VehicleState *a,
    const VehicleState *b,
    double age_a,
    double age_b,
    double left,
    double right,
    double *best_time)
{
    const double golden_ratio = 0.6180339887498948482;
    double x1, x2;
    double f1, f2;
    int iteration;
    x1 = right - golden_ratio * (right - left);
    x2 = left + golden_ratio * (right - left);
    f1 = calculate_distance_at_time(
        a, b, age_a, age_b, x1
    );
    f2 = calculate_distance_at_time(
        a, b, age_a, age_b, x2
    );
    for (iteration = 0; iteration < 30; iteration++)
    {
        if (f1 > f2)
        {
            left = x1;
            x1 = x2;
            f1 = f2;
            x2 = left + golden_ratio * (right - left);
            f2 = calculate_distance_at_time(
                a, b, age_a, age_b, x2
            );
        }
        else
        {
            right = x2;
            x2 = x1;
            f2 = f1;
            x1 = right - golden_ratio * (right - left);
            f1 = calculate_distance_at_time(
                a, b, age_a, age_b, x1
            );
        }
    }
    *best_time = 0.5 * (left + right);
    return calculate_distance_at_time(
        a, b, age_a, age_b, *best_time
    );
}
/* ---------------------------------------------------------
   CTRV COLLISION PREDICTION
   \--------------------------------------------------------- */
static void calculate_ctrv_collision(
    const VehicleState *a,
    const VehicleState *b,
    double age_a,
    double age_b,
    CollisionResult *result)
{
    double t;
    double distance;
    double best_distance;
    double best_time;
    double best_sample_time;
    double left;
    double right;
    double refined_distance;
    double refined_time;
    int number_of_steps;
    int i;
    best_distance = 1.0e100;
    best_time = 0.0;
    best_sample_time = 0.0;
    number_of_steps =
        (int)(PREDICTION_HORIZON_S / TRAJECTORY_STEP_S);
    /*
     * Include t = 0 and the final horizon sample.
     */
    for (i = 0; i <= number_of_steps; i++)
    {
        t = i * TRAJECTORY_STEP_S;
        if (t > PREDICTION_HORIZON_S)
            t = PREDICTION_HORIZON_S;
        distance = calculate_distance_at_time(
            a,
            b,
            age_a,
            age_b,
            t
        );
        if (distance < best_distance)
        {
            best_distance = distance;
            best_time = t;
            best_sample_time = t;
        }
    }
    /*
     * Refine the local interval around the best sample.
     */
    left = best_sample_time - TRAJECTORY_STEP_S;
    right = best_sample_time + TRAJECTORY_STEP_S;
    if (left < 0.0)
        left = 0.0;
    if (right > PREDICTION_HORIZON_S)
        right = PREDICTION_HORIZON_S;
    if (right > left)
    {
        refined_distance = refine_minimum_distance(
            a,
            b,
            age_a,
            age_b,
            left,
            right,
            &refined_time
        );
        if (refined_distance < best_distance)
        {
            best_distance = refined_distance;
            best_time = refined_time;
        }
    }
    result->min_distance = best_distance;
    result->ttc = best_time;
    result->collision_detected =
        (best_distance <= COLLISION_DISTANCE_M) ? 1 : 0;
    result->valid = 1;
    result->stale = 0;
    result->age_a = age_a;
    result->age_b = age_b;
}
/* ---------------------------------------------------------
   SAFETY-PATH ADVISORY (VEHICLE A)
   \--------------------------------------------------------- */
/*
 * Candidate manoeuvres for Vehicle A, cheapest first. Mirrors the MATLAB
 * offline planner's kerb-side library without the opposite-side shift
 * (no road map here, so QNX cannot check that side) and with the kerb
 * shift capped at 2.2 m. lat_shift_m is a magnitude towards the kerb;
 * plan_safety_advisory() applies the traffic-side sign.
 */
typedef struct
{
    const char *direction;
    double lat_shift_m;       /* magnitude towards A's kerb (signed when planned) */
    double decel_mps2;
    double shift_duration_s;
    double effort;            /* tie-breaker: lower = gentler */
} AdvisoryCandidate;

static const AdvisoryCandidate advisory_candidates[] =
{
    {"BRAKE", 0.0, 3.5, 1.8, 1.0},
    {"KERB",  1.5, 2.0, 2.0, 1.5},
    {"KERB",  2.2, 2.8, 1.8, 2.2},
    {"KERB",  2.2, 4.0, 1.6, 3.0},
    {"KERB",  2.2, 5.5, 1.4, 4.0}
};
#define ADVISORY_CANDIDATE_COUNT \
    (sizeof(advisory_candidates) / sizeof(advisory_candidates[0]))

/*
 * Position of Vehicle A at time t (from now) if the driver follows the
 * candidate. A keeps its current path curvature (kappa = yaw rate /
 * speed) so braking stays on the same arc. After the reaction time it
 * brakes at decel_mps2 and moves sideways by a quintic smooth step
 * (10 s^3 - 15 s^4 + 6 s^5) over shift_duration_s, measured along the
 * right-hand normal of the local heading. Also returns the lateral
 * acceleration demand (path curvature + lane-change term).
 */
static void advisory_position(
    const VehicleState *a,
    double age_a,
    const AdvisoryCandidate *c,
    double t,
    double *x,
    double *y,
    double *lateral_accel)
{
    double x0, y0, heading0, yaw_rate, kappa, v, s, v_now, theta;
    double xa, ya, tau, smooth, offset, offset_accel;
    double tr = ADVISORY_REACTION_S;
    yaw_rate = a->yaw_rate_valid ? a->yaw_rate : 0.0;
    v = a->speed;
    /* Start from the state propagated to "now" by the prediction age. */
    predict_ctrv_position(a, age_a, &x0, &y0);
    heading0 = degrees_to_radians(a->heading_deg) + yaw_rate * age_a;
    kappa = (v > 0.5) ? yaw_rate / v : 0.0;
    /* Distance travelled and speed at t. */
    if (t <= tr || c->decel_mps2 <= 0.0)
    {
        s = v * t;
        v_now = v;
    }
    else
    {
        double tm = t - tr;
        double t_stop = v / c->decel_mps2;
        if (tm < t_stop)
        {
            s = v * tr + v * tm - 0.5 * c->decel_mps2 * tm * tm;
            v_now = v - c->decel_mps2 * tm;
        }
        else
        {
            s = v * tr + v * v / (2.0 * c->decel_mps2);
            v_now = 0.0;
        }
    }
    /* Point on the constant-curvature path. */
    theta = heading0 + kappa * s;
    if (fabs(kappa) < 1.0e-6)
    {
        xa = x0 + s * cos(heading0);
        ya = y0 + s * sin(heading0);
    }
    else
    {
        xa = x0 + (sin(theta) - sin(heading0)) / kappa;
        ya = y0 - (cos(theta) - cos(heading0)) / kappa;
    }
    /* Lateral shift along the right-hand normal (sin theta, -cos theta). */
    offset = 0.0;
    offset_accel = 0.0;
    if (t > tr && c->lat_shift_m != 0.0)
    {
        tau = (t - tr) / c->shift_duration_s;
        if (tau > 1.0)
            tau = 1.0;
        smooth = tau * tau * tau * (10.0 - 15.0 * tau + 6.0 * tau * tau);
        offset = c->lat_shift_m * smooth;
        if (tau < 1.0)
        {
            offset_accel = c->lat_shift_m *
                (60.0 * tau - 180.0 * tau * tau + 120.0 * tau * tau * tau) /
                (c->shift_duration_s * c->shift_duration_s);
        }
    }
    *x = xa + offset * sin(theta);
    *y = ya - offset * cos(theta);
    *lateral_accel = v_now * v_now * fabs(kappa) + fabs(offset_accel);
}

/*
 * Evaluate every candidate against Vehicle B's CTRV prediction (B is
 * assumed not to react) over the prediction horizon and store the
 * lowest-risk one in result. Risk scoring follows the MATLAB planner:
 * body contact dominates, then separation below the 4 m threshold, then
 * manoeuvre effort. Candidates over the lateral-acceleration limit are
 * skipped. The best candidate is reported even if it cannot keep body
 * clearance (advisory_body_clearance_m <= 0 then).
 *
 * *previous_choice holds the candidate sent last cycle (-1 = none). It is
 * kept unless another candidate scores better by ADVISORY_HYSTERESIS,
 * so near-equal candidates do not alternate every 50 ms.
 */
static void plan_safety_advisory(
    const VehicleState *a,
    const VehicleState *b,
    double age_a,
    double age_b,
    int *previous_choice,
    CollisionResult *result)
{
    double best_score = 1.0e100;
    int best = -1;
    double best_min_distance = 0.0;
    double scores[ADVISORY_CANDIDATE_COUNT];
    double min_distances[ADVISORY_CANDIDATE_COUNT];
    size_t i;
    int steps = (int)(PREDICTION_HORIZON_S / ADVISORY_STEP_S + 0.5);
    result->advisory_valid = 0;
    for (i = 0; i < ADVISORY_CANDIDATE_COUNT; i++)
        scores[i] = 1.0e100;
    for (i = 0; i < ADVISORY_CANDIDATE_COUNT; i++)
    {
        AdvisoryCandidate signed_candidate = advisory_candidates[i];
        const AdvisoryCandidate *c = &signed_candidate;
        double min_distance = 1.0e100;
        double max_lateral_accel = 0.0;
        double body_clearance, risk, score;
        int k;
        signed_candidate.lat_shift_m =
            (double)kerb_sign * advisory_candidates[i].lat_shift_m;
        for (k = 0; k <= steps; k++)
        {
            double t = k * ADVISORY_STEP_S;
            double ax, ay, bx, by, lateral_accel, d;
            advisory_position(a, age_a, c, t, &ax, &ay, &lateral_accel);
            predict_ctrv_position(b, age_b + t, &bx, &by);
            d = sqrt((ax - bx) * (ax - bx) + (ay - by) * (ay - by));
            if (d < min_distance)
                min_distance = d;
            if (lateral_accel > max_lateral_accel)
                max_lateral_accel = lateral_accel;
        }
        if (max_lateral_accel > ADVISORY_MAX_LAT_ACCEL)
            continue;
        body_clearance = min_distance - ADVISORY_BODY_CLEAR_M;
        if (body_clearance <= 0.0)
            risk = 1000.0 + 200.0 * fabs(body_clearance);
        else if (min_distance < COLLISION_DISTANCE_M)
            risk = 40.0 * (COLLISION_DISTANCE_M - min_distance);
        else
            risk = 0.0;
        score = risk + c->effort;
        scores[i] = score;
        min_distances[i] = min_distance;
        if (score < best_score)
        {
            best_score = score;
            best = (int)i;
            best_min_distance = min_distance;
        }
    }
    if (best < 0)
    {
        *previous_choice = -1;
        return;
    }
    if (*previous_choice >= 0 &&
        *previous_choice < (int)ADVISORY_CANDIDATE_COUNT &&
        scores[*previous_choice] < 1.0e99 &&
        scores[*previous_choice] <= best_score + ADVISORY_HYSTERESIS)
    {
        best = *previous_choice;
        best_min_distance = min_distances[best];
    }
    *previous_choice = best;
    result->advisory_valid = 1;
    if (advisory_candidates[best].lat_shift_m == 0.0)
        (void)snprintf(result->advisory_direction,
                       sizeof(result->advisory_direction), "BRAKE");
    else
        (void)snprintf(result->advisory_direction,
                       sizeof(result->advisory_direction), "%s",
                       kerb_sign < 0 ? "LEFT" : "RIGHT");
    /* (brake-only stays +0.0, not -0.0) */
    result->advisory_lat_shift_m =
        (advisory_candidates[best].lat_shift_m == 0.0)
            ? 0.0
            : (double)kerb_sign * advisory_candidates[best].lat_shift_m;
    result->advisory_decel_mps2 = advisory_candidates[best].decel_mps2;
    result->advisory_min_distance_m = best_min_distance;
    result->advisory_body_clearance_m =
        best_min_distance - ADVISORY_BODY_CLEAR_M;
}

/* ---------------------------------------------------------
   PREDICTION AGE
   \--------------------------------------------------------- */
/*
 * Age used to propagate a state to "now" before searching the horizon.
 *
 * Generation age (QNX now - generation_time_ns) covers the whole latency
 * from state creation to now, including network and channel delay. The
 * generation timestamp is in the QNX clock domain through the MATLAB
 * TIME_SYNC mapping, so it is only trusted when it is plausible:
 *   - not later than now (small future values are treated as receive age);
 *   - never smaller than the QNX-local receive age, which is a hard lower
 *     bound on the true age;
 *   - capped at MAX_COMPENSATION_S to limit extrapolation if the clock
 *     mapping is badly wrong.
 */
static double prediction_age(
    const VehicleState *state,
    double receive_age_s,
    unsigned long long now_ns)
{
    double generation_age_s;
    if (!delay_compensation_enabled ||
        state->generation_time_ns == 0 ||
        state->generation_time_ns > now_ns)
    {
        return receive_age_s;
    }
    generation_age_s =
        (double)(now_ns - state->generation_time_ns) / 1.0e9;
    if (!isfinite(generation_age_s) || generation_age_s < receive_age_s)
        generation_age_s = receive_age_s;
    if (generation_age_s > MAX_COMPENSATION_S)
        generation_age_s = MAX_COMPENSATION_S;
    return generation_age_s;
}
/* ---------------------------------------------------------
   COLLISION PREDICTION THREAD
   \--------------------------------------------------------- */
static void *collision_prediction_thread(void *argument)
{
    struct timespec next_release;
    int diagnostic_socket_fd;
    struct sockaddr_in diagnostic_destination;
    unsigned long long cycle = 0;
    int previous_advisory_choice = -1;   /* advisory hysteresis state */
    (void)argument;
    diagnostic_socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (diagnostic_socket_fd >= 0)
    {
        int flags = fcntl(diagnostic_socket_fd, F_GETFL, 0);
        if (flags < 0 ||
            fcntl(diagnostic_socket_fd, F_SETFL, flags | O_NONBLOCK) < 0)
        {
            close(diagnostic_socket_fd);
            diagnostic_socket_fd = -1;
            fprintf(stderr,
                    "[PRED] Diagnostics disabled: nonblocking mode failed\n");
        }
    }
    memset(&diagnostic_destination, 0, sizeof(diagnostic_destination));
    diagnostic_destination.sin_family = AF_INET;
    diagnostic_destination.sin_port = htons(DIAGNOSTIC_PORT);
    if (diagnostic_socket_fd >= 0 &&
        inet_aton(output_host, &diagnostic_destination.sin_addr) == 0)
    {
        close(diagnostic_socket_fd);
        diagnostic_socket_fd = -1;
    }
    if (diagnostic_socket_fd < 0)
        fprintf(stderr, "[PRED] Diagnostic UDP disabled; socket setup failed\n");
    else
        printf("[PRED] Prediction diagnostics: %s:%d\n", output_host, DIAGNOSTIC_PORT);
    clock_gettime(CLOCK_MONOTONIC, &next_release);
    next_release = add_nanoseconds(
        next_release,
        PREDICTION_PERIOD_NS
    );
    printf("[PRED] CTRV trajectory prediction started at 20 Hz\n");
    while (!is_shutdown())
    {
        VehicleState a, b;
        CollisionResult result;
        unsigned long long now_ns;
        double age_a, age_b;
        double start_ms, finish_ms;
        int have_a, have_b;
        struct timespec deadline;
        if (sleep_until_monotonic(next_release) != 0)
            break;
        /* Release lateness: wake-up time minus scheduled release. */
        {
            struct timespec woke;
            double lateness_ms;
            clock_gettime(CLOCK_MONOTONIC, &woke);
            lateness_ms =
                (double)(woke.tv_sec - next_release.tv_sec) * 1000.0 +
                (double)(woke.tv_nsec - next_release.tv_nsec) / 1.0e6;
            if (lateness_ms > max_release_lateness_ms)
                max_release_lateness_ms = lateness_ms;
        }
        deadline = add_nanoseconds(
            next_release,
            PREDICTION_PERIOD_NS
        );
        pthread_mutex_lock(&shared_data.mutex);
        a = shared_data.estimated_a;
        b = shared_data.estimated_b;
        pthread_mutex_unlock(&shared_data.mutex);
        now_ns = monotonic_nanoseconds();
        have_a = a.valid;
        have_b = b.valid;
        memset(&result, 0, sizeof(result));
        result.cycle = ++cycle;
        /*
         * Calculate packet age using QNX's local monotonic clock.
         *
         * This avoids directly comparing timestamps from different
         * machines for the communication freshness timeout.
         */

        {
            double now_s = monotonic_seconds();

            /* Vehicle A packet age */
            if (have_a)
            {
                age_a = now_s - a.receive_time_s;

                if (age_a < 0.0)
                    age_a = 0.0;
            }
            else
            {
                age_a = NAN;
            }

            /* Vehicle B packet age */
            if (have_b)
            {
                age_b = now_s - b.receive_time_s;

                if (age_b < 0.0)
                    age_b = 0.0;
            }
            else
            {
                age_b = NAN;
            }
        }
        /*
         * Reject missing or stale vehicle states.
         */
        if (!have_a || !have_b ||
            age_a > MESSAGE_TIMEOUT_S ||
            age_b > MESSAGE_TIMEOUT_S)
        {
            result.valid = 0;
            result.stale = 1;
            result.collision_detected = 0;
            result.min_distance = NAN;
            result.ttc = NAN;
            result.age_a = age_a;
            result.age_b = age_b;
        }
        else
        {
            /*
             * Freshness above used receive age. Prediction uses the
             * generation-time age so channel delay is compensated.
             */
            double prediction_age_a = prediction_age(&a, age_a, now_ns);
            double prediction_age_b = prediction_age(&b, age_b, now_ns);
            start_ms = monotonic_seconds() * 1000.0;
            calculate_ctrv_collision(
                &a,
                &b,
                prediction_age_a,
                prediction_age_b,
                &result
            );
            finish_ms = monotonic_seconds() * 1000.0;
            last_calculation_ms = finish_ms - start_ms;
            if (last_calculation_ms > max_calculation_ms)
                max_calculation_ms = last_calculation_ms;
            total_calculation_ms += last_calculation_ms;
            calculation_count++;
            /* Safety-path advisory, only while a collision is predicted. */
            if (!result.collision_detected)
                previous_advisory_choice = -1;
            if (advisory_enabled && result.collision_detected)
            {
                double advisory_start_ms = monotonic_seconds() * 1000.0;
                double advisory_ms;
                plan_safety_advisory(
                    &a,
                    &b,
                    prediction_age_a,
                    prediction_age_b,
                    &previous_advisory_choice,
                    &result
                );
                advisory_ms =
                    monotonic_seconds() * 1000.0 - advisory_start_ms;
                if (advisory_ms > max_advisory_ms)
                    max_advisory_ms = advisory_ms;
                advisory_count++;
            }
            send_prediction_diagnostics(
                diagnostic_socket_fd,
                &diagnostic_destination,
                &a,
                &b,
                prediction_age_a,
                prediction_age_b,
                now_ns,
                cycle
            );
        }
        pthread_mutex_lock(&shared_data.mutex);
        shared_data.result = result;
        shared_data.result_generation++;
        pthread_cond_signal(&shared_data.result_updated);
        pthread_mutex_unlock(&shared_data.mutex);
        prediction_cycles = cycle;
        next_release = deadline;
        /*
         * Skip missed releases rather than executing
         * multiple immediate catch-up cycles.
         */
        {
            struct timespec current;
            clock_gettime(CLOCK_MONOTONIC, &current);
            if (current.tv_sec > next_release.tv_sec ||
                (current.tv_sec == next_release.tv_sec &&
                 current.tv_nsec >= next_release.tv_nsec))
            {
                do
                {
                    next_release = add_nanoseconds(
                        next_release,
                        PREDICTION_PERIOD_NS
                    );
                    missed_releases++;
                    clock_gettime(CLOCK_MONOTONIC, &current);
                } while (
                    current.tv_sec > next_release.tv_sec ||
                    (current.tv_sec == next_release.tv_sec &&
                     current.tv_nsec >= next_release.tv_nsec)
                );
            }
        }
    }
    printf(
        "[PRED] Prediction stopped; cycles=%llu missed=%llu\n",
        cycle,
        missed_releases
    );
    if (diagnostic_socket_fd >= 0)
        close(diagnostic_socket_fd);
    return NULL;
}
/* ---------------------------------------------------------
   WARNING UDP OUTPUT
   \--------------------------------------------------------- */
static int send_warning_packet(
    int socket_fd,
    const struct sockaddr_in *destination,
    const char *status,
    const CollisionResult *result)
{
    char message[256];
    if (strcmp(status, "STALE") == 0)
    {
        snprintf(
            message,
            sizeof(message),
            "V2V_WARNING,VEHICLE_A,VEHICLE_B,STALE,"
            "nan,nan,%.3f,%.3f",
            result->age_a,
            result->age_b
        );
    }
    else
    {
        snprintf(
            message,
            sizeof(message),
            "V2V_WARNING,VEHICLE_A,VEHICLE_B,%s,"
            "%.3f,%.3f,%.3f,%.3f",
            status,
            result->min_distance,
            result->ttc,
            result->age_a,
            result->age_b
        );
    }
    if (sendto(
        socket_fd,
        message,
        strlen(message),
        0,
        (const struct sockaddr *)destination,
        sizeof(*destination)) < 0)
    {
        perror("[WARN] sendto");
        return -1;
    }
    return 0;
}
/*
 * V2V_SAFETY_PATH,VEHICLE_A,<BRAKE|RIGHT>,<lat_shift_m>,<decel_mps2>,<safe_min_dist_m>
 * Six fields, as parsed by MATLAB QNXUdpBridge on the warning port.
 */
static int send_safety_path_packet(
    int socket_fd,
    const struct sockaddr_in *destination,
    const CollisionResult *result)
{
    char message[160];
    int length;
    length = snprintf(
        message,
        sizeof(message),
        "V2V_SAFETY_PATH,VEHICLE_A,%s,%.3f,%.3f,%.3f",
        result->advisory_direction,
        result->advisory_lat_shift_m,
        result->advisory_decel_mps2,
        result->advisory_min_distance_m
    );
    if (length <= 0 || (size_t)length >= sizeof(message))
        return -1;
    if (sendto(
        socket_fd,
        message,
        (size_t)length,
        0,
        (const struct sockaddr *)destination,
        sizeof(*destination)) < 0)
    {
        perror("[WARN] sendto safety path");
        return -1;
    }
    return 0;
}
/* ---------------------------------------------------------
   WARNING MANAGEMENT THREAD
   \--------------------------------------------------------- */
static void *warning_management_thread(void *argument)
{
    int socket_fd;
    struct sockaddr_in destination;
    unsigned long long last_generation = 0;
    char previous_status[16] = "";
    char previous_advisory[64] = "";
    (void)argument;
    socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd < 0)
    {
        perror("[WARN] socket");
        return NULL;
    }
    memset(&destination, 0, sizeof(destination));
    destination.sin_family = AF_INET;
    destination.sin_port = htons(OUTPUT_PORT);
    if (inet_aton(
        output_host,
        &destination.sin_addr) == 0)
    {
        fprintf(stderr, "[WARN] Invalid output host\n");
        close(socket_fd);
        return NULL;
    }
    printf(
        "[WARN] Warning manager started; output %s:%d\n",
        output_host,
        OUTPUT_PORT
    );
    while (!is_shutdown())
    {
        CollisionResult result;
        char status[16];
        pthread_mutex_lock(&shared_data.mutex);
        while (!shared_data.shutdown_requested &&
               !signal_shutdown &&
               shared_data.result_generation == last_generation)
        {
            pthread_cond_wait(
                &shared_data.result_updated,
                &shared_data.mutex
            );
        }
        if (shared_data.shutdown_requested || signal_shutdown)
        {
            pthread_mutex_unlock(&shared_data.mutex);
            break;
        }
        result = shared_data.result;
        last_generation = shared_data.result_generation;
        pthread_mutex_unlock(&shared_data.mutex);
        if (!result.valid || result.stale)
        {
            strcpy(status, "STALE");
        }
        else if (result.collision_detected)
        {
            strcpy(status, "HIGH");
        }
        else
        {
            strcpy(status, "CLEAR");
        }
        if (strcmp(status, previous_status) != 0)
        {
            if (strcmp(status, "STALE") == 0)
            {
                printf(
                    "[WARN] STALE: message age "
                    "A=%.3f s, B=%.3f s\n",
                    result.age_a,
                    result.age_b
                );
            }
            else
            {
                printf(
                    "[WARN] %s: CTRV predicted separation "
                    "%.2f m at %.2f s "
                    "(ages A=%.3f s, B=%.3f s)\n",
                    status,
                    result.min_distance,
                    result.ttc,
                    result.age_a,
                    result.age_b
                );
            }
            strcpy(previous_status, status);
        }
        (void)send_warning_packet(
            socket_fd,
            &destination,
            status,
            &result
        );
        /* The advisory follows its HIGH warning in the same cycle. */
        if (strcmp(status, "HIGH") == 0 && result.advisory_valid)
        {
            char advisory_text[64];
            (void)snprintf(advisory_text, sizeof(advisory_text),
                           "%s %.1f m, %.1f m/s2",
                           result.advisory_direction,
                           result.advisory_lat_shift_m,
                           result.advisory_decel_mps2);
            if (strcmp(advisory_text, previous_advisory) != 0)
            {
                printf("[WARN] ADVISORY for A: %s -> predicted min "
                       "%.2f m (body clearance %.2f m)\n",
                       advisory_text,
                       result.advisory_min_distance_m,
                       result.advisory_body_clearance_m);
                strcpy(previous_advisory, advisory_text);
            }
            (void)send_safety_path_packet(
                socket_fd,
                &destination,
                &result
            );
        }
        else if (strcmp(status, "HIGH") != 0)
        {
            previous_advisory[0] = '\0';
        }
    }
    close(socket_fd);
    printf("[WARN] Warning manager stopped\n");
    return NULL;
}
/* ---------------------------------------------------------
   THREAD CREATION
   \--------------------------------------------------------- */
static int create_worker(
    pthread_t *thread,
    void *(*entry)(void *),
    const char *name,
    int priority)
{
    pthread_attr_t attributes;
    struct sched_param scheduling;
    int rc;

    /* Do not silently downgrade this RTOS prototype to normal scheduling. */
    rc = pthread_attr_init(&attributes);
    if (rc != 0)
    {
        fprintf(stderr, "[THREAD] %s: pthread_attr_init: %s\n",
                name, strerror(rc));
        return -1;
    }
    memset(&scheduling, 0, sizeof(scheduling));
    scheduling.sched_priority = priority;
    rc = pthread_attr_setschedpolicy(
        &attributes,
        SCHED_FIFO
    );
    if (rc == 0)
    {
        rc = pthread_attr_setschedparam(
            &attributes,
            &scheduling
        );
    }
    if (rc == 0)
    {
        rc = pthread_attr_setinheritsched(
            &attributes,
            PTHREAD_EXPLICIT_SCHED
        );
    }
    if (rc == 0)
    {
        rc = pthread_create(
            thread,
            &attributes,
            entry,
            NULL
        );
    }
    pthread_attr_destroy(&attributes);
    if (rc != 0)
    {
        fprintf(stderr,
                "[THREAD] %s: SCHED_FIFO creation failed: %s. "
                "Check QNX privileges and priority configuration.\n",
                name, strerror(rc));
        return -1;
    }
    printf("[THREAD] %s created with SCHED_FIFO priority %d\n",
           name, priority);
    return 0;
}
/* ---------------------------------------------------------
   SHARED DATA INITIALIZATION
   \--------------------------------------------------------- */
static int initialize_shared_data(void)
{
    pthread_mutexattr_t mutex_attributes;
    int rc;
    memset(&shared_data, 0, sizeof(shared_data));
    rc = pthread_mutexattr_init(&mutex_attributes);
    if (rc != 0)
        return -1;
    rc = pthread_mutexattr_setprotocol(
        &mutex_attributes,
        PTHREAD_PRIO_INHERIT
    );
    if (rc != 0)
    {
        pthread_mutexattr_destroy(&mutex_attributes);
        return -1;
    }
    rc = pthread_mutex_init(
        &shared_data.mutex,
        &mutex_attributes
    );
    pthread_mutexattr_destroy(&mutex_attributes);
    if (rc != 0)
        return -1;
    rc = pthread_cond_init(
        &shared_data.state_updated,
        NULL
    );
    if (rc != 0)
    {
        pthread_mutex_destroy(&shared_data.mutex);
        return -1;
    }
    rc = pthread_cond_init(
        &shared_data.result_updated,
        NULL
    );
    if (rc != 0)
    {
        pthread_cond_destroy(&shared_data.state_updated);
        pthread_mutex_destroy(&shared_data.mutex);
        return -1;
    }
    return 0;
}
/* ---------------------------------------------------------
   MAIN
   \--------------------------------------------------------- */
int main(void)
{
    const char *configured_host;
    struct in_addr validated_output_address;
    pthread_t communication;
    pthread_t estimation;
    pthread_t prediction;
    pthread_t warning;
    int communication_started = 0;
    int estimation_started = 0;
    int prediction_started = 0;
    int warning_started = 0;
    struct timespec now;
    struct timespec deadline;
    struct timespec poll_deadline;

    /*
     * Set V2V_OUTPUT_HOST on the QNX VM to the Windows host's reachable
     * address. The default is retained for the original VMware network.
     */
    configured_host = getenv("V2V_OUTPUT_HOST");
    if (configured_host != NULL && configured_host[0] != '\0')
    {
        if (strlen(configured_host) >= sizeof(output_host))
        {
            fprintf(stderr, "[MAIN] V2V_OUTPUT_HOST is too long\n");
            return EXIT_FAILURE;
        }
        (void)snprintf(output_host, sizeof(output_host), "%s",
                       configured_host);
    }
    if (inet_aton(output_host, &validated_output_address) == 0)
    {
        fprintf(stderr, "[MAIN] Output host must be a valid IPv4 address: %s\n",
                output_host);
        return EXIT_FAILURE;
    }
    /* V2V_RUN_SECONDS=<n>: fixed-length test run; unset or 0: until Ctrl+C. */
    {
        const char *value = getenv("V2V_RUN_SECONDS");
        if (value != NULL && value[0] != '\0')
        {
            char *end = NULL;
            long seconds = strtol(value, &end, 10);
            if (end == value || *end != '\0' || seconds < 0 || seconds > 86400)
            {
                fprintf(stderr, "[MAIN] V2V_RUN_SECONDS must be 0..86400\n");
                return EXIT_FAILURE;
            }
            run_seconds = (int)seconds;
        }
    }
    /* V2V_DELAY_COMP=0: predict with receive age only (pre-2026-12-10). */
    {
        const char *value = getenv("V2V_DELAY_COMP");
        if (value != NULL && strcmp(value, "0") == 0)
            delay_compensation_enabled = 0;
    }
    /* V2V_ADVISORY=0: warnings only, no V2V_SAFETY_PATH. */
    {
        const char *value = getenv("V2V_ADVISORY");
        if (value != NULL && strcmp(value, "0") == 0)
            advisory_enabled = 0;
    }
    /* V2V_TRAFFIC_SIDE=LEFT (default) or RIGHT: side of Vehicle A's kerb. */
    {
        const char *value = getenv("V2V_TRAFFIC_SIDE");
        if (value != NULL && value[0] != '\0')
        {
            if (strcmp(value, "LEFT") == 0)
                kerb_sign = -1;
            else if (strcmp(value, "RIGHT") == 0)
                kerb_sign = 1;
            else
            {
                fprintf(stderr, "[MAIN] V2V_TRAFFIC_SIDE must be LEFT or RIGHT\n");
                return EXIT_FAILURE;
            }
        }
    }

    printf("\n");
    printf("============================================\n");
    printf(" QNX V2V COLLISION WARNING - CTRV VERSION\n");
    printf(" TWO-VEHICLE / FOUR-THREAD RTOS PROTOTYPE\n");
    printf("============================================\n");
    printf("[MAIN] Input UDP port: %d\n", INPUT_PORT);
    printf(
        "[MAIN] Warning output: %s:%d\n",
        output_host,
        OUTPUT_PORT
    );
    printf(
        "[MAIN] Prediction diagnostics: %s:%d\n",
        output_host,
        DIAGNOSTIC_PORT
    );
    printf("[MAIN] Prediction frequency: 20 Hz\n");
    printf(
        "[MAIN] Prediction horizon: %.1f s\n",
        PREDICTION_HORIZON_S
    );
    printf(
        "[MAIN] Collision threshold: %.1f m\n",
        COLLISION_DISTANCE_M
    );
    printf(
        "[MAIN] Trajectory sampling interval: %.3f s\n",
        TRAJECTORY_STEP_S
    );
    printf(
        "[MAIN] Message timeout: %.2f s\n",
        MESSAGE_TIMEOUT_S
    );
    printf(
        "[MAIN] Maximum accepted yaw rate: %.2f rad/s\n",
        YAW_RATE_MAX_RAD_S
    );
    if (run_seconds > 0)
        printf("[MAIN] Run length: %d seconds (V2V_RUN_SECONDS)\n",
               run_seconds);
    else
        printf("[MAIN] Run length: until Ctrl+C\n");
    printf("[MAIN] Delay compensation: %s\n",
           delay_compensation_enabled
               ? "ON (generation-time age, capped 1.0 s)"
               : "OFF (receive age only, V2V_DELAY_COMP=0)");
    printf("[MAIN] Traffic side: %s (advisory shifts towards A's %s kerb)\n",
           kerb_sign < 0 ? "LEFT" : "RIGHT",
           kerb_sign < 0 ? "left" : "right");
    printf("[MAIN] Safety-path advisory: %s\n",
           advisory_enabled
               ? "ON (brake / kerb-side shift <= 2.2 m, advice only)"
               : "OFF (V2V_ADVISORY=0)");
    if (initialize_shared_data() != 0)
    {
        fprintf(
            stderr,
            "[MAIN] Shared-data initialization failed\n"
        );
        return EXIT_FAILURE;
    }
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);
    if (create_worker(
        &estimation,
        state_estimation_thread,
        "State estimation",
        20) == 0)
    {
        estimation_started = 1;
    }
    if (create_worker(
        &warning,
        warning_management_thread,
        "Warning management",
        15) == 0)
    {
        warning_started = 1;
    }
    if (create_worker(
        &prediction,
        collision_prediction_thread,
        "CTRV collision prediction",
        10) == 0)
    {
        prediction_started = 1;
    }
    if (create_worker(
        &communication,
        communication_thread,
        "Communication",
        25) == 0)
    {
        communication_started = 1;
    }
    if (!communication_started ||
        !estimation_started ||
        !prediction_started ||
        !warning_started)
    {
        request_shutdown();
    }
    else
    {
        printf(
            "[MAIN] All four worker threads are running\n"
        );
        clock_gettime(CLOCK_MONOTONIC, &deadline);
        deadline = add_nanoseconds(
            deadline,
            (long long)run_seconds * 1000000000LL
        );
        while (!is_shutdown())
        {
            clock_gettime(CLOCK_MONOTONIC, &now);
            if (run_seconds > 0 &&
                (now.tv_sec > deadline.tv_sec ||
                 (now.tv_sec == deadline.tv_sec &&
                  now.tv_nsec >= deadline.tv_nsec)))
                break;

            /* Poll shutdown in short slices so worker failures exit promptly. */
            poll_deadline = add_nanoseconds(now, 100000000LL);
            if (run_seconds > 0 &&
                (poll_deadline.tv_sec > deadline.tv_sec ||
                 (poll_deadline.tv_sec == deadline.tv_sec &&
                  poll_deadline.tv_nsec > deadline.tv_nsec)))
                poll_deadline = deadline;
            (void)sleep_until_monotonic(poll_deadline);
        }
        if (!is_shutdown())
        {
            printf(
                "[MAIN] Requesting application shutdown\n"
            );
        }
        request_shutdown();
    }
    if (communication_started)
        pthread_join(communication, NULL);
    if (estimation_started)
        pthread_join(estimation, NULL);
    if (prediction_started)
        pthread_join(prediction, NULL);
    if (warning_started)
        pthread_join(warning, NULL);
    printf("\n");
    printf("============================================\n");
    printf(" QNX V2V CTRV RTOS RUN COMPLETED\n");
    printf(
        " Prediction cycles: %llu\n",
        prediction_cycles
    );
    printf(
        " Missed releases: %llu\n",
        missed_releases
    );
    printf(" Collision calculations: %llu\n", calculation_count);
    printf(" Calculation time last/mean/max: %.3f / %.3f / %.3f ms\n",
           last_calculation_ms,
           calculation_count > 0
               ? total_calculation_ms / (double)calculation_count
               : 0.0,
           max_calculation_ms);
    printf(" Max release lateness: %.3f ms\n", max_release_lateness_ms);
    printf(" Safety advisories planned: %llu (max %.3f ms)\n",
           advisory_count, max_advisory_ms);
    printf("============================================\n");
    pthread_cond_destroy(&shared_data.result_updated);
    pthread_cond_destroy(&shared_data.state_updated);
    pthread_mutex_destroy(&shared_data.mutex);
    return EXIT_SUCCESS;
}
