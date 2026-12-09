#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <fcntl.h>
#include <pthread.h>

#include "config.h"
#include "oscillator_factory.h"

// built into the test to drive get_ctrl with controlled fix and schedule times
#include "../src/oscillators/sa5x_oscillator.c"

#define CHECK(condition)                                                                    \
    do {                                                                                    \
        if (!(condition)) {                                                                 \
            fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            exit(EXIT_FAILURE);                                                             \
        }                                                                                   \
    } while (0)

struct command_response {
    const char* command;
    const char* response;
};

struct responder {
    int                            fd;
    const struct command_response* sequence;
    size_t                         count;
};

static void* respond_to_commands(void* argument) {
    struct responder* responder = argument;
    size_t            index;

    for (index = 0; index < responder->count; index++) {
        const struct command_response* expected     = &responder->sequence[index];
        char                           command[128] = {0};
        ssize_t                        length;

        do {
            length = read(responder->fd, command, sizeof(command) - 1);
        } while (length < 0 && errno == EINTR);
        CHECK(length > 0);
        while (length > 0 && command[length - 1] == '\0')
            length--;
        command[length] = '\0';
        CHECK(strcmp(command, expected->command) == 0);
        CHECK(write(responder->fd, expected->response, strlen(expected->response))
              == (ssize_t)strlen(expected->response));
    }

    return NULL;
}

static void test_pps_width(bool expect_update) {
    const struct command_response width_update_sequence[] = {
        {             "\\{swrev?}",   "[=V1.1,test]\r\n"},
        {              "{serial?}", "[=12345678901]\r\n"},
        {       "{get,PhaseLimit}",      "[=100000]\r\n"},
        {         "{get,PpsWidth}",    "[=40000000]\r\n"},
        {"{set,PpsWidth,80000000}",    "[=80000000]\r\n"},
        {       "{set,TauPps0,50}",          "[=50]\r\n"},
    };
    const struct command_response width_already_set_sequence[] = {
        {      "\\{swrev?}",   "[=V1.1,test]\r\n"},
        {       "{serial?}", "[=12345678901]\r\n"},
        {"{get,PhaseLimit}",      "[=100000]\r\n"},
        {  "{get,PpsWidth}",    "[=80000000]\r\n"},
        {"{set,TauPps0,50}",          "[=50]\r\n"},
    };
    const struct command_response* sequence  = expect_update ? width_update_sequence :
                                                               width_already_set_sequence;
    struct responder               responder = {
                      .sequence = sequence,
                      .count    = expect_update ?
                                      sizeof(width_update_sequence) / sizeof(width_update_sequence[0]) :
                                      sizeof(width_already_set_sequence) / sizeof(width_already_set_sequence[0]),
    };
    struct devices_path devices = {0};
    struct config       config  = {0};
    struct oscillator*  oscillator;
    char                slave_path[128];
    pthread_t           thread;
    int                 master_fd, slave_fd;

    master_fd = posix_openpt(O_RDWR | O_NOCTTY);
    CHECK(master_fd >= 0);
    CHECK(grantpt(master_fd) == 0);
    CHECK(unlockpt(master_fd) == 0);
    CHECK(ptsname_r(master_fd, slave_path, sizeof(slave_path)) == 0);
    slave_fd = open(slave_path, O_RDWR | O_NOCTTY);
    CHECK(slave_fd >= 0);

    responder.fd = master_fd;
    CHECK(pthread_create(&thread, NULL, respond_to_commands, &responder) == 0);
    CHECK(config_set(&config, "oscillator", "sa5x") == 0);
    CHECK(snprintf(devices.mac_path, sizeof(devices.mac_path), "%s", slave_path) > 0);

    oscillator = oscillator_factory_new(&config, &devices);
    CHECK(oscillator != NULL);
    oscillator_factory_destroy(&oscillator);
    CHECK(pthread_join(thread, NULL) == 0);

    config_cleanup(&config);
    close(slave_fd);
    close(master_fd);
}

#define INIT_COMMANDS 5
#define TICK_COMMANDS 9
#define MAX_TICKS 3

static const struct command_response init_sequence[INIT_COMMANDS] = {
    {      "\\{swrev?}",   "[=V1.1,test]\r\n"},
    {       "{serial?}", "[=12345678901]\r\n"},
    {"{get,PhaseLimit}",      "[=100000]\r\n"},
    {  "{get,PpsWidth}",    "[=80000000]\r\n"},
    {"{set,TauPps0,50}",          "[=50]\r\n"},
};

// one get_ctrl poll while GNSS PPS is missing; any TAU command would break the sequence
static const struct command_response no_pps_tick[TICK_COMMANDS] = {
    {"{get,DisciplineLocked}", "[=0]\r\n"},
    {   "{get,PpsInDetected}", "[=0]\r\n"},
    {   "{get,DigitalTuning}", "[=0]\r\n"},
    {          "{get,Locked}", "[=1]\r\n"},
    {         "{get,TauPps0}", "[=50]\r\n"},
    {  "{get,LastCorrection}", "[=0]\r\n"},
    {          "{get,Alarms}", "[=0]\r\n"},
    {    "{get,Disciplining}", "[=1]\r\n"},
    {           "{get,Phase}", "[=0]\r\n"},
};

struct holdover_case {
    const char*          name;
    enum SA5x_ClockClass start;
    time_t               since_fix;
    time_t               since_schedule_start;
    int                  ticks;
    enum SA5x_ClockClass want;
};

static void test_holdover_class(const struct holdover_case* tc) {
    struct command_response sequence[INIT_COMMANDS + MAX_TICKS * TICK_COMMANDS];
    struct responder        responder = {.sequence = sequence};
    struct devices_path     devices   = {0};
    struct config           config    = {0};
    struct oscillator*      oscillator;
    struct sa5x_oscillator* sa5x;
    struct oscillator_ctrl  ctrl;
    struct timespec         now;
    char                    slave_path[128];
    pthread_t               thread;
    int                     master_fd, slave_fd, tick;

    CHECK(tc->ticks <= MAX_TICKS);
    memcpy(sequence, init_sequence, sizeof(init_sequence));
    for (tick = 0; tick < tc->ticks; tick++)
        memcpy(&sequence[INIT_COMMANDS + tick * TICK_COMMANDS], no_pps_tick, sizeof(no_pps_tick));
    responder.count = INIT_COMMANDS + tc->ticks * TICK_COMMANDS;

    master_fd = posix_openpt(O_RDWR | O_NOCTTY);
    CHECK(master_fd >= 0);
    CHECK(grantpt(master_fd) == 0);
    CHECK(unlockpt(master_fd) == 0);
    CHECK(ptsname_r(master_fd, slave_path, sizeof(slave_path)) == 0);
    slave_fd = open(slave_path, O_RDWR | O_NOCTTY);
    CHECK(slave_fd >= 0);

    responder.fd = master_fd;
    CHECK(pthread_create(&thread, NULL, respond_to_commands, &responder) == 0);
    CHECK(config_set(&config, "oscillator", "sa5x") == 0);
    CHECK(snprintf(devices.mac_path, sizeof(devices.mac_path), "%s", slave_path) > 0);

    oscillator = oscillator_factory_new(&config, &devices);
    CHECK(oscillator != NULL);
    sa5x = container_of(oscillator, struct sa5x_oscillator, oscillator);
    clock_gettime(CLOCK_MONOTONIC, &now);
    sa5x->status.clock_class          = tc->start;
    sa5x->gnss_last_fix.tv_sec        = now.tv_sec - tc->since_fix;
    sa5x->disciplining_start.tv_sec   = now.tv_sec - tc->since_schedule_start;

    for (tick = 0; tick < tc->ticks; tick++) {
        CHECK(oscillator_get_ctrl(oscillator, &ctrl) == 0);
        if (sa5x->status.clock_class != tc->want) {
            fprintf(stderr, "%s: tick %d class %d, want %d\n", tc->name, tick, sa5x->status.clock_class, tc->want);
            exit(EXIT_FAILURE);
        }
    }
    CHECK(pthread_join(thread, NULL) == 0);
    oscillator_factory_destroy(&oscillator);

    config_cleanup(&config);
    close(slave_fd);
    close(master_fd);
}

int main(void) {
    const struct holdover_case holdover_cases[] = {
        // vll2 2026-12-07: restarted without GNSS, last-fix timestamp is boot, TAU interval elapsed
        {"restart without GNSS", SA5X_CLOCK_CLASS_CALIBRATING, 300, 700, 3, SA5X_CLOCK_CLASS_UNCALIBRATED},
        {"GNSS lost while calibrating", SA5X_CLOCK_CLASS_CALIBRATING, 30, 60, 2, SA5X_CLOCK_CLASS_UNCALIBRATED},
        {"GNSS lost while locked", SA5X_CLOCK_CLASS_LOCK, 30, 60, 2, SA5X_CLOCK_CLASS_HOLDOVER},
        {"holdover expires after 24h", SA5X_CLOCK_CLASS_HOLDOVER, 24 * 3600 + 1, 60, 2, SA5X_CLOCK_CLASS_UNCALIBRATED},
    };
    size_t i;

    test_pps_width(true);
    test_pps_width(false);
    for (i = 0; i < sizeof(holdover_cases) / sizeof(holdover_cases[0]); i++)
        test_holdover_class(&holdover_cases[i]);
    return 0;
}
