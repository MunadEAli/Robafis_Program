// MISSION state tests (src/core/mission.h) - run on the PC with:  pio test -e test
#include <unity.h>
#include "core/mission.h"

using mission::Mission;
using mission::State;

void setUp() {}
void tearDown() {}

static mission::Reply send(Mission& m, const char* body) {
    return m.onCommand(proto::parseCommand(body));
}

static Mission ready() {
    Mission m;
    m.bootDone();
    return m;
}

void test_boot_to_ready_and_start() {
    Mission m;
    TEST_ASSERT_TRUE(m.state() == State::Boot);
    TEST_ASSERT_FALSE(send(m, "START,1").ack);          // not yet READY
    m.bootDone();
    TEST_ASSERT_TRUE(m.state() == State::Ready);
    TEST_ASSERT_TRUE(m.safe());
    TEST_ASSERT_TRUE(send(m, "START,2").ack);
    TEST_ASSERT_TRUE(m.state() == State::Running);
    TEST_ASSERT_FALSE(m.safe());
}

void test_stop_resume_while_running() {
    Mission m = ready();
    send(m, "START,1");
    TEST_ASSERT_TRUE(send(m, "STOP,2").ack);
    TEST_ASSERT_TRUE(m.state() == State::Estop);
    TEST_ASSERT_TRUE(m.safe());
    TEST_ASSERT_FALSE(send(m, "RESUME,3").ack);          // not before the motors are stopped
    m.motorsStopped();
    TEST_ASSERT_TRUE(m.state() == State::WaitResume);
    TEST_ASSERT_TRUE(send(m, "RESUME,4").ack);
    TEST_ASSERT_TRUE(m.state() == State::Recovery);
    m.recoveryDone();
    TEST_ASSERT_TRUE(m.state() == State::Running);
}

void test_stop_works_without_sequence_number() {
    Mission m = ready();
    send(m, "START,1");
    TEST_ASSERT_TRUE(send(m, "STOP").ack);
    TEST_ASSERT_TRUE(m.state() == State::Estop);
    Mission n = ready();
    n.onCommand(proto::parseCommand("STOP,garbage"));
    TEST_ASSERT_TRUE(n.state() == State::Estop);
}

void test_stop_in_every_state_makes_it_safe() {
    const State all[] = {State::Boot, State::Ready, State::Running, State::End};
    for (State s : all) {
        Mission m;
        if (s != State::Boot) m.bootDone();
        if (s == State::Running || s == State::End) send(m, "START,1");
        if (s == State::End) m.finished();
        TEST_ASSERT_TRUE(m.state() == s);
        TEST_ASSERT_TRUE(send(m, "STOP,9").ack);
        TEST_ASSERT_TRUE(m.state() == State::Estop);
        TEST_ASSERT_TRUE(m.safe());
    }
}

void test_resume_never_starts_a_run() {
    Mission m = ready();
    send(m, "STOP,1");           // stopped before START
    m.motorsStopped();
    TEST_ASSERT_TRUE(send(m, "RESUME,2").ack);
    TEST_ASSERT_TRUE(m.state() == State::Ready);   // back to READY, not RUNNING

    Mission e = ready();         // stopped after END
    send(e, "START,1");
    e.finished();
    send(e, "STOP,2");
    e.motorsStopped();
    send(e, "RESUME,3");
    TEST_ASSERT_TRUE(e.state() == State::End);
}

void test_double_stop_keeps_resume_target() {
    Mission m = ready();
    send(m, "START,1");
    send(m, "STOP,2");
    m.motorsStopped();
    TEST_ASSERT_TRUE(send(m, "STOP,3").ack);       // pressed twice
    TEST_ASSERT_TRUE(m.state() == State::WaitResume);
    send(m, "RESUME,4");
    TEST_ASSERT_TRUE(m.state() == State::Recovery); // still goes back to the run
}

void test_stopped_auto_test_goes_back_to_ready() {
    Mission m = ready();
    m.abandonRun();
    m.newRun();
    TEST_ASSERT_TRUE(m.state() == State::Ready);
    send(m, "START,1");
    m.abandonRun();                                 // only after a RESUME
    m.newRun();
    TEST_ASSERT_TRUE(m.state() == State::Running);
    send(m, "STOP,2");
    m.motorsStopped();
    m.abandonRun();                                 // never without the RESUME command
    TEST_ASSERT_TRUE(m.state() == State::WaitResume);
    send(m, "RESUME,3");
    m.abandonRun();
    TEST_ASSERT_TRUE(m.state() == State::Ready);
    TEST_ASSERT_TRUE(send(m, "START,4").ack);
    m.finished();
    TEST_ASSERT_FALSE(send(m, "START,5").ack);
    m.newRun();
    TEST_ASSERT_TRUE(send(m, "START,6").ack);
}

void test_commands_refused_in_wrong_state() {
    Mission m = ready();
    mission::Reply r = send(m, "RESUME,1");
    TEST_ASSERT_FALSE(r.ack);
    TEST_ASSERT_EQUAL_STRING("STATE", r.reason);
    send(m, "START,2");
    TEST_ASSERT_FALSE(send(m, "START,3").ack);      // already running
    TEST_ASSERT_FALSE(send(m, "CFG,4,MATCH,-,6,DEFAULT").ack);   // CFG after START refused
    TEST_ASSERT_TRUE(send(m, "PING,5").ack);        // PING always answered
}

void test_bad_frames_get_reasons() {
    Mission m = ready();
    TEST_ASSERT_EQUAL_STRING("SEQ", send(m, "START").reason);
    TEST_ASSERT_TRUE(m.state() == State::Ready);
    TEST_ASSERT_EQUAL_STRING("UNKNOWN", send(m, "JUMP,1").reason);
    TEST_ASSERT_EQUAL_STRING("ARGS", send(m, "CFG,2,DANCE,-,6,X").reason);
}

void test_cfg_sets_mode() {
    Mission m = ready();
    TEST_ASSERT_TRUE(m.mode() == mission::Mode::Autotest);   // default
    TEST_ASSERT_TRUE(send(m, "CFG,1,MATCH,-,6,DEFAULT").ack);
    TEST_ASSERT_TRUE(m.mode() == mission::Mode::Match);
    TEST_ASSERT_TRUE(send(m, "CFG,2,AUTOTEST").ack);
    TEST_ASSERT_TRUE(m.mode() == mission::Mode::Autotest);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_boot_to_ready_and_start);
    RUN_TEST(test_stop_resume_while_running);
    RUN_TEST(test_stop_works_without_sequence_number);
    RUN_TEST(test_stop_in_every_state_makes_it_safe);
    RUN_TEST(test_resume_never_starts_a_run);
    RUN_TEST(test_double_stop_keeps_resume_target);
    RUN_TEST(test_stopped_auto_test_goes_back_to_ready);
    RUN_TEST(test_commands_refused_in_wrong_state);
    RUN_TEST(test_bad_frames_get_reasons);
    RUN_TEST(test_cfg_sets_mode);
    return UNITY_END();
}
