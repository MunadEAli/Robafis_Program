// HMI frame tests (src/core/protocol.h) - run on the PC with:  pio test -e test
#include <unity.h>
#include <string.h>
#include "core/protocol.h"

void setUp() {}
void tearDown() {}

// Feeds a whole string; returns how many valid frames ended, and copies the last body.
static int feed(proto::Reader& r, const char* s, char* lastBody = nullptr) {
    int frames = 0;
    for (; *s; ++s) {
        if (r.push(*s)) {
            ++frames;
            if (lastBody) strcpy(lastBody, r.body());
        }
    }
    return frames;
}

void test_checksum_and_encode() {
    // "START,1": XOR of its bytes
    uint8_t x = 0;
    for (const char* p = "START,1"; *p; ++p) x ^= static_cast<uint8_t>(*p);
    TEST_ASSERT_EQUAL_UINT8(x, proto::checksum("START,1", 7));

    char out[32];
    const size_t n = proto::encode("START,1", out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(12, n);   // $ + 7 + * + 2 + \n
    TEST_ASSERT_EQUAL_CHAR('$', out[0]);
    TEST_ASSERT_EQUAL_CHAR('*', out[8]);
    TEST_ASSERT_EQUAL_CHAR('\n', out[11]);
    TEST_ASSERT_EQUAL_size_t(0, proto::encode("START,1", out, 8));   // does not fit

    // The worked examples in docs/hmi_protocol.md
    proto::encode("START,1", out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("$START,1*5D\n", out);
    proto::encode("STATE,WAIT_RESUME,1", out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("$STATE,WAIT_RESUME,1*2B\n", out);
}

void test_round_trip() {
    char frame[40], body[40];
    proto::encode("STOP,42", frame, sizeof(frame));
    proto::Reader r;
    TEST_ASSERT_EQUAL_INT(1, feed(r, frame, body));
    TEST_ASSERT_EQUAL_STRING("STOP,42", body);
}

void test_frame_split_over_reads_and_garbage_around() {
    char frame[40], body[40];
    proto::encode("RESUME,7", frame, sizeof(frame));
    proto::Reader r;
    TEST_ASSERT_EQUAL_INT(0, feed(r, "+ERROR01\r\n"));        // module chatter: ignored
    const size_t half = strlen(frame) / 2;
    char a[40];
    strncpy(a, frame, half);
    a[half] = '\0';
    TEST_ASSERT_EQUAL_INT(0, feed(r, a));
    TEST_ASSERT_EQUAL_INT(1, feed(r, frame + half, body));
    TEST_ASSERT_EQUAL_STRING("RESUME,7", body);
    TEST_ASSERT_EQUAL_UINT16(0, r.badFrames());
}

void test_crlf_and_lowercase_hex_accepted() {
    char frame[40], body[40];
    proto::encode("PING,3", frame, sizeof(frame));
    for (char* p = frame; *p; ++p) if (*p >= 'A' && *p <= 'F' && p > strchr(frame, '*')) *p += 32;
    frame[strlen(frame) - 1] = '\r';   // "\r\n" ending
    strcat(frame, "\n");
    proto::Reader r;
    TEST_ASSERT_EQUAL_INT(1, feed(r, frame, body));
    TEST_ASSERT_EQUAL_STRING("PING,3", body);
}

void test_bad_checksum_dropped() {
    char frame[40];
    proto::encode("START,1", frame, sizeof(frame));
    frame[1] = 'X';   // body changed, checksum not
    proto::Reader r;
    TEST_ASSERT_EQUAL_INT(0, feed(r, frame));
    TEST_ASSERT_EQUAL_UINT16(1, r.badFrames());
}

void test_missing_checksum_only_if_allowed() {
    proto::Reader strict;
    TEST_ASSERT_EQUAL_INT(0, feed(strict, "$START,1\n"));
    proto::Reader usb(true);
    char body[40];
    TEST_ASSERT_EQUAL_INT(1, feed(usb, "$START,1\n", body));
    TEST_ASSERT_EQUAL_STRING("START,1", body);
}

void test_new_dollar_restarts_frame() {
    char frame[40], body[40];
    proto::encode("STOP,9", frame, sizeof(frame));
    char s[80] = "$STA";   // a broken frame, then a good one
    strcat(s, frame);
    proto::Reader r;
    TEST_ASSERT_EQUAL_INT(1, feed(r, s, body));
    TEST_ASSERT_EQUAL_STRING("STOP,9", body);
    TEST_ASSERT_EQUAL_UINT16(1, r.badFrames());
}

void test_too_long_frame_dropped() {
    char s[200] = "$";
    for (int i = 0; i < 100; ++i) strcat(s, "A");
    strcat(s, "*00\n");
    proto::Reader r;
    TEST_ASSERT_EQUAL_INT(0, feed(r, s));
    TEST_ASSERT_EQUAL_UINT16(1, r.badFrames());
}

void test_parse_commands() {
    proto::Command c = proto::parseCommand("START,12");
    TEST_ASSERT_TRUE(c.type == proto::Cmd::Start);
    TEST_ASSERT_TRUE(c.hasSeq);
    TEST_ASSERT_EQUAL_UINT16(12, c.seq);

    c = proto::parseCommand("CFG,5,AUTOTEST,-,2,DEFAULT");
    TEST_ASSERT_TRUE(c.type == proto::Cmd::Cfg);
    TEST_ASSERT_EQUAL_UINT16(5, c.seq);
    TEST_ASSERT_EQUAL_STRING("AUTOTEST,-,2,DEFAULT", c.args);

    c = proto::parseCommand("STOP");
    TEST_ASSERT_TRUE(c.type == proto::Cmd::Stop);
    TEST_ASSERT_FALSE(c.hasSeq);

    TEST_ASSERT_FALSE(proto::parseCommand("STOP,abc").hasSeq);
    TEST_ASSERT_FALSE(proto::parseCommand("STOP,70000").hasSeq);
    TEST_ASSERT_EQUAL_UINT16(65535, proto::parseCommand("PING,65535").seq);
    TEST_ASSERT_TRUE(proto::parseCommand("STARTX,1").type == proto::Cmd::Unknown);
    TEST_ASSERT_TRUE(proto::parseCommand("stop,1").type == proto::Cmd::Unknown);   // upper case only
}

void test_manual_move_command() {
    const proto::Command c = proto::parseCommand("MAN,7,ARM_OUT");
    TEST_ASSERT_TRUE(c.type == proto::Cmd::Man);
    TEST_ASSERT_TRUE(c.hasSeq);
    TEST_ASSERT_EQUAL_UINT16(7, c.seq);
    TEST_ASSERT_EQUAL_STRING("ARM_OUT", c.args);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_checksum_and_encode);
    RUN_TEST(test_round_trip);
    RUN_TEST(test_frame_split_over_reads_and_garbage_around);
    RUN_TEST(test_crlf_and_lowercase_hex_accepted);
    RUN_TEST(test_bad_checksum_dropped);
    RUN_TEST(test_missing_checksum_only_if_allowed);
    RUN_TEST(test_new_dollar_restarts_frame);
    RUN_TEST(test_too_long_frame_dropped);
    RUN_TEST(test_parse_commands);
    RUN_TEST(test_manual_move_command);
    return UNITY_END();
}
