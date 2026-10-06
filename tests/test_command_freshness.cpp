#include "test_framework.h"
#include "command_freshness.h"
#include "guidance_session.h"

TEST(command_ttl_consumes_queue_and_lock_wait) {
    CHECK(remaining_command_ttl(1000, 1000) == 200);
    CHECK(remaining_command_ttl(1000, 1150) == 50);
    CHECK(remaining_command_ttl(1000, 1199) == 1);
    CHECK(remaining_command_ttl(1000, 1200) == 0);
    CHECK(remaining_command_ttl(1000, 1250) == 0);
}

TEST(command_ttl_rejects_missing_or_reversed_clock) {
    CHECK(remaining_command_ttl(-1, 1000) == 0);
    CHECK(remaining_command_ttl(1000, 999) == 0);
}

TEST(guidance_session_survives_restart_and_wall_clock_rollback) {
    const uint64_t first = next_guidance_session(0, 1000);
    CHECK(first == 1000);
    CHECK(next_guidance_session(first, 1000) == 1001);
    CHECK(next_guidance_session(1001, 900) == 1002);
    CHECK(next_guidance_session(1002, 2000) == 2000);
}

TEST(guidance_session_overflow_fails_closed) {
    CHECK(next_guidance_session(UINT64_MAX, 1000) == 0);
}
