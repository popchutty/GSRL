#include <assert.h>
#include <errno.h>

#include "ludlc_private.h"

unsigned int fake_task_notification_count;
unsigned int fake_timer_start_count;
unsigned int fake_timer_stop_count;
unsigned int fake_timer_delete_count;
unsigned int fake_mutex_create_count;

static void timer_callback(ludlc_platform_timer_arg_t timer)
{
    assert(ludlc_timer_arg_to_conn(timer) != NULL);
}

int main(void)
{
    struct ludlc_connection connection = {0};
    ludlc_platform_timer_t timer = {0};

    assert(ludlc_platform_conn_init(&connection) == 0);
    assert(connection.pconn.worker != NULL);
    assert(fake_mutex_create_count == 1U);

    assert(ludlc_platform_init_timer(
               &connection, &timer, timer_callback) == 0);
    assert(ludlc_platform_start_timer(&timer, 1000000U, 0U) == 0);
    assert(fake_timer_start_count == 1U);

    ludlc_platform_request_tx(&connection);
    assert(fake_task_notification_count == 1U);

    assert(ludlc_platform_stop_timer(&timer) == 0);
    assert(fake_timer_stop_count == 1U);
    ludlc_platform_destroy_timer(&timer);
    assert(fake_timer_stop_count == 2U);
    assert(fake_timer_delete_count == 1U);

    assert(ludlc_platform_start_timer(NULL, 1U, 0U) == -EINVAL);
    return 0;
}
