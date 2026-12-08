#include "BmsGatewayApp.hpp"

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(bms_gateway_app);

static BmsGatewayApp g_app;

int main(void) {
    const int rc = g_app.init();
    if (rc != 0) {
        LOG_ERR("BMS Gateway initialization failed (%d)", rc);
        return rc;
    }

    g_app.run();
    return 0;
}
