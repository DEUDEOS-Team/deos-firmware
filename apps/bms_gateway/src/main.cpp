#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <deos/deos.h>
#include <deos/deos_can.h>
#include <deos/deos_state.h>
#include <vehicle/safety_config.h>

#include "bms_gateway.h"
#include "config.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* GET_NODE_INFO cevabinda "bu dugum hangi servisleri biliyor" listesi */
static constexpr uint32_t kGatewayServices =
    (1U << DEOS_SERVICE_SYSTEM) | (1U << DEOS_SERVICE_DIAGNOSTIC);
static constexpr uint32_t kBmsServices =
    (1U << DEOS_SERVICE_SYSTEM) | (1U << DEOS_SERVICE_BMS) |
    (1U << DEOS_SERVICE_DIAGNOSTIC);

int main(void)
{
    LOG_INF("BMS Gateway basliyor...");

    /* ADIM 1: DEOS'u baslat. Bu kartin "asil" kimligi 0x30 (gateway). */
    struct deos_config cfg = {};
    cfg.node_id = DEOS_NODE_BMS_GATEWAY;
    cfg.router_enabled = false;      /* yonlendirme main_node'un isi */
    cfg.hosted_nodes_enabled = true; /* 0x20 ve 0x21'i de biz temsil edecegiz */

    int err = deos_init(&cfg);
    if (err) {
        LOG_ERR("deos_init hatasi: %d", err);
        return err;
    }

    /* ADIM 2: Sanal dugumleri kaydet.
     * MUTLAKA CAN baslatilmadan ONCE! Yoksa CAN donanimi 0x20/0x21'e
     * gelen mesajlari filtreye takip hic iceri almaz. */
    err = deos_register_local_node(DEOS_NODE_BMS_MAIN);
    if (err) {
        LOG_ERR("BMS_MAIN kaydedilemedi: %d", err);
        return err;
    }
    err = deos_register_local_node(DEOS_NODE_BMS_AUX);
    if (err) {
        LOG_ERR("BMS_AUX kaydedilemedi: %d", err);
        return err;
    }

    /* ADIM 3: Kimlik kartlari (GET_NODE_INFO sorulunca bu bilgiler doner). */
    deos_set_node_info_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_HW_TYPE_STM32H5,
                                0, 1, 0, 0x424D5347 /* 'BMSG' */, kGatewayServices);
    deos_set_node_info_for_node(DEOS_NODE_BMS_MAIN, DEOS_HW_TYPE_STM32H5,
                                0, 1, 0, 0x424D534D /* 'BMSM' */, kBmsServices);
    deos_set_node_info_for_node(DEOS_NODE_BMS_AUX, DEOS_HW_TYPE_STM32H5,
                                0, 1, 0, 0x424D5341 /* 'BMSA' */, kBmsServices);

    /* ADIM 4: "Bana kim durum degistir diyebilir?" listesi.
     * Ortak araç ayarindan gelir, elle yazmiyoruz. 3 dugumun hepsine uygulanir. */
    deos_vehicle_configure_all_endpoint_state_sources();

    /* ADIM 5: Mesaj handler'larini kaydet + Daly CAN hattini ac.
     * Handler'lar deos_start()'tan ONCE kaydedilmeli. */
    err = run_bms_gateway();
    if (err) {
        LOG_ERR("BMS gateway mantigi baslatilamadi: %d", err);
        return err;
    }

    /* ADIM 6: DEOS CAN-FD hattini ac. */
    const struct device *can_dev = DEVICE_DT_GET(DEOS_CAN_NODE);
    if (!device_is_ready(can_dev)) {
        LOG_ERR("DEOS CAN cihazi hazir degil!");
        return -ENODEV;
    }
    err = deos_can_transport_init(can_dev);
    if (err) {
        LOG_ERR("CAN transport init hatasi: %d", err);
        return err;
    }

    /* ADIM 7: DEOS'u calistir. */
    err = deos_start();
    if (err) {
        LOG_ERR("deos_start hatasi: %d", err);
        return err;
    }

    /* ADIM 8: Gateway hazir -> INIT'ten STANDBY'a gec ve "ben buradayim" de.
     * BMS_MAIN / BMS_AUX ise Daly'den ilk veri gelince STANDBY'a gececek
     * (bunu bir sonraki adimda yazacagiz). */
    deos_state_set_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_STATE_STANDBY);
    deos_send_heartbeat_from_node(DEOS_NODE_BMS_GATEWAY, DEOS_STATE_STANDBY);

    LOG_INF("BMS Gateway hazir.");
    return 0;
}