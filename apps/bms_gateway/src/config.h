#ifndef CONFIG_H
#define CONFIG_H

#include <deos/deos_icd.h>
#include <zephyr/devicetree.h>

/* Daly Classic CAN board IDs and host address */
#define DALY_BOARD_AUX                0x01U
#define DALY_BOARD_MAIN               0x02U
#define DALY_HOST_ADDRESS             0x40U

/* Daly CAN command data IDs */
#define DALY_CMD_PACK_INFO            0x90U
#define DALY_CMD_MIN_MAX_TEMP         0x92U
#define DALY_CMD_CELL_VOLTAGES        0x95U
#define DALY_CMD_CELL_TEMPERATURES    0x96U
#define DALY_CMD_ALARMS               0x98U
#define DALY_CMD_BALANCING_STATE      0x4DU
#define DALY_CMD_BALANCING_CELLS      0x4FU

/* Battery pack configuration (series cell count & nominal voltage in 0.01 V) */
#define DALY_MAIN_CELL_COUNT          20U   /* Ana batarya: 20S5P */
#define DALY_AUX_CELL_COUNT           7U    /* Yardimci batarya: 7S4P */
#define DALY_MAIN_NOMINAL_VOLT_CV     0U    /* 0x0000: ICD allows 0 when not provided by BMS */
#define DALY_AUX_NOMINAL_VOLT_CV      0U
#define BMS_MAX_CELLS                 32U
#define BMS_MAX_TEMP_SENSORS          16U

/* Timing constants */
#define BMS_BOOT_GRACE_MS             3000  /* Grace period before raising initial COMM_LOST */
#define BMS_TIMEOUT_MS                3000  /* Offline threshold after last valid Daly frame */
#define BMS_CACHE_FRESHNESS_MS        1000  /* Cache freshness window for instant DEOS replies */
#define BMS_MAIN_LOOP_PERIOD_MS       50U   /* Supervisor & IWDG feed loop period */
#define BMS_IWDG_TIMEOUT_MS           500U  /* STM32 hardware IWDG timeout */
#define BMS_CAN_RECOVERY_COOLDOWN_MS  1000  /* Minimum interval between Bus-Off recovery attempts */

/* Cell imbalance DTC thresholds (mV) */
#define BMS_IMBALANCE_CLEAR_MV        40U   /* Hysteresis clear below 40 mV */
#define BMS_IMBALANCE_INFO_MV         50U   /* >= 50 mV  -> DEOS_DTC_SEVERITY_INFO */
#define BMS_IMBALANCE_WARN_MV         150U  /* >= 150 mV -> DEOS_DTC_SEVERITY_WARNING */
#define BMS_IMBALANCE_ERR_MV          300U  /* >= 300 mV -> DEOS_DTC_SEVERITY_ERROR */

/* Physical measurement sanity bounds (DEOS_DTC_BMS_INVALID_MEASUREMENT) */
#define BMS_CELL_MIN_VALID_MV         1500U
#define BMS_CELL_MAX_VALID_MV         5000U
#define BMS_TEMP_MIN_VALID_DC         (-400) /* -40.0 degC */
#define BMS_TEMP_MAX_VALID_DC         1200   /* +120.0 degC */

#ifndef DEOS_CAN_NODE
#define DEOS_CAN_NODE DT_ALIAS(deos_can)
#endif

#ifndef DALY_CAN_NODE
#define DALY_CAN_NODE DT_ALIAS(daly_can)
#endif

#endif /* CONFIG_H */
