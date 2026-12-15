#ifndef CONFIG_H
#define CONFIG_H

#include <deos/deos_icd.h>
#include <zephyr/devicetree.h>

#define DALY_BOARD_AUX         0x01
#define DALY_BOARD_MAIN        0x02
#define DALY_HOST_ADDRESS      0x40

/* Batarya konfigurasyonu (seri hucre sayisi) */
#define DALY_MAIN_CELL_COUNT   20     /* Ana batarya: 20S5P */
#define DALY_AUX_CELL_COUNT    7      /* Yardimci batarya: 7S4P */

#define BMS_TIMEOUT_MS         3000   /* Offline threshold */
#define BMS_CACHE_FRESHNESS_MS 1000   /* Cache freshness */
#define BMS_LIST_ITEM_PERIOD_MS 100   /* ICD_BMS: liste elemanlari arasi sure */

#ifndef DEOS_CAN_NODE
#define DEOS_CAN_NODE DT_ALIAS(deos_can)
#endif

#ifndef DALY_CAN_NODE
#define DALY_CAN_NODE DT_ALIAS(daly_can)
#endif

#endif /* CONFIG_H */