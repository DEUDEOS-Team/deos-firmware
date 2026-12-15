#ifndef DIAGNOSIS_SD_LOGGER_H
#define DIAGNOSIS_SD_LOGGER_H

#include <stdbool.h>
#include <deos/deos_types.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the SPI microSD card (FATFS), convert & append any pending
 *        /SD:/import.csv into /SD:/deos_log.jsonl, append a session_start marker,
 *        and start the non-blocking JSONL logger thread.
 *
 * Non-fatal if no SD card is inserted: returns negative errno and leaves the
 * logger inactive so the CAN-FD <-> USB bridge continues normally.
 *
 * @return 0 on success, negative errno on failure.
 */
int sd_logger_init(void);

/**
 * @brief Non-blocking enqueue of a decoded DEOS message for JSONL logging.
 *        Safe to call from CAN RX or Host RX threads; never blocks on SD I/O.
 *
 * @param msg   Decoded DEOS message.
 * @param is_tx false for CAN->HOST ("rx"), true for HOST->CAN ("tx").
 */
void sd_logger_enqueue(const deos_message_t *msg, bool is_tx);

/**
 * @brief Returns true if the SD card is mounted and the JSONL logger is active.
 */
bool sd_logger_is_active(void);

#ifdef __cplusplus
}
#endif

#endif /* DIAGNOSIS_SD_LOGGER_H */
