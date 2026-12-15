#include "sd_logger.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/fs/fs.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/sys/atomic.h>
#include <ff.h>
#include <deos/deos_frame.h>

LOG_MODULE_REGISTER(sd_logger, LOG_LEVEL_INF);

#define SD_DISK_NAME             "SD"
#define SD_MOUNT_POINT           "/" SD_DISK_NAME ":"
#define SD_LOG_FILE_PATH         SD_MOUNT_POINT "/deos_log.jsonl"
#define SD_IMPORT_CSV_PATH       SD_MOUNT_POINT "/import.csv"
#define SD_IMPORT_CSV_DONE_PATH  SD_MOUNT_POINT "/import.csv.done"

#define SD_LOG_QUEUE_SIZE        64
#define SD_LOG_SYNC_EVERY_N      16
#define SD_LOG_IDLE_SYNC_MS      1000
#define SD_LOG_THREAD_STACK_SIZE 3072
#define SD_LOG_THREAD_PRIO       7

struct sd_log_entry {
    int64_t ts_ms;
    bool is_tx;
    deos_message_t msg;
};

K_MSGQ_DEFINE(sd_log_msgq, sizeof(struct sd_log_entry), SD_LOG_QUEUE_SIZE, 4);
K_THREAD_STACK_DEFINE(sd_log_stack, SD_LOG_THREAD_STACK_SIZE);
static struct k_thread sd_log_thread_data;

static FATFS fat_fs;
static struct fs_mount_t sd_mp = {
    .type = FS_FATFS,
    .fs_data = &fat_fs,
    .mnt_point = SD_MOUNT_POINT,
};

static struct fs_file_t log_file;
static atomic_t sd_active = ATOMIC_INIT(0);
static atomic_t sd_drop_count = ATOMIC_INIT(0);

static void bytes_to_hex(const uint8_t *src, size_t len, char *dst, size_t dst_size)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    size_t pos = 0;

    for (size_t i = 0; i < len && (pos + 2) < dst_size; i++)
    {
        dst[pos++] = hex_chars[(src[i] >> 4) & 0x0F];
        dst[pos++] = hex_chars[src[i] & 0x0F];
    }
    dst[pos] = '\0';
}

/* Strip spaces/quotes from a hex string in place, keeping only uppercase hex nibbles */
static void normalize_hex(const char *src, char *dst, size_t dst_size)
{
    size_t pos = 0;
    for (size_t i = 0; src[i] != '\0' && (pos + 1) < dst_size; i++)
    {
        unsigned char c = (unsigned char)src[i];
        if (isxdigit(c))
        {
            dst[pos++] = (char)toupper(c);
        }
    }
    dst[pos] = '\0';
}

/* Split a single CSV line into up to max_cols fields, respecting quoted fields */
static int split_csv_line(char *line, char *cols[], int max_cols)
{
    int count = 0;
    char *p = line;

    while (*p != '\0' && count < max_cols)
    {
        if (*p == '"')
        {
            p++;
            cols[count++] = p;
            char *dst = p;
            while (*p != '\0')
            {
                if (*p == '"' && *(p + 1) == '"')
                {
                    *dst++ = '"';
                    p += 2;
                }
                else if (*p == '"')
                {
                    p++;
                    break;
                }
                else
                {
                    *dst++ = *p++;
                }
            }
            *dst = '\0';
            if (*p == ',')
            {
                p++;
            }
        }
        else
        {
            cols[count++] = p;
            while (*p != '\0' && *p != ',')
            {
                p++;
            }
            if (*p == ',')
            {
                *p++ = '\0';
            }
        }
    }

    return count;
}

static int read_fs_line(struct fs_file_t *file, char *buf, size_t buf_size)
{
    size_t pos = 0;
    char ch;

    while (pos + 1 < buf_size)
    {
        ssize_t r = fs_read(file, &ch, 1);
        if (r < 0)
        {
            return (int)r;
        }
        if (r == 0)
        {
            return (pos > 0) ? (int)pos : 0;
        }
        if (ch == '\r')
        {
            continue;
        }
        if (ch == '\n')
        {
            break;
        }
        buf[pos++] = ch;
    }

    buf[pos] = '\0';
    return (int)pos;
}

/*
 * Convert /SD:/import.csv (matching Web App CSV export columns:
 *   id,timestamp,priority,source,destination,class,service,command,seq,len,summary,payload_hex)
 * into JSONL records appended to /SD:/deos_log.jsonl, logging imported rows and
 * renaming import.csv -> import.csv.done so it is imported only once.
 */
static void import_csv_to_jsonl(void)
{
    struct fs_dirent entry;
    if (fs_stat(SD_IMPORT_CSV_PATH, &entry) != 0)
    {
        return;
    }

    struct fs_file_t csv_file;
    fs_file_t_init(&csv_file);
    if (fs_open(&csv_file, SD_IMPORT_CSV_PATH, FS_O_READ) != 0)
    {
        LOG_WRN("Failed to open %s for CSV import", SD_IMPORT_CSV_PATH);
        return;
    }

    LOG_INF("Found %s — converting CSV records to JSONL and appending to %s",
            SD_IMPORT_CSV_PATH, SD_LOG_FILE_PATH);

    char line[320];
    char hex_clean[(DEOS_MAX_PAYLOAD_LEN * 2) + 1];
    char json_out[384];
    uint32_t imported = 0;
    bool first_line = true;

    while (1)
    {
        int r = read_fs_line(&csv_file, line, sizeof(line));
        if (r <= 0)
        {
            break;
        }
        if (first_line)
        {
            first_line = false;
            /* Skip CSV header row */
            if (strstr(line, "timestamp") != NULL || strstr(line, "source") != NULL)
            {
                continue;
            }
        }

        char *cols[12] = { 0 };
        int ncols = split_csv_line(line, cols, 12);
        if (ncols < 10)
        {
            continue;
        }

        const char *ts_str = cols[1];
        const char *prio_name = cols[2];
        const char *src_name = cols[3];
        const char *dst_name = cols[4];
        const char *cls_name = cols[5];
        const char *svc_name = cols[6];
        const char *cmd_name = cols[7];
        unsigned seq = (unsigned)strtoul(cols[8], NULL, 10);
        unsigned len = (unsigned)strtoul(cols[9], NULL, 10);
        const char *raw_hex = (ncols >= 12) ? cols[11] : "";

        normalize_hex(raw_hex, hex_clean, sizeof(hex_clean));

        int n = snprintf(
            json_out,
            sizeof(json_out),
            "{\"type\":\"csv_import\",\"ts\":\"%s\",\"dir\":\"rx\",\"prio_name\":\"%s\","
            "\"src_name\":\"%s\",\"dst_name\":\"%s\",\"cls_name\":\"%s\","
            "\"svc_name\":\"%s\",\"cmd_name\":\"%s\",\"seq\":%u,\"len\":%u,\"hex\":\"%s\"}\n",
            ts_str, prio_name, src_name, dst_name, cls_name, svc_name, cmd_name,
            seq, len, hex_clean);

        if (n > 0 && (size_t)n < sizeof(json_out))
        {
            if (fs_write(&log_file, json_out, (size_t)n) > 0)
            {
                imported++;
                LOG_INF("CSV->JSONL #%u | %s %s->%s %s.%s seq=%u len=%u",
                        imported, ts_str, src_name, dst_name, svc_name, cmd_name, seq, len);
            }
        }
    }

    (void)fs_close(&csv_file);
    (void)fs_sync(&log_file);

    /* Remove previous .done if present, then rename import.csv -> import.csv.done */
    (void)fs_unlink(SD_IMPORT_CSV_DONE_PATH);
    if (fs_rename(SD_IMPORT_CSV_PATH, SD_IMPORT_CSV_DONE_PATH) == 0)
    {
        LOG_INF("CSV import complete: %u record(s) appended to %s (renamed to %s)",
                imported, SD_LOG_FILE_PATH, SD_IMPORT_CSV_DONE_PATH);
    }
    else
    {
        LOG_WRN("CSV import appended %u record(s), but failed to rename %s",
                imported, SD_IMPORT_CSV_PATH);
    }
}

static void sd_logger_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    struct sd_log_entry entry;
    char hex_buf[(DEOS_MAX_PAYLOAD_LEN * 2) + 1];
    char line_buf[360];
    uint32_t unsynced = 0;

    while (1)
    {
        int ret = k_msgq_get(&sd_log_msgq, &entry, K_MSEC(SD_LOG_IDLE_SYNC_MS));
        if (ret == -EAGAIN)
        {
            if (unsynced > 0)
            {
                (void)fs_sync(&log_file);
                unsynced = 0;
            }
            continue;
        }
        if (ret != 0)
        {
            continue;
        }

        atomic_val_t drops = atomic_set(&sd_drop_count, 0);
        if (drops > 0)
        {
            LOG_WRN("SD log queue overflow: dropped %ld frame(s)", (long)drops);
        }

        const deos_message_t *m = &entry.msg;
        uint8_t plen = (m->payload_len <= DEOS_MAX_PAYLOAD_LEN) ? m->payload_len : DEOS_MAX_PAYLOAD_LEN;
        bytes_to_hex(m->payload, plen, hex_buf, sizeof(hex_buf));

        int n = snprintf(
            line_buf,
            sizeof(line_buf),
            "{\"ts_ms\":%lld,\"dir\":\"%s\",\"prio\":%u,\"cls\":%u,\"svc\":%u,"
            "\"src\":%u,\"dst\":%u,\"cmd\":%u,\"seq\":%u,\"ver\":%u,\"len\":%u,"
            "\"src_name\":\"%s\",\"dst_name\":\"%s\",\"svc_name\":\"%s\",\"cmd_name\":\"%s\","
            "\"hex\":\"%s\"}\n",
            (long long)entry.ts_ms,
            entry.is_tx ? "tx" : "rx",
            (unsigned)m->priority,
            (unsigned)m->message_class,
            (unsigned)m->service,
            (unsigned)m->source,
            (unsigned)m->destination,
            (unsigned)m->command,
            (unsigned)m->sequence,
            (unsigned)m->version,
            (unsigned)plen,
            deos_node_name((uint8_t)m->source),
            deos_node_name((uint8_t)m->destination),
            deos_service_name((uint8_t)m->service),
            deos_command_name((uint8_t)m->service, m->command),
            hex_buf);

        if (n > 0 && (size_t)n < sizeof(line_buf))
        {
            ssize_t written = fs_write(&log_file, line_buf, (size_t)n);
            if (written < 0)
            {
                LOG_ERR("SD fs_write failed (%d); disabling SD logger", (int)written);
                atomic_set(&sd_active, 0);
                (void)fs_close(&log_file);
                return;
            }
            unsynced++;
            if (unsynced >= SD_LOG_SYNC_EVERY_N)
            {
                (void)fs_sync(&log_file);
                unsynced = 0;
            }
        }
    }
}

int sd_logger_init(void)
{
    int ret = disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_CTRL_INIT, NULL);
    if (ret != 0)
    {
        LOG_WRN("microSD card not detected (disk init=%d); continuing without SD logging", ret);
        return ret;
    }

    ret = fs_mount(&sd_mp);
    if (ret != 0)
    {
        LOG_WRN("Failed to mount FATFS on %s (%d); continuing without SD logging", SD_MOUNT_POINT, ret);
        return ret;
    }

    fs_file_t_init(&log_file);
    ret = fs_open(&log_file, SD_LOG_FILE_PATH, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
    if (ret != 0)
    {
        LOG_ERR("Failed to open %s (%d)", SD_LOG_FILE_PATH, ret);
        (void)fs_unmount(&sd_mp);
        return ret;
    }

    /* Convert & append any pending /SD:/import.csv into /SD:/deos_log.jsonl first */
    import_csv_to_jsonl();

    /* Append a session boundary marker so past sessions stay preserved */
    char marker[128];
    int n = snprintf(marker, sizeof(marker),
                     "{\"type\":\"session_start\",\"ts_ms\":%lld,\"ver\":%u}\n",
                     (long long)k_uptime_get(), (unsigned)DEOS_PROTOCOL_VERSION);
    if (n > 0 && (size_t)n < sizeof(marker))
    {
        (void)fs_write(&log_file, marker, (size_t)n);
        (void)fs_sync(&log_file);
    }

    atomic_set(&sd_active, 1);

    k_thread_create(&sd_log_thread_data,
                    sd_log_stack,
                    K_THREAD_STACK_SIZEOF(sd_log_stack),
                    sd_logger_thread_fn,
                    NULL, NULL, NULL,
                    SD_LOG_THREAD_PRIO, 0, K_NO_WAIT);
    k_thread_name_set(&sd_log_thread_data, "sd_logger");

    LOG_INF("SD JSONL logger active (appending to %s)", SD_LOG_FILE_PATH);
    return 0;
}

void sd_logger_enqueue(const deos_message_t *msg, bool is_tx)
{
    if (!msg || atomic_get(&sd_active) == 0)
    {
        return;
    }

    struct sd_log_entry entry = {
        .ts_ms = k_uptime_get(),
        .is_tx = is_tx,
        .msg = *msg,
    };

    if (k_msgq_put(&sd_log_msgq, &entry, K_NO_WAIT) != 0)
    {
        atomic_inc(&sd_drop_count);
    }
}

bool sd_logger_is_active(void)
{
    return atomic_get(&sd_active) != 0;
}
