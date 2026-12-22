#pragma once

/*
 * Fren CAN protokolu ve kali psyon sabitleri. Butun ayarlar bu baslikta.
 * Class=0x2 ve Service=0x03 gecici degerlerdir; ICD ile dogrula.
 */

#include <stdint.h>

/* --- CAN komut bayraklari: toplama/alim kodu daha once kullanilabilir --- */
#define BRAKE_CMD_SET_TARGET 0x01U
#define BRAKE_CMD_STATUS_MARKER 0x81U
#define BRAKE_FLAG_EMERGENCY 0x01U
#define BRAKE_FLAG_RESET 0x02U
#define BRAKE_FLAGS_KNOWN (BRAKE_FLAG_EMERGENCY | BRAKE_FLAG_RESET)

/* --- CAN kimlikleri (ID'ler verbatim, ICD ile dogrula) --- */
#define BRAKE_CAN_CMD_ID 0x00831203UL
#define BRAKE_CAN_STATUS_ID 0x0C830012UL
#define BRAKE_CAN_PING_ID 0x01C01203UL
#define BRAKE_CAN_PONG_ID 0x01C00312UL

/* --- Adresler (ICD ile dogrula) --- */
#define BRAKE_NODE_MAIN 0x03U
#define BRAKE_NODE_BRAKE 0x12U
#define BRAKE_NODE_BROADCAST 0x00U

/* --- Durum kodlari --- */
#define BRAKE_STATUS_STANDBY 0U
#define BRAKE_STATUS_NORMAL 1U
#define BRAKE_STATUS_EMERGENCY 2U
#define BRAKE_STATUS_CAN_LOST 3U
#define BRAKE_STATUS_FAULT 4U

#define BRAKE_PROTOCOL_VERSION 0x12U

/* --- Kalibrasyon (ham ADC 212 -> %0, 2310 -> %100) --- */
#define kRawAtZeroPercent 212U
#define kRawAtHundredPercent 2310U
#define kAdcMinRaw 150U
#define kAdcMaxRaw 2370U
#define kAdcMaxValue 4095U

/* --- Kontrol sabitleri --- */
#define kContactStrokePct 0U
#define kCanLossBrakePct 50U
#define kCanTimeoutMs 200U
#define kPositionTolerancePct 2U
#define kRestartDistancePct 4U
#define kStallTimeoutMs 400U
#define kStallMinRawProgress 8U
#define kMoveTimeoutMs 6000U
#define kDirectionRestMs 500U
#define kEmergencyDirectionRestMs 100U
#define kControlPeriodMs 10U
#define kStatusPeriodMs 50U
#define kBrakeFaultSensorBit 0x01U
#define kBrakeFaultStallBit 0x02U
#define kBrakeFaultMotionTimeoutBit 0x04U
#define kBrakeFaultCanLossBit 0x08U
#define kBrakeFaultInvalidMessageBit 0x10U
#define kBrakeFaultGpioBit 0x20U

/* --- Kontrol ciktisi --- */
#define kMotorStop 0U
#define kMotorForward 1U
#define kMotorReverse 2U
