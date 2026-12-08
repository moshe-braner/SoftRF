/*
 * Protocol.h
 * Copyright (C) 2017-2021 Linar Yusupov
 *
 * Modified and moved here by Moshe Braner (LMIC & BASICMAC abandoned)  
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "../../../SoftRF.h"

enum
{
	RF_PROTOCOL_NONE      = 0,
	RF_PROTOCOL_OGNTP     = 1,    /* Open Glider Network tracker */
	RF_PROTOCOL_P3I       = 2,    /* PilotAware = ADS-L LDR O-Band */
	RF_PROTOCOL_ADSB_1090 = 3,    /* ADS-B 1090ES */
	RF_PROTOCOL_ADSB_UAT  = 4,    /* ADS-B UAT */
	RF_PROTOCOL_FANET     = 5,    /* Skytraxx */
	RF_PROTOCOL_LEGACY    = 6,    /* Air V6 */
	RF_PROTOCOL_LATEST    = 7,    /* new 2024 protocol */
	RF_PROTOCOL_ADSL      = 8,    /* ADS-L on OGNTP frequency */
	RF_PROTOCOL_GDL90     = 9,    /* from external device */
	RF_PROTOCOL_FLR_ADSL  = 0xD   /* dual-protocol reception with a short syncword */
};

#define RF_PROTOCOL_PAW RF_PROTOCOL_P3I

enum
{
  RF_SINGLE_PROTOCOL,
  RF_FLR_ADSL,         // true dual-protocol reception
  RF_FLR_FANET,        // time-slots - FLR rx in Slot 0
  RF_FANET_FLR,        // time-slots - no FLR rx unless flr_adsl
  RF_FLR_PAW,          // time-slots
  RF_FLR_ADSB,         // time-slots
  RF_ADSL_ADSB,        // time-slots
  RF_FANET_PAW,        // alternating seconds
  RF_PAW_FANET,        // alternating seconds
  RF_FANET_ADSB,       // alternating seconds
  RF_PAW_ADSB,         // alternating seconds
};

enum
{
	RF_MODULATION_TYPE_2FSK,
	RF_MODULATION_TYPE_LORA,
	RF_MODULATION_TYPE_PPM
};

enum
{
	RF_PREAMBLE_TYPE_55,
	RF_PREAMBLE_TYPE_AA
};

enum
{
	RF_CHECKSUM_TYPE_NONE,
	RF_CHECKSUM_TYPE_CCITT_FFFF,
	RF_CHECKSUM_TYPE_CCITT_0000,
	RF_CHECKSUM_TYPE_CCITT_1D02,
	RF_CHECKSUM_TYPE_GALLAGER,
	RF_CHECKSUM_TYPE_CRC8_107,
	RF_CHECKSUM_TYPE_RS,
	RF_CHECKSUM_TYPE_CRC_MODES
};

enum
{
	RF_BITRATE_38400 = 38400,
	RF_BITRATE_100KBPS = 100000,
	RF_BITRATE_200KBPS = 200000,
	RF_BITRATE_1042KBPS = 1042000,
	RF_BITRATE_2000KBPS = 2000000
};

enum
{
	RF_FREQUENCY_DEVIATION_NONE = 0,
	RF_FREQUENCY_DEVIATION_12_5KHZ = 12500,
	RF_FREQUENCY_DEVIATION_25KHZ = 25000,
	RF_FREQUENCY_DEVIATION_50KHZ = 50000,
	RF_FREQUENCY_DEVIATION_625KHZ = 625000
};

enum
{
	RF_WHITENING_NONE,
	RF_WHITENING_MANCHESTER,
	RF_WHITENING_PN9,
	RF_WHITENING_NICERF
};

enum
{
	RF_PAYLOAD_DIRECT,
	RF_PAYLOAD_INVERTED
};

// the symobls are SSB but the values are DSB:
enum
{
	RF_RX_BANDWIDTH_SS_25KHZ = 50000,
	RF_RX_BANDWIDTH_SS_50KHZ = 100000,
	RF_RX_BANDWIDTH_SS_62KHZ = 125000,
	RF_RX_BANDWIDTH_SS_100KHZ = 200000,
	RF_RX_BANDWIDTH_SS_125KHZ = 250000,
	RF_RX_BANDWIDTH_SS_166KHZ = 333000,
	RF_RX_BANDWIDTH_SS_200KHZ = 400000,
	RF_RX_BANDWIDTH_SS_250KHZ = 500000,
	RF_RX_BANDWIDTH_SS_1567KHZ = 3134000
};

enum
{
	RF_TIMING_INTERVAL,
	RF_TIMING_2SLOTS_PPS_SYNC
};

#define RF_MAX_SYNC_WORD_SIZE  8

typedef struct tslot_struct {
    uint16_t   begin;
    uint16_t   end;
} tslot_t;

typedef struct RF_PROTOCOL {
    const char name[10];
    uint8_t    type;
    uint8_t    modulation_type;
    uint8_t    preamble_type;
    uint8_t    preamble_size;
    uint8_t    syncword[RF_MAX_SYNC_WORD_SIZE];
    uint8_t    syncword_size;
    uint8_t    syncword_skip;   // ignore these many leading bytes when receiving
    uint32_t   net_id;
    uint8_t    payload_type;
    uint8_t    payload_size;
    uint8_t    payload_offset;
    uint8_t    crc_type;
    uint8_t    crc_size;

    uint32_t   bitrate;
    uint32_t   deviation;
    uint8_t    whitening;
    uint32_t   bandwidth;

    uint8_t    air_time;

    bool   (*decode)(void *, container_t *, ufo_t *);
    size_t (*encode)(void *, container_t *);

    uint8_t    tm_type;
    uint16_t   tx_interval_min;
    uint16_t   tx_interval_max;
    tslot_t    slot0;
    tslot_t    slot1;
} rf_proto_desc_t;

#endif /* PROTOCOL_H */
