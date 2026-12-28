/*
 * Protocol_ADSL.cpp
 *
 * Encoder and decoder for ADS-L SRD-860 radio protocol
 * Copyright (C) 2024-2025 Linar Yusupov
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

/*
 * Issue 1:
 * https://www.easa.europa.eu/sites/default/files/dfu/ads-l_4_srd860_issue_1.pdf
 */

#include <stdint.h>

#include "protocol.h"
#include <TimeLib.h>

#include "../../SoftRF.h"
#include "../../TrafficHelper.h"
#include "../../driver/RF.h"
#include "../../driver/GNSS.h"
#include "../../driver/Settings.h"
#include "../../system/Time.h"
#include "Legacy.h"
//#include "FANET.h"

// forward declarations
bool adsl_decode(void *pkt, container_t *this_aircraft, ufo_t *fop);
size_t adsl_encode(void *pkt, container_t *this_aircraft);

const rf_proto_desc_t adsl_proto_desc = {
  .name            = {'A','D','S','-','L', 0},
  .type            = RF_PROTOCOL_ADSL,
  .modulation_type = RF_MODULATION_TYPE_2FSK,
  .preamble_type   = ADSL_PREAMBLE_TYPE,
  .preamble_size   = ADSL_PREAMBLE_SIZE,
  .syncword        = ADSL_SYNCWORD,
  .syncword_size   = ADSL_SYNCWORD_SIZE,
  .syncword_skip   = ADSL_SYNCWORD_SKIP,
  .net_id          = 0x0000, /* not in use */
  .payload_type    = RF_PAYLOAD_INVERTED,
  .payload_size    = ADSL_PAYLOAD_SIZE,  // 21
  .payload_offset  = 0,
  .crc_type        = ADSL_CRC_TYPE,
  .crc_size        = ADSL_CRC_SIZE,      // 3

  .bitrate         = RF_BITRATE_100KBPS,
  .deviation       = RF_FREQUENCY_DEVIATION_50KHZ,
  .whitening       = RF_WHITENING_MANCHESTER,
  .bandwidth       = RF_RX_BANDWIDTH_SS_125KHZ,

  .air_time        = ADSL_AIR_TIME,

  .decode          = &adsl_decode,
  .encode          = &adsl_encode,

#if defined(USE_TIME_SLOTS)
  .tm_type         = RF_TIMING_2SLOTS_PPS_SYNC,
#else
  .tm_type         = RF_TIMING_INTERVAL,
#endif
  .tx_interval_min = ADSL_TX_INTERVAL_MIN,
  .tx_interval_max = ADSL_TX_INTERVAL_MAX,
  .slot0           = {400,  800},
  .slot1           = {800, 1200}
};

/*
const rf_proto_desc_t uplink_proto_desc = {
  .name            = {'U','P','L','I','N','K', 0},
  .type            = RF_PROTOCOL_ADSL,
  .modulation_type = RF_MODULATION_TYPE_2FSK,
  .preamble_type   = RF_PREAMBLE_TYPE_AA,
  .preamble_size   = UPLINK_PREAMBLE_SIZE,
  .syncword        = UPLINK_SYNCWORD,
  .syncword_size   = UPLINK_SYNCWORD_SIZE,
  .syncword_skip   = UPLINK_SYNCWORD_SKIP,
  .net_id          = 0x0000,
  .payload_type    = RF_PAYLOAD_DIRECT,
  .payload_size    = ADSL_PAYLOAD_SIZE + ADSL_CRC_SIZE,
  .payload_offset  = 0,
  .crc_type        = ADSL_CRC_TYPE,
  .crc_size        = 0,

  .bitrate         = RF_BITRATE_200KBPS,
  .deviation       = RF_FREQUENCY_DEVIATION_50KHZ,
  .whitening       = RF_WHITENING_NONE,
  .bandwidth       = RF_RX_BANDWIDTH_SS_250KHZ,

  .air_time        = UPLINK_AIR_TIME,

  .tm_type         = RF_TIMING_2SLOTS_PPS_SYNC,
  .tx_interval_min = ADSL_TX_INTERVAL_MIN,
  .tx_interval_max = ADSL_TX_INTERVAL_MAX,
  .slot0           = {200, 450},
  .slot1           = {0, 0}
};
*/

GPS_Position pos;
ADSL_Packet  adsl_r __attribute__((aligned(sizeof(uint32_t)))); /* Rx */
ADSL_Packet  adsl_t __attribute__((aligned(sizeof(uint32_t)))); /* Tx */

void adsl_init()
{
  pos.Clear();
}

void adsl_fini()
{

}

bool adsl_decode(void *pkt, container_t *this_aircraft, ufo_t *fop) {

  uint8_t *ptr = (uint8_t *) pkt;

  adsl_r.Init();
  adsl_r.Version = *ptr;
  ptr += sizeof(ADSL_Packet::Version);

  for (int Idx=0; Idx<5; Idx++) {
    adsl_r.Word[Idx] = adsl_r.get4bytes(ptr + Idx * sizeof(adsl_r.Word[0]));
  }

  adsl_r.Descramble();

  fop->protocol = RF_PROTOCOL_ADSL;
  fop->addr     = adsl_r.getAddress();
  bool relayed  = adsl_r.getRelay();
  bool traffic  = adsl_r.isPosition();

  if (fop->addr == settings->ignore_id)
      return false;                  /* ID told in settings to ignore */

  if (fop->addr == ThisAircraft.addr) {
      if (ground_status == GROUND_STATUS_NEED_RIDE
      ||  ground_status >= GROUND_STATUS_NEED_TECH) {   // landed-out mode
          // if "seeing itself" is via requested relay, show it
          // Serial.println("Received own ID - relayed as landed out");
      } else {
          if (traffic && (! relayed))
              Serial.println("warning: received same ID as this aircraft");
          return false;
      }
  }

  if (adsl_r.isTelemetry()) {
      char callsign[16];
      uint8_t len = adsl_r.getInfo(callsign, 5);
      if (len > 0)
          Traffic_Update_Callsign(fop->addr, callsign, (size_t) (len+1));
      return false;   // telemetry/info packets are not position traffic
  }

  if (!traffic)
      return false;

  for (int i=0; i < MAX_TRACKING_OBJECTS; i++) {
    if (excess[i].addr == fop->addr)        // known as far and not tracked
        return false;
    container_t *cip = &Container[i];
    if (cip->addr == fop->addr) {
      if (cip->protocol == RF_PROTOCOL_LATEST
          && OurTime <= cip->timestamp + EXPORT_EXPIRATION_TIME) {
                    // 5s - not ENTRY_EXPIRATION_TIME (30s)
                    // since that takes too long after reception drops out
          // already tracked via other means
          //Serial.println("ADSL traffic also seen via Latest, ignore");
          return false;
      }
      if (RF_last_crc != 0 && RF_last_crc == cip->last_crc) {
          //Serial.println("duplicate packet");
          return false;
      }
      break;
    }
  }
  fop->last_crc = RF_last_crc;

  fop->latitude  = adsl_r.FNTtoFloat(adsl_r.getLat());
  fop->longitude = adsl_r.FNTtoFloat(adsl_r.getLon());
  fop->altitude  = (float) adsl_r.getAlt();
  fop->pressure_altitude = 0; /* TBD */
  fop->aircraft_type = adsl_r.getAcftTypeOGN();
  fop->course    = (45.0/0x40) * adsl_r.getTrack();
  fop->speed     = (0.25/ _GPS_MPS_PER_KNOT) * adsl_r.getSpeed();
  fop->vs        = (0.125 * _GPS_FEET_PER_METER * 60.0) * adsl_r.getClimb();
  fop->hdop      = adsl_r.getHorAccur();

  fop->addr_type = adsl_r.getAddrTypeOGN();
  fop->timestamp = (uint32_t) RF_time;      // this_aircraft->timestamp;
  fop->gnsstime_ms = ref_time_ms;           // <<< was millis();

  fop->airborne = (adsl_r.FlightState != 1);    // >>> ads-l.h lacks a method to read the "flight state" field?

  fop->stealth   = 0;
  fop->no_track  = 0;
  fop->relayed   = relayed;

  return true;
}

size_t adsl_encode(void *pkt, container_t *aircraft) {

  pos.Latitude  = (int32_t) (aircraft->latitude * 600000);
  pos.Longitude = (int32_t) (aircraft->longitude * 600000);
  pos.Altitude  = (int32_t) (aircraft->altitude * 10);        // height above ellipsoid
  if (aircraft->pressure_altitude != 0.0)
    pos.StdAltitude = (int32_t) (aircraft->pressure_altitude * 10);
  pos.ClimbRate = aircraft->stealth ?
                    0 : (int32_t) (aircraft->vs * (1.0 / (_GPS_FEET_PER_METER * 6.0)));
  pos.Heading = (int16_t) (aircraft->course * 10);
  pos.Speed   = (int16_t) (aircraft->speed * (10.0 * _GPS_MPS_PER_KNOT));
  pos.HDOP    = (uint8_t) (aircraft->hdop / 10);

  int second = gnss.time.second();
  if (leap_seconds_correction != 0) {
      second -= (int) leap_seconds_correction;
      if (second < 0)   second += 60;
      if (second > 59)  second -= 60;
  }
  pos.Sec     = second;
  pos.FracSec = 0;    // gnss.time.centisecond() is empty

  adsl_t.Init();   // this implicitly sets the "type" to 0x02 i.e. iConspicuity

  adsl_t.setAddress(aircraft->addr);

  uint8_t aircraft_type = aircraft->aircraft_type;

  if (aircraft != &ThisAircraft) {   // relaying another aircraft
      adsl_t.setAddrTypeOGN(aircraft->addr_type);
      adsl_t.setRelay(1);
  } else {
      // if not airborne, transmit only once in 8 seconds
      if (ThisAircraft.airborne == 0 && ThisAircraft.timestamp < ThisAircraft.positiontime + 8 && (! test_mode)) {
          RF_Transmit_Postpone(false);
          return 0;
      }
      ThisAircraft.positiontime = ThisAircraft.timestamp;
      uint8_t addr_type = settings->id_method;
      if (addr_type == ADDR_TYPE_FANET || addr_type == ADDR_TYPE_OVERRIDE)
          addr_type = ADDR_TYPE_FLARM;
      adsl_t.setAddrTypeOGN(addr_type);
      adsl_t.setRelay(0);
      if (ground_status == GROUND_STATUS_NEED_RIDE)
          aircraft_type = AIRCRAFT_TYPE_UNKNOWN;        // mark this aircraft as landed-out
  }

  if (aircraft_type == AIRCRAFT_TYPE_WINCH) {
      aircraft_type = AIRCRAFT_TYPE_STATIC;
      adsl_t.FlightState = 2;   // pretend to be airborne (with variable altitude)
  } else {
      adsl_t.FlightState = (aircraft->airborne? 2 : 1);
  }

  adsl_t.setAcftTypeOGN((int16_t) aircraft_type);

  pos.Encode(adsl_t);
  adsl_t.Scramble();
  //adsl_t.setCRC();
  // use table-driven version instead:
  uint32_t crc = calc_adsl_crc((const uint8_t *)&adsl_t.Version, (uint8_t)ADSL_PAYLOAD_SIZE);
  adsl_t.CRC24[0]=crc>>16;
  adsl_t.CRC24[1]=crc>>8;
  adsl_t.CRC24[2]=crc;

  memcpy((void *) pkt, &adsl_t.Version, adsl_t.Length);

  return (adsl_t.Length);
}
