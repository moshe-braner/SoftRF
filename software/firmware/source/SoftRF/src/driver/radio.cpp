/*
 * radio.cpp
 * by Moshe Braner
 *
 * Code to handle the various types of radio modules
 * All modules accessed via the RadioLib library
 *
 * Based in part on radiolib.cpp by Linar Yusupov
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

#if defined(ARDUINO)
#include <SPI.h>
#endif /* ARDUINO */

#include "RF.h"
#include "../system/SoC.h"
#include "../system/Time.h"
#include "../driver/Battery.h"
#include "Settings.h"

#include <RadioLib.h>

#ifndef RadioSPI
#define RadioSPI        SPI
#endif

radio_pinmap radio_pins = {
    .sck  = SOC_UNUSED_PIN,
    .mosi = SOC_UNUSED_PIN,
    .miso = SOC_UNUSED_PIN,
    .nss  = SOC_UNUSED_PIN,
    .rst  = SOC_UNUSED_PIN,
    .irq  = SOC_UNUSED_PIN,
    .irq_sx1276 = SOC_UNUSED_PIN,
    .busy = SOC_UNUSED_PIN,
    .irq_dio = 11,                  // this is the LR2021 DIO, not the ESP32 GPIO
    .Vtcxo = RadioLibTCXOVoltage_t::Voltage1V6
};

radio_pinmap radio2_pins = {
    .sck  = SOC_UNUSED_PIN,   // only used if add-on radio is on a separate SPI bus
    .mosi = SOC_UNUSED_PIN,
    .miso = SOC_UNUSED_PIN,
    .nss  = SOC_UNUSED_PIN,
    .rst  = SOC_UNUSED_PIN,
    .irq  = SOC_UNUSED_PIN,
    .irq_sx1276 = SOC_UNUSED_PIN,
    .busy = SOC_UNUSED_PIN,
    .irq_dio = 11,                                 // default for LR2021
    .Vtcxo = RadioLibTCXOVoltage_t::VoltageNone    // Core2021 with no TCXO
};

static Module *mod;
static PhysicalLayer* phy = NULL;

bool use_hardware_manchester = false;
const rf_proto_desc_t *prev_protocol = NULL;
uint32_t prev_frequency = 0;
int32_t avg_freq_err = 0;
uint32_t radio_setup_time = 0;
bool receive_active = false;
volatile bool receive_complete = false;
uint32_t receive_cb_count = 0;
uint32_t count1090 = 0;
static bool transmit_complete = false;
static size_t pkt_size;

#if defined(ADD_ON_RADIO)
SPIClass Radio2SPI = SPIClass(HSPI);  // for a separate SPI bus for the add-on radio
static Module *mod2;
static PhysicalLayer* phy2 = NULL;
const rf_proto_desc_t *add_on_prev_protocol = NULL;
bool receive2_active = false;
bool main_radio_was_reset = false;
volatile bool receive2_complete = false;
static size_t pkt_size2 = 14;   // pre-set for ADS-B
#endif

static ConfigLoRa_t LORAcfg;
static ConfigFSK_t FSKcfg;
#if defined(INCLUDE_LR2021)
static ConfigOOK_t OOKcfg;
#endif

// FLR, OGNTP & ADSL (MDR) share modulation, skip some radio re-config:
static uint32_t cached_br     = 0;
static uint32_t cached_fdev   = 0;
static uint32_t cached_bw     = 0;
static uint16_t cached_pre_tx = 0;
static uint16_t cached_pre_rx = 0;
static int8_t   cached_pwr    = 99;

// this function is called when a complete packet
// is received by the module
// IMPORTANT: this function MUST be 'void' type
//            and MUST NOT have any arguments!
#if defined(ESP32)
  ICACHE_RAM_ATTR
#endif
void receive_handler(void) {
  receive_complete = true;
}
#if defined(ADD_ON_RADIO)
#if defined(ESP32)
  ICACHE_RAM_ATTR
#endif
void receive2_handler(void) {
  receive2_complete = true;
}
#endif

#if defined(INCLUDE_SX127X)

SX1276  *radio_sx1276;
static bool sx1276_probe(void);
static int16_t sx1276_begin(const rf_proto_desc_t *protocol_ptr);

const rfchip_ops_t sx1276_ops = {
  RF_IC_SX1276,
  "SX127x",
  sx1276_begin
};

bool sx1276_probe()
{
  // on the sx1276 the IRQ is done via DIO0 not DIO1
  // these are different pins on the T-Beam's main board
  Serial.print("probing for sx1276 on CS=");
  Serial.print(radio_pins.nss);
  Serial.print(" IRQ=");
  Serial.print(radio_pins.irq_sx1276);
  Serial.print(" RST=");
  Serial.print(radio_pins.rst);
  Serial.print(" BUSY=");
  Serial.println(radio_pins.busy);
  mod = new Module(radio_pins.nss, radio_pins.irq_sx1276, radio_pins.rst, radio_pins.busy, RadioSPI);
  radio_sx1276 = new SX1276(mod);
  FSKcfg.frequency = RF_FreqPlan.getChanFrequency(0);
  FSKcfg.bitRate = 38400;
  FSKcfg.frequencyDeviation = 12500;
  FSKcfg.receiverBandwidth = 125000;
  FSKcfg.power = 10;
  FSKcfg.preambleLength = 16;
#if defined(ADD_ON_RADIO)
  if (main_radio_was_reset)
      radio_sx1276->warmStart = RADIOLIB_BEGIN_WARM;
  else
#endif
      radio_sx1276->warmStart = RADIOLIB_BEGIN_COLD;
  int state = radio_sx1276->beginFSK(FSKcfg);
  (void)radio_sx1276->setCRC(false);
  if (state == RADIOLIB_ERR_NONE) {
    //Serial.println(F("Found sx1276"));
  } else {
    Serial.println(F("did not find sx1276"));
    delete radio_sx1276;
    delete mod;
    return false;
  }
  use_hardware_manchester = true;   // only on sx1276
  return true;
}

static int16_t sx1276_begin(const rf_proto_desc_t *protocol_ptr)
{
  int16_t rl_state;

  switch (protocol_ptr->modulation_type)
  {
  case RF_MODULATION_TYPE_LORA:
    rl_state = radio_sx1276->begin(LORAcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
    rl_state = radio_sx1276->explicitHeader();     // (now in physical layer)
    (void) radio_sx1276->setCrcFiltering(false);  // <<< this function is only for LORA (?), only in sx127x
              // <<< may or may not need to restore this for compatibility with later radio types?
    break;
  //case RF_MODULATION_TYPE_2FSK:
  default:
    rl_state = radio_sx1276->beginFSK(FSKcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;
    //radio_sx1276->setGain(0);               // 0 = AGC + LNA boost, or 1 (highest gain) - 6
                                              // >>> RadioLib has 0 as default but does not set it for FSK?
                                              //       - actually called from SX1276::beginFSK()
    //radio_sx1276->setAFC(true);             // default is false
    //radio_sx1276->setCRC(0);                  // this is what Pawel calls - now in physical layer
    //radio_sx1276->fixedPacketLengthMode(pkt_size);    // now in physical layer
    (void)radio_sx1276->setCrcFiltering(false);
    break;
  }

  return rl_state;
}

#endif   // sx1276

/******************************************************/

#if defined(INCLUDE_SX126X)

SX1262  *radio_sx1262;
static bool sx1262_probe(void);
static int16_t sx1262_begin(const rf_proto_desc_t *protocol_ptr);

const rfchip_ops_t sx1262_ops = {
  RF_IC_SX1262,
  "SX126x",
  sx1262_begin
};

bool sx1262_probe()
{
#if 0
  switch (hw_info.model)
  {
  case SOFTRF_MODEL_BADGE:
  case SOFTRF_MODEL_PRIME_MK2:
  default:
    radio_pins.Vtcxo = RadioLibTCXOVoltage_t::Voltage1V6;   // already the default
    break;
  }
#endif
  // on the sx1262 the IRQ is done via DIO1 not DIO0
  // these are different pins on the T-Beam's main board
  Serial.print("probing for sx1262 on CS=");
  Serial.print(radio_pins.nss);
  Serial.print(" IRQ=");
  Serial.print(radio_pins.irq);
  Serial.print(" RST=");
  Serial.print(radio_pins.rst);
  Serial.print(" BUSY=");
  Serial.println(radio_pins.busy);
  mod = new Module(radio_pins.nss, radio_pins.irq, radio_pins.rst, radio_pins.busy, RadioSPI);
  radio_sx1262 = new SX1262(mod);
  radio_sx1262->tcxoVoltage = radio_pins.Vtcxo;  // to fit the hardware platform
  //radio_sx1262->irqDioNum = radio_pins.irq_dio; - not settable on the sx1262
  FSKcfg.frequency = RF_FreqPlan.getChanFrequency(0);
  FSKcfg.bitRate = 38400;
  FSKcfg.frequencyDeviation = 12500;
  FSKcfg.receiverBandwidth = 125000;
  FSKcfg.power = 10;
  FSKcfg.preambleLength = 16;
#if defined(ADD_ON_RADIO)
  if (main_radio_was_reset)
      radio_sx1262->warmStart = RADIOLIB_BEGIN_WARM;
  else
#endif
      radio_sx1262->warmStart = RADIOLIB_BEGIN_COLD;
  int state = radio_sx1262->beginFSK(FSKcfg);
  (void)radio_sx1262->setCRC(0);   // (0,0)
  if (state == RADIOLIB_ERR_NONE) {
    //Serial.println(F("Found sx1262"));
  } else {
    Serial.println(F("did not find sx1262"));
    delete radio_sx1262;
    delete mod;
    return false;
  }
  return true;
}

static int16_t sx1262_begin(const rf_proto_desc_t *protocol_ptr)
{
  int16_t rl_state;

  switch (protocol_ptr->modulation_type)
  {
  case RF_MODULATION_TYPE_LORA:
    rl_state = radio_sx1262->begin(LORAcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;
    rl_state = radio_sx1262->explicitHeader();    // (now in physical layer)
    break;
  //case RF_MODULATION_TYPE_2FSK:
  default:
    rl_state = radio_sx1262->beginFSK(FSKcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;
    //rl_state = radio_sx1262->fixedPacketLengthMode(pkt_size);  // now in physical layer
    //rl_state = radio_sx1262->setCRC(0);   // (0,0)             // now in physical layer
    break;
  } 

  return rl_state;
}

#endif // sx1262

/******************************************************/

#if defined(INCLUDE_LR11X0)

LR1110  *radio_lr1110;

static bool lr1110_probe(void);
static int16_t lr1110_begin(const rf_proto_desc_t *protocol_ptr);

const rfchip_ops_t lr1110_ops = {
  RF_IC_LR1110,
  "LR1110",
  lr1110_begin
};

//static uint64_t lr11xx_eui_be = 0xdeadbeefdeadbeef;

#if 0
static const uint32_t rfswitch_dio_pins_hpdtek[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_NC, RADIOLIB_NC, RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_hpdtek[] = {
    // mode                  DIO5  DIO6
    { LR11x0::MODE_STBY,   { LOW,  LOW  } },
    { LR11x0::MODE_RX,     { HIGH, LOW  } },
    { LR11x0::MODE_TX,     { LOW,  HIGH } },
    { LR11x0::MODE_TX_HP,  { LOW,  HIGH } },
    { LR11x0::MODE_TX_HF,  { LOW,  LOW  } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW  } },
    { LR11x0::MODE_WIFI,   { LOW,  LOW  } },
    END_OF_MODE_TABLE,
};
#endif

/* setDioAsRfSwitch(0x0f, 0x0, 0x09, 0x0B, 0x0A, 0x0, 0x4, 0x0) */
static const uint32_t rfswitch_dio_pins_seeed[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_LR11X0_DIO7, RADIOLIB_LR11X0_DIO8,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_seeed[] = {
    // mode                  DIO5  DIO6  DIO7  DIO8
    { LR11x0::MODE_STBY,   { LOW,  LOW,  LOW,  LOW  } },
    // SKY13373
    { LR11x0::MODE_RX,     { HIGH, LOW,  LOW,  HIGH } },
    { LR11x0::MODE_TX,     { HIGH, HIGH, LOW,  HIGH } },
    { LR11x0::MODE_TX_HP,  { LOW,  HIGH, LOW,  HIGH } },
    { LR11x0::MODE_TX_HF,  { LOW,  LOW,  LOW,  LOW  } },
    // BGA524N6
    { LR11x0::MODE_GNSS,   { LOW,  LOW,  HIGH, LOW  } },
    // LC
    { LR11x0::MODE_WIFI,   { LOW,  LOW,  LOW,  LOW  } },
    END_OF_MODE_TABLE,
};

#if 0
/* setDioAsRfSwitch(0x07, 0x0, 0x02, 0x03, 0x01, 0x0, 0x4, 0x0) */
static const uint32_t rfswitch_dio_pins_ebyte[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6, RADIOLIB_LR11X0_DIO7,
    RADIOLIB_NC, RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_ebyte[] = {
    // mode                  DIO5  DIO6  DIO7
    { LR11x0::MODE_STBY,   { LOW,  LOW,  LOW  } },
    { LR11x0::MODE_RX,     { LOW,  HIGH, LOW  } },
    { LR11x0::MODE_TX,     { HIGH, HIGH, LOW  } },
    { LR11x0::MODE_TX_HP,  { HIGH, LOW,  LOW  } },
    { LR11x0::MODE_TX_HF,  { LOW,  LOW,  LOW  } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW,  HIGH } },
    { LR11x0::MODE_WIFI,   { LOW,  LOW,  LOW  } },
    END_OF_MODE_TABLE,
};

/* setDioAsRfSwitch(0x0F, 0x0, 0x0C, 0x08, 0x08, 0x6, 0x0, 0x5) */
static const uint32_t rfswitch_dio_pins_radiomaster[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_LR11X0_DIO7, RADIOLIB_LR11X0_DIO8,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_radiomaster[] = {
    // mode                  DIO5  DIO6  DIO7  DIO8
    { LR11x0::MODE_STBY,   { LOW,  LOW,  LOW,  LOW  } },
    // SKY13373 ( V1-DIO7 V2-DIO8 )
    { LR11x0::MODE_RX,     { LOW,  LOW,  HIGH, HIGH } },
    { LR11x0::MODE_TX,     { LOW,  LOW,  LOW,  HIGH } },
    { LR11x0::MODE_TX_HP,  { LOW,  LOW,  LOW,  HIGH } },
    // AT2401C ( RXEN-DIO5 TXEN-DIO6 )
    { LR11x0::MODE_TX_HF,  { LOW,  HIGH, HIGH, LOW  } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW,  LOW,  LOW  } },
    { LR11x0::MODE_WIFI,   { HIGH, LOW,  HIGH, LOW  } },
    END_OF_MODE_TABLE,
};
#endif

static const uint32_t rfswitch_dio_pins_elecrow[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_NC, RADIOLIB_NC, RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_elecrow[] = {
    // mode                  DIO5  DIO6
    { LR11x0::MODE_STBY,   { LOW,  LOW  } },
    { LR11x0::MODE_RX,     { HIGH, LOW  } },
    { LR11x0::MODE_TX,     { HIGH, HIGH } },
    { LR11x0::MODE_TX_HP,  { LOW,  HIGH } },
    { LR11x0::MODE_TX_HF,  { LOW,  LOW  } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW  } },
    { LR11x0::MODE_WIFI,   { LOW,  LOW  } },
    END_OF_MODE_TABLE,
};

#if 0
static const uint32_t rfswitch_dio_pins_lilygo[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    10 /* SOC_GPIO_PIN_ELRS_HF_RX */, 14 /* SOC_GPIO_PIN_ELRS_HF_TX */,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_lilygo[] = {
    // mode                  DIO5  DIO6  HF_RX HF_TX
    { LR11x0::MODE_STBY,   { LOW,  LOW,  LOW,  LOW  } },
    { LR11x0::MODE_RX,     { LOW,  HIGH, HIGH, LOW  } },
    { LR11x0::MODE_TX,     { HIGH, LOW,  LOW,  LOW  } },
    { LR11x0::MODE_TX_HP,  { HIGH, LOW,  LOW,  LOW  } },
    { LR11x0::MODE_TX_HF,  { LOW,  LOW,  LOW,  HIGH } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW,  LOW,  LOW  } },
    { LR11x0::MODE_WIFI,   { LOW,  LOW,  LOW,  LOW  } },
    END_OF_MODE_TABLE,
};
#endif

bool lr1110_probe()
{
  switch (hw_info.model)
  {
  case SOFTRF_MODEL_BADGE:          // <<< this is why this cannot be moved to nRF52.cpp
  case SOFTRF_MODEL_PRIME_MK3:
    // HPDTeK HPD-16E
    // LR1121 TCXO Voltage 2.85~3.15V
    radio_pins.Vtcxo = RadioLibTCXOVoltage_t::Voltage3V0;
    break;

  case SOFTRF_MODEL_POCKET:
    // Elecrow Thinknode M3
    radio_pins.Vtcxo = RadioLibTCXOVoltage_t::Voltage3V3;
    break;

  case SOFTRF_MODEL_CARD:
    // Seeed T1000E
  default:
    //radio_pins.Vtcxo = Voltage1V6;
    break;
  }

  Serial.print("probing for LR1110 on CS=");
  Serial.print(radio_pins.nss);
  Serial.print(" IRQ=");
  Serial.print(radio_pins.irq);
  Serial.print(" RST=");
  Serial.print(radio_pins.rst);
  Serial.print(" BUSY=");
  Serial.println(radio_pins.busy);
  mod = new Module(radio_pins.nss, radio_pins.irq, radio_pins.rst, radio_pins.busy, RadioSPI);
  radio_lr1110 = new LR1110(mod);
  radio_lr1110->tcxoVoltage = radio_pins.Vtcxo;
  //radio_lr1110->irqDioNum = radio_pins.irq_dio;  // no such member in LR1110
  FSKcfg.frequency = RF_FreqPlan.getChanFrequency(0);
  FSKcfg.bitRate = 38400;
  FSKcfg.frequencyDeviation = 12500;
  FSKcfg.receiverBandwidth = 125000;
  FSKcfg.power = 10;
  FSKcfg.preambleLength = 16;
#if defined(ADD_ON_RADIO)
  if (main_radio_was_reset)
      radio_lr1110->warmStart = RADIOLIB_BEGIN_WARM;
  else
#endif
      radio_lr1110->warmStart = RADIOLIB_BEGIN_COLD;
  int state = radio_lr1110->beginGFSK(FSKcfg);
  (void)radio_lr1110->setCRC(0);
  if (state == RADIOLIB_ERR_NONE) {
    //Serial.println(F("Found LR1110"));
  } else {
    Serial.println(F("did not find LR1110"));
    delete radio_lr1110;
    delete mod;
    return false;
  }

  switch (hw_info.model)
  {
  //case SOFTRF_MODEL_BADGE:
  //case SOFTRF_MODEL_PRIME_MK3:
  //  radio_lr1110->setRfSwitchTable(rfswitch_dio_pins_hpdtek, rfswitch_table_hpdtek);
  //  break;
  case SOFTRF_MODEL_CARD:
    radio_lr1110->setRfSwitchTable(rfswitch_dio_pins_seeed, rfswitch_table_seeed);
    break;
  case SOFTRF_MODEL_POCKET:
    radio_lr1110->setRfSwitchTable(rfswitch_dio_pins_elecrow, rfswitch_table_elecrow);
    break;
  }         // end of switch (hw_info.model)

  return true;
}

static int16_t lr1110_begin(const rf_proto_desc_t *protocol_ptr)
{
  int16_t rl_state;

  //bool high = (current_frequency > 1000.0f) ; /* above 1GHz */
  // - not clear how RadioLib 8.x handles the "high" band
  // - but this is of no importance for now, since we only use the low band

  switch (protocol_ptr->modulation_type)
  {
  case RF_MODULATION_TYPE_LORA:
    rl_state = radio_lr1110->begin(LORAcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;
    rl_state = radio_lr1110->explicitHeader();    // (now in physical layer)
    break;
  //case RF_MODULATION_TYPE_2FSK:
  default:
    rl_state = radio_lr1110->beginGFSK(FSKcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;
    //rl_state = radio_lr1110->fixedPacketLengthMode(pkt_size);  // now in physical layer
    //rl_state = radio_lr1110->setCRC(0);                        // now in physical layer
    rl_state = radio_lr1110->disableAddressFiltering();

#if 0
// can skip these here if can do this via phy->
    if (protocol_ptr->type == RF_PROTOCOL_P3I)
        radio_lr1110->setDataShaping(RADIOLIB_SHAPING_1_0);
    else // if (protocol_ptr->type == RF_PROTOCOL_ADSL)
        radio_lr1110->setDataShaping(RADIOLIB_SHAPING_0_5);

    rl_state = radio_lr1110->setEncoding(RADIOLIB_ENCODING_NRZ);
// through here
#endif
    rl_state = radio_lr1110->setRxBoostedGainMode(true);
    break;
  }

  return rl_state;
}

#endif /* LR11XX */

/******************************************************/

#if defined(INCLUDE_LR2021)

//#include <fec.h>

/*
 * DF17 Rx optimization method:
 *
 * 0 - without optimization
 * 1 - DF17 sync word
 * 2 - DF17 OOK detection word
 * 3 - enhanced version
 */
//#define OPT_DF17 3

uint8_t opt_df17 = 0;

// forward declaration
static int16_t lr2021_begin(const rf_proto_desc_t *protocol_ptr);

const rfchip_ops_t lr2021_ops = {
  RF_IC_LR2021,
  "LR2021",
  lr2021_begin
};
LR2021  *radio_lr2021;

#if defined(ADD_ON_RADIO)
LR2021  *radio2_lr2021;
#endif

//static uint64_t lr2021_eui_be = 0xdeadbeefdeadbeef;

// the Seeed X1 RFswitch map is empty
// can use it for any switchless module

static const uint32_t rfswitch_dio_pins_seeed_x1[] = {
    RADIOLIB_NC, RADIOLIB_NC,
    RADIOLIB_NC, RADIOLIB_NC,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_seeed_x1[] = {
    // mode
    { LR2021::MODE_STBY,   { } },
    { LR2021::MODE_RX,     { } },
    { LR2021::MODE_TX,     { } },
    { LR2021::MODE_RX_HF,  { } },
    { LR2021::MODE_TX_HF,  { } },
    LR2021::MODE_END_OF_TABLE,
};

#if 0

// >>> not clear if either of these fit the production LR2021 module from LilyGo:

/* LilyGO T-LR2021 V0.2 */
static const uint32_t rfswitch_dio_pins_MXD8721_V02[] = {
    RADIOLIB_LR2021_DIO5, RADIOLIB_LR2021_DIO6,
    RADIOLIB_NC, RADIOLIB_NC, RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_MXD8721_V02[] = {
    // mode                  DIO5  DIO6
    { LR2021::MODE_STBY,   { LOW,  LOW  } },
    { LR2021::MODE_RX,     { LOW,  HIGH } },
    { LR2021::MODE_TX,     { LOW,  HIGH } },
    { LR2021::MODE_RX_HF,  { HIGH, LOW  } },
    { LR2021::MODE_TX_HF,  { HIGH, LOW  } },
    LR2021::MODE_END_OF_TABLE,
};

/* LilyGO T-LR2021 V0.3 */
static const uint32_t rfswitch_dio_pins_MXD8721_V03[] = {
    RADIOLIB_LR2021_DIO6, RADIOLIB_LR2021_DIO7,
    RADIOLIB_LR2021_DIO8, RADIOLIB_LR2021_DIO10,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_MXD8721_V03[] = {
    // mode                  DIO6  DIO7  DIO8  DIO10
    { LR2021::MODE_STBY,   { LOW,  LOW,  LOW,  LOW  } },
    { LR2021::MODE_RX,     { LOW,  LOW,  HIGH, LOW  } },
    { LR2021::MODE_TX,     { LOW,  LOW,  HIGH, LOW  } },
    { LR2021::MODE_RX_HF,  { HIGH, LOW,  LOW,  HIGH } },
    { LR2021::MODE_TX_HF,  { LOW,  HIGH, LOW,  HIGH } },
    LR2021::MODE_END_OF_TABLE,
};

#endif

static bool add_on_radio_pins_ok = false;

void reserve_radio2_pins()
{
#if defined(ADD_ON_RADIO)
    if (hw_info.model != SOFTRF_MODEL_PRIME_MK2)
        return;
    // cannot do the following in ESP32 setup() since it needs to read the settings:
    uint8_t add_on_pins = (settings->rx2_type & 0x0F);
    if (add_on_pins <= ADSB_RX_GNS5892)
        return;
    //radio2_pins.irq_dio = 11;       // edit to fit the add-on module
    radio2_pins.rst  = 0;             // this may prevent LR2021 from resetting on power-on?
    if (settings->rx2_type & 0x20)
        radio2_pins.rst = radio_pins.rst;   // shared reset with the primary radio
    radio2_pins.irq  = (hw_info.revision < 8 ? 36 : 39);    // T-Beam v0.x ? VP : VN
    radio2_pins.nss  = 4;
    radio2_pins.busy = 25;
    if (add_on_pins < ADSB_RX_LR2021_4_VN_25_0) {
                       // (add-on radio not sharing SPI bus with on-board radio)
        if (ESP32_pin_reserved(25, false, "radio2 SCK"))   return;
        if (ESP32_pin_reserved(13, false, "radio2 MISO"))  return;
        if (ESP32_pin_reserved( 2, false, "radio2 MOSI"))  return;
        radio2_pins.sck  = 25;
        radio2_pins.miso = 13;
        radio2_pins.mosi =  2;
        radio2_pins.busy = 36;    // VP
    }
    switch (add_on_pins) {
    case ADSB_RX_LR2021_HSPI_4_VN:   // 2  - pins 14,15 remain free (buzzer)
        if (hw_info.revision < 8)
            return;
        //nss2   = 4;
        radio2_pins.irq  = 39;    // VN
        //busy2  = 36;
        //reset2 = 0;
        break;
    case ADSB_RX_LR2021_HSPI_14_15:  // 3  - pins 4,VN remain free (ext GPS sans PPS)
        if (hw_info.revision < 8)
            return;
        radio2_pins.nss  = 14;
        radio2_pins.irq  = 15;
        //busy2  = 36;
        //reset2 = 0;
        break;
    case ADSB_RX_LR2021_HSPI_4_14:   // 4  - can work on V0.7, on v1.x 15,VN remain free
        //nss2   = 4;
        radio2_pins.irq  = 14;
        //busy2  = 36;
        //reset2 = 0;
        break;
    case ADSB_RX_LR2021_4_VN_25_0:   // 5
        //nss2 = 4;
        //irq2 = VN or VP
        //busy2 = 25;   // precludes voice
        //reset2 = 0;
        // can still use a buzzer on pins 14,15 *and* ext GNSS on 13,2,VP, but no SD card
        // on T-Beam v0.x cannot use buzzer (no pin 15) nor ext GNSS PPS (VP taken)
        break;
    case ADSB_RX_LR2021_4_VN_25_13:  // 6
        //nss2 = 4;
        //irq2 = VN or VP
        //busy2 = 25;   // precludes voice
        if (radio2_pins.rst == 0)
            radio2_pins.rst = 13;    // precludes using 13,2 I2C for OLED etc
        // can still use buzzer *or* ext GNSS on pins 14,15,VP, plus SD card on LORA pins + 0
        // on T-Beam v0.x cannot use buzzer nor ext GNSS (no pin 15)
        break;
    case ADSB_RX_LR2021_2_15_14_13:  // 7
        radio2_pins.nss  = 2;
        radio2_pins.irq  = (hw_info.revision < 8 ? 25 : 15);
        radio2_pins.busy = 14;
        if (radio2_pins.rst == 0)
            radio2_pins.rst = 13;    // precludes using 13,2 I2C for OLED etc
        // ext GNSS or Serial2 on VN,4,VP + SD card on LORA pins + voice/strobe, but no buzzer
        // on T-Beam v0.x cannot use voice/strobe nor ext GNSS PPS
        break;
    case ADSB_RX_LR2021_2_13_25_0:   // 8
        radio2_pins.nss  = 2;
        radio2_pins.irq  = 13;
        //busy2 = 25;
        //reset2 = 0;
        break;
    default:
        return;   // add-on radio type not recognized (> 8)
        break;
    }
    if (ESP32_pin_reserved(radio2_pins.nss,  false, "radio2 NSS"))  return;
    digitalWrite(radio2_pins.nss, HIGH);     // prevent a glitch later
    pinMode(radio2_pins.nss, OUTPUT);
    if (ESP32_pin_reserved(radio2_pins.irq,  false, "radio2 IRQ"))  return;
    if (radio2_pins.rst == radio_pins.rst) {
        if (ESP32_pin_reserved(radio2_pins.rst, true, "radio2 RST (shared)"))  return;
    } else {
        if (ESP32_pin_reserved(radio2_pins.rst, false, "radio2 RST"))  return;
    }
    digitalWrite(radio2_pins.rst, HIGH);
    pinMode(radio2_pins.rst, INPUT_PULLUP);
    if (ESP32_pin_reserved(radio2_pins.busy, false, "radio2 BUSY"))  return;
    add_on_radio_pins_ok = true;   // all the add-on radio pins got reserved successfully
#endif
}

static int16_t lr2021_begin_ook(bool add_on)
{
#if RADIOLIB_DEBUG_BASIC
    if (add_on)
        Serial.print(F("[add-on]"));
    Serial.println(F("[lr2021] Initializing OOK"));
#endif

#if defined(ADD_ON_RADIO)
    LR2021 *radio = (add_on? radio2_lr2021 : radio_lr2021);
#else
    LR2021 *radio = radio_lr2021;
#endif
    if (radio == NULL)
        return RADIOLIB_ERR_CHIP_NOT_FOUND;

uint32_t time0 = millis();

    OOKcfg.frequency = 1090000000;
    if (! add_on)
        prev_frequency = current_frequency = 1090000000;
    OOKcfg.bitRate = 2000000;
    OOKcfg.receiverBandwidth = 3076000;
    OOKcfg.power = -9;
    OOKcfg.preambleLength = 16;

//if (phy2->warmStart != RADIOLIB_BEGIN_HOT) {
//Serial.println("...calling radio->beginOOK(not HOT)");
//}
    int16_t rl_state = radio->beginOOK(OOKcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
        return rl_state; 

    if (radio->warmStart != RADIOLIB_BEGIN_HOT) {
        // >>> use the Seeed X1 RFswitch tables which are for switchless designs
        radio->setRfSwitchTable(rfswitch_dio_pins_seeed_x1, rfswitch_table_seeed_x1);
    }

uint32_t time1 = millis();

    //if (protocol_ptr->preamble_size > 0)
    //  rl_state = radio->setPreambleLength(protocol_ptr->preamble_size * 8);
    //radio->setPreambleLength(16);   // the RadioLib example does this (needed for rx?) - already done in beginOOK()

    //rl_state = radio->setDataShaping(RADIOLIB_SHAPING_NONE);   irrelevant since no tx?  also done in beginOOK()

    // best to optimize for strong signals (close enough to matter for collision avoidance)
    uint8_t gain = (settings->gain1090 & 0x0F);
    if (gain > 13)  gain = 0;
    uint8_t boost = ((settings->gain1090 & 0x70) >> 4);
    //if (boost > 7)  boost = 0;
    rl_state  = radio->setGain(gain);    // 1 to 13, where 13 is highest gain, 0 to enable AGC
    rl_state += radio->setRxBoostedGainMode(boost);     // 0 (disabled) to 7 (maximum boost)


uint32_t time2 = millis();

    opt_df17 = settings->set1090 & 0x07;

#if defined(ADD_ON_RADIO)
    size_t pktsize = (add_on? pkt_size2 : pkt_size);
#else
    size_t pktsize = pkt_size;
#endif

//#if OPT_DF17 == 0
if (opt_df17 == 0) {
    // RF_PAYLOAD_INVERTED, whitening = RF_WHITENING_MANCHESTER:
    rl_state += radio->setEncoding(RADIOLIB_ENCODING_MANCHESTER_INV);
    rl_state += radio->setCRC(3, 0, 0x1FFF409UL, false);
    pktsize -= 3;       // 11 bytes, since the CRC is implicit   
//#else
} else {
    rl_state += radio->setCRC(0);    /* CRC is driven by software */
    // use software Manchester decoding
    // 112 bits is 14 bytes, 28 bytes Manchester encoded
    pktsize += pktsize;   // 28 bytes
//#if OPT_DF17 == 3
if (opt_df17 == 3) {
    pktsize -= 2;       // 26 bytes, since the leading 95A6 are implicit   
//#else
} else {
    pktsize -= 1;       // 27 bytes
}
//#endif
    rl_state += radio->setEncoding(RADIOLIB_ENCODING_NRZ);
}
//#endif /* OPT_DF17 == 0 */

//    rl_state = radio->setWhitening(false);

/*
if (settings->debug_flags & DEBUG_ADSB) {
Serial.print("OOK fixedPacketLengthMode(");
Serial.print(pktsize);
Serial.println(")");
}
*/
    rl_state += radio->fixedPacketLengthMode(pktsize);

    uint8_t df17_sync_word[1];

//#if OPT_DF17 == 0
if (opt_df17 == 0) {
    // ADS-B preamble 0x0285, no sync word
    // - triggers on any ADS-B message type
    // - problematic with strong signals
    rl_state += radio->setSyncWord(NULL, (size_t) 0);
    rl_state += radio->ookDetector(0x0285, 16, 0, false, false, 0);
    //rl_state = radio->setGain(13);
}
//#endif /* OPT_DF17 == 0 */

//#if OPT_DF17 == 1
else if (opt_df17 == 1) {
    // ADS-B preamble 0x0285, plus sync word specific to DF = 16 or 17
    // - still problematic with strong signals
    df17_sync_word[0] = 0x95;
    rl_state += radio->setSyncWord(df17_sync_word, (size_t) 1);
    rl_state += radio->ookDetector(0x0285, 16, 0, false, false, 0);
    //rl_state = radio->setGain(0);
}
//#endif /* OPT_DF17 == 1 */

//#if OPT_DF17 == 2
else if (opt_df17 == 2) {
    // https://blog.z2labs.io/article/plane-spotting-with-semtechs-lr2021-
    // - the A902 encodes (in reverse bit order) the second half of the ADS-B preamble,
    //   plus the first half (0x8, encoded 0x95) of the first byte of the true payload
    // - specific to DF = 16 or 17
    rl_state += radio->setSyncWord(NULL, (size_t) 0);
    rl_state += radio->ookDetector(0xA902, 16, 0, false, false, 0);
    //rl_state = radio->setGain(0);
}
//#endif /* OPT_DF17 == 2 */

//#if OPT_DF17 == 3
else if (opt_df17 == 3) {
    // https://blog.z2labs.io/article/plane-spotting-with-semtechs-lr2021-
    // same as OPT_DF17 == 2 but also use second nibble as sync word
    // - this is specific to DF=17 *and* CA=5
    // - meaning: Level 2+ transponder, airborne
    df17_sync_word[0] = 0xA6;
    // - encoded second half (0xD) of the first byte of the true payload
    rl_state += radio->setSyncWord(df17_sync_word, (size_t) 1);
    rl_state += radio->ookDetector(0xA902, 16, 0, false, false, 0);
    // - the A902 encodes (in reverse bit order) the second half of the ADS-B preamble,
    //   plus the first half (0x8, encoded 0x95) of the first byte of the true payload
    // - the pattern length may need to be specified as 1 less than the full length of 16?
    //rl_state = radio->setGain(0);
}
//#endif /* OPT_DF17 == 3 */

    static int16_t threshold_cached = -320;   // if HOT use the cached value

    if (radio->warmStart != RADIOLIB_BEGIN_HOT) {

        // measure current noise floor and add some margin
        // use this value to set the signal detection threshold
        delay(5);
        int rssi = (int) radio->getRSSI(false);
        delay(1);
        rssi += (int) radio->getRSSI(false);
        delay(1);
        rssi += (int) radio->getRSSI(false);
        delay(1);
        rssi += (int) radio->getRSSI(false);
        rssi >>= 2;
        Serial.print("begin_ook():  noise level=");
        Serial.print(rssi);
        Serial.print("  gain1090=");
        Serial.print(settings->gain1090);
        Serial.print(" set1090=");
        Serial.print(settings->set1090);
        Serial.print("   ADSB_packets: ");
        Serial.println(adsb_packets_counter);

#if 0
        threshold_cached = -320;
        if (gain != 0)  // not AGC
            threshold_cached -= 4 * (int16_t)gain;
#else
        int16_t threshold = rssi + 3;
        if (rssi < -80)
            threshold += (-80 - rssi)/4;
        threshold_cached = (3*threshold_cached + 4*threshold) / 4;   // running average
        Serial.print(F("[LR2021] OOK Detection threshold: "));
        Serial.print(threshold_cached/4);
        Serial.println(F(" dBm"));
#endif
    }

    rl_state += radio->setOokDetectionThreshold(threshold_cached/4);

#if 0
// copied from upstream SoftRF...
#define RADIOLIB_LR2021_REG_OOK_QUIRK   (0xF30150)
#define RADIOLIB_LR2021_REG_CRC_QUIRK   (0xF30844)
#if RADIOLIB_DEBUG_BASIC
    Serial.print("REG [0xF30150] = ");
    Serial.println(lr2021_readRegMem32(RADIOLIB_LR2021_REG_OOK_QUIRK), HEX);
    Serial.print("REG [0xF30844] = ");
    Serial.println(lr2021_readRegMem32(RADIOLIB_LR2021_REG_CRC_QUIRK), HEX);
#endif
    lr2021_writeRegMemMask32(RADIOLIB_LR2021_REG_OOK_QUIRK, 0x000000FF, 0x18);
// ... through here
#endif

if (settings->debug_flags & 0x20)
Serial.printf("lr2021_begin_ook() duration ms: %d (%d + %d + %d)\r\n", millis()-time0, time1-time0, time2-time1, millis()-time2);

    return rl_state;
}

static bool add_on_lr2021_probe()
{
#if defined(ADD_ON_RADIO)
    if (hw_info.model != SOFTRF_MODEL_PRIME_MK2)
        return false;
    uint8_t add_on_pins = (settings->rx2_type & 0x0F);
    if (add_on_pins <= ADSB_RX_GNS5892)
        return false;
    if (! add_on_radio_pins_ok) {
        Serial.println("pins not available, aborting add-on radio probe");
        return false;
    }
    //Vtcxo = RadioLibTCXOVoltage_t::Voltage1V6; // LilyGo LR2021 module has TCXO
    //Vtcxo = RadioLibTCXOVoltage_t::VoltageNone;  // Waveshare Core2021 does not
    radio2_pins.Vtcxo = (settings->rx2_type & 0x40)? VoltageNone : Voltage1V6;
    Serial.print("probing for add-on LR2021 on CS=");
    Serial.print(radio2_pins.nss);
    Serial.print(" IRQ=");
    Serial.print(radio2_pins.irq);
    Serial.print(" RST=");
    Serial.print(radio2_pins.rst);
    Serial.print(" BUSY=");
    Serial.print(radio2_pins.busy);
    Serial.print(" - rx2_type=");
    Serial.println(settings->rx2_type, HEX);
    if (add_on_pins < ADSB_RX_LR2021_4_VN_25_0) {
        if (radio2_pins.sck == SOC_UNUSED_PIN)   return false;
        //digitalWrite(radio2_pins.nss, HIGH);     // did INPUT_PULLUP in ESP32_setup()
        //pinMode(radio2_pins.nss, OUTPUT);
        Radio2SPI.begin(radio2_pins.sck, radio2_pins.miso, radio2_pins.mosi, radio2_pins.nss);
        mod2 = new Module(radio2_pins.nss, radio2_pins.irq, radio2_pins.rst, radio2_pins.busy, Radio2SPI);
    } else {
        // shared SPI bus with on-board radio
        mod2 = new Module(radio2_pins.nss, radio2_pins.irq, radio2_pins.rst, radio2_pins.busy, RadioSPI);
    }
    radio2_lr2021 = new LR2021(mod2);
    radio2_lr2021->tcxoVoltage = radio2_pins.Vtcxo;
    radio2_lr2021->irqDioNum = radio2_pins.irq_dio;
    //pkt_size2 = 14;    // for lr2021_begin_ook()
    radio2_lr2021->warmStart = RADIOLIB_BEGIN_COLD;
    //int state = radio2_lr2021->beginOOK(OOKcfg);
    int state = lr2021_begin_ook(true);
    if (state == RADIOLIB_ERR_NONE) {
        Serial.println(F("Found add-on LR2021"));
        //(void)radio2_lr2021->setCRC(0);
        radio2_lr2021->warmStart = RADIOLIB_BEGIN_HOT;
        if ((settings->rx2_type & 0x80) == 0          // use both main and add-on radios
         && (settings->rx2_type & 0x20) != 0)         // shared reset pin
            main_radio_was_reset = true;
    } else {
        //Serial.println(F("did not find add-on LR2021"));
        Serial.print(F("did not find add-on LR2021 - error code "));
        Serial.println(state);
        delete radio2_lr2021;
        delete mod2;
        return false;
    }
    return true;
#else
    return false;
#endif
}

static bool lr2021_probe()    // as primary radio
{
  switch (hw_info.model)
  {
  case SOFTRF_MODEL_CARD_MK3:    // Seeed X1
    radio_pins.Vtcxo = RadioLibTCXOVoltage_t::Voltage1V6;
    break;
  //case SOFTRF_MODEL_PRIME_MK2:
  default:
    // T-Beam with Lilygo LR2021 module on main board (has TCXO)
    // (or with any other module that can use DIO11)
  //radio_pins.Vtcxo = RadioLibTCXOVoltage_t::Voltage1V6;   // LilyGo LR2021 module has TCXO
  //radio_pins.Vtcxo = RadioLibTCXOVoltage_t::VoltageNone;  // Waveshare Core2021 does not
    radio_pins.Vtcxo = (settings->rx2_type & 0x40)? VoltageNone : Voltage1V6;
    break;
  }

  // radio_pins.irq is the MCU GPIO pin to use for IRQ
  // radio_pins.dio is the radio DIO pin to use for IRQ
  // on the T-Beam GPIO pin 33 is connected to the DIO11 pin on the Lilygo LR2021 module
  // for the X1 we set irq to the GPIO pin connected to the DIO8 pin of the module
  Serial.print("probing for LR2021 on CS=");
  Serial.print(radio_pins.nss);
  Serial.print(" IRQ=");
  Serial.print(radio_pins.irq);
  Serial.print(" RST=");
  Serial.print(radio_pins.rst);
  Serial.print(" BUSY=");
  Serial.println(radio_pins.busy);
  mod = new Module(radio_pins.nss, radio_pins.irq, radio_pins.rst, radio_pins.busy, RadioSPI);
  radio_lr2021 = new LR2021(mod);
  // set the DIO number within the LR2021 to use for IRQ
  radio_lr2021->irqDioNum = radio_pins.irq_dio;
  radio_lr2021->tcxoVoltage = radio_pins.Vtcxo;
  FSKcfg.frequency = RF_FreqPlan.getChanFrequency(0);
  FSKcfg.bitRate = 38400;
  FSKcfg.frequencyDeviation = 12500;
  FSKcfg.receiverBandwidth = 125000;
  FSKcfg.power = 10;
  FSKcfg.preambleLength = 16;
#if defined(ADD_ON_RADIO)
  if (main_radio_was_reset)
      radio_lr2021->warmStart = RADIOLIB_BEGIN_WARM;  // in the unlikely case of add-on on top of LR2021
  else
#endif
      radio_lr2021->warmStart = RADIOLIB_BEGIN_COLD;
  int state = radio_lr2021->beginGFSK(FSKcfg);
  (void)radio_lr2021->setCRC(0);
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println(F("Found LR2021"));
  } else {
    Serial.println(F("did not find LR2021"));
    delete radio_lr2021;
    delete mod;
    return false;
  }
  radio_lr2021->setRfSwitchTable(rfswitch_dio_pins_seeed_x1, rfswitch_table_seeed_x1);
  return true;
}

static int16_t lr2021_begin(const rf_proto_desc_t *protocol_ptr)
{
  int16_t rl_state;

  //bool high = (current_frequency > 1500.0f) ; /* above 1GHz */
  // - not clear how RadioLib 8.x handles the "high" band
  // - but this is of no importance for now, since we only use the low band

  switch (protocol_ptr->modulation_type)
  {
  case RF_MODULATION_TYPE_LORA:

    rl_state = radio_lr2021->begin(LORAcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;

    // optimize for both weak and strong signals
    rl_state = radio_lr2021->setGain(0);  // 1 to 13, where 13 is highest gain, 0 to enable AGC
    rl_state = radio_lr2021->setRxBoostedGainMode(7);   // 0 (disabled) to 7 (maximum boost)

    radio_lr2021->explicitHeader();    // now in physical layer but call from here

    break;
    // end of case LORA

  case RF_MODULATION_TYPE_PPM:   // OOK, for ADS-B ES1090

//if (phy2->warmStart != RADIOLIB_BEGIN_HOT) {
//Serial.println("...calling lr2021_begin_ook(not HOT)");
//}
    rx1090found = 2;
    rl_state = lr2021_begin_ook( /* add_on = */ false);
    if (rl_state == RADIOLIB_ERR_NONE)
        rx1090found = 1;

    break;

  //case RF_MODULATION_TYPE_2FSK:
  default:

    rl_state = radio_lr2021->beginGFSK(FSKcfg);
    if (rl_state != RADIOLIB_ERR_NONE)
          return rl_state;

    // optimize for both weak and strong signals
    rl_state = radio_lr2021->setGain(0);  // 1 to 13, where 13 is highest gain, 0 to enable AGC
    rl_state = radio_lr2021->setRxBoostedGainMode(7);   // 0 (disabled) to 7 (maximum boost)

    rl_state = radio_lr2021->disableAddressFiltering();
    //rl_state = radio_lr2021->fixedPacketLengthMode(pkt_size);  // now in physical layer
    //rl_state = radio_lr2021->setCRC(0);                        // now in physical layer

    break;   // end of case FSK

  }  // end of switch (protocol_ptr->modulation_type)

  return rl_state;
}

#endif // defined(INCLUDE_LR2021)


/******************************************************/


// shared physical-layer code for all radio types:

void rf_chip_setfreq()
{
    if (receive_active) {
      (void) phy->finishReceive();
      receive_active = false;
    }

//#if RADIOLIB_DEBUG_BASIC
//Serial.print("rf_chip_setfreq(");
//Serial.print(current_frequency);
//Serial.println(")");
//#endif

    int16_t rl_state = phy->setFrequency(current_frequency);
    prev_frequency = current_frequency;
    if (rl_state != RADIOLIB_ERR_NONE) {
#if RADIOLIB_DEBUG_BASIC
        if (rl_state == RADIOLIB_ERR_INVALID_FREQUENCY)
            Serial.println(F("Selected frequency is invalid for this module!"));
        else
            Serial.println(F("setFrequency() error!"));
#endif
        prev_frequency = 0;
    }
}

#if defined(ADD_ON_RADIO)
int16_t add_on_rf_chip_setup()
{
  int16_t rl_state;

  if (phy2 == NULL)
      return RADIOLIB_ERR_CHIP_NOT_FOUND;

  if (receive2_active) {
      rl_state = phy2->finishReceive();   // does a standby() and clearIrqStatus()
      if (rl_state != RADIOLIB_ERR_NONE) {
          //Serial.println(F("RadioLib standby() error!"));
          return rl_state;
      }
      receive2_active = false;
  }

  // for now the add-on RF chip only receives ADS-B protocol
  const rf_proto_desc_t *protocol_ptr = &es1090_proto_desc;

  pkt_size2 = protocol_ptr->payload_offset + protocol_ptr->payload_size +
                      protocol_ptr->crc_size;      // 0 + 11 + 3 = 14

  if (pkt_size2 > RADIOLIB_MAX_DATA_LENGTH)
      pkt_size2 = RADIOLIB_MAX_DATA_LENGTH;

  // once in a while do a complete re-setup of the radio in case it's in a bad state

  if (protocol_ptr == add_on_prev_protocol && radio_setup_time != 0xFFFFFFFF) {
    // no need to re-setup anything
    return RADIOLIB_ERR_NONE;
  }

  add_on_prev_protocol = NULL;   // will be set later

  if (radio_setup_time == 0xFFFFFFFF) {
      Serial.println("Re-setting-up add-on radio");
      phy2->warmStart = RADIOLIB_BEGIN_COLD;
      if ((settings->rx2_type & 0x20) != 0)         // shared reset pin
          main_radio_was_reset = true;
  }

  // prev_ook = ...

  switch (protocol_ptr->modulation_type) {

#if defined(INCLUDE_LR2021)
// for now the only add-on radio supported is LR2021, and only receiving ADS-B

  case RF_MODULATION_TYPE_PPM:   // OOK, for ADS-B ES1090

    //if (! prev_ook) {

        rx1090found = 2;
        rl_state = lr2021_begin_ook( /* add_on = */ true);
        if (rl_state != RADIOLIB_ERR_NONE) {
          Serial.print(F("add-on OOK begin() failed, code "));
          Serial.println((int16_t) rl_state);
          radio_setup_time = 0xFFFFFFFF;   // trigger a full cold re-setup of the radio(s)
          return rl_state;
        }
        rx1090found = 1;
        phy2->warmStart = RADIOLIB_BEGIN_HOT;

    //}

    break;    // end of case OOK
#endif  // LR2021

    default:
      return RADIOLIB_ERR_UNSUPPORTED;
    break;
  }

  add_on_prev_protocol = protocol_ptr;
  return RADIOLIB_ERR_NONE;
}
#endif  // ADD_ON_RADIO


#if 0
// radio-specific calls from when these were not available in the physical layer

void rf_chip_setRxBandwidth(uint32_t bw)
{
#if defined(INCLUDE_SX127X)
    if (rf_chip->type == RF_IC_SX1276) {
        (void)radio_sx1276->setRxBandwidth(bw);
        return;
    }
#endif
#if defined(INCLUDE_SX126X)
    if (rf_chip->type == RF_IC_SX1262) {
        (void)radio_sx1262->setRxBandwidth(bw);
        return;
    }
#endif
#if defined(INCLUDE_LR11X0)
    if (rf_chip->type == RF_IC_LR1110) {
        (void)radio_lr1110->setRxBandwidth(bw);
        return;
    }
#endif
#if defined(INCLUDE_LR2021)
    if (rf_chip->type == RF_IC_LR2021)
        (void)radio_lr2021->setRxBandwidth(bw);
#endif
}

void rf_chip_fixedPacketLengthMode(uint8_t pkt_size)
{
#if defined(INCLUDE_SX127X)
    if (rf_chip->type == RF_IC_SX1276) {
        (void)radio_sx1276->fixedPacketLengthMode(pkt_size);
        return;
    }
#endif
#if defined(INCLUDE_SX126X)
    if (rf_chip->type == RF_IC_SX1262) {
        (void)radio_sx1262->fixedPacketLengthMode(pkt_size);
        return;
    }
#endif
#if defined(INCLUDE_LR11X0)
    if (rf_chip->type == RF_IC_LR1110) {
        (void)radio_lr1110->fixedPacketLengthMode(pkt_size);
        return;
    }
#endif
#if defined(INCLUDE_LR2021)
    if (rf_chip->type == RF_IC_LR2021)
        (void)radio_lr2021->fixedPacketLengthMode(pkt_size);
#endif
}

void rf_chip_setCRC(uint8_t len)
{
#if defined(INCLUDE_SX127X)
        if (rf_chip->type == RF_IC_SX1276) {
            if (len == 0) {
                (void)radio_sx1276->setCRC(false);
                (void)radio_sx1276->setCrcFiltering(false);
            } else {
                (void)radio_sx1276->setCRC(true);          // RadioLib default
                (void)radio_sx1276->setCrcFiltering(true);
            }
            return;
        }
#endif
#if defined(INCLUDE_SX126X)
        if (rf_chip->type == RF_IC_SX1262) {
            (void)radio_sx1262->setCRC(len);
            return;
        }
#endif
#if defined(INCLUDE_LR11X0)
        if (rf_chip->type == RF_IC_LR1110) {
            (void)radio_lr1110->setCRC(len);
            return;
        }
#endif
#if defined(INCLUDE_LR2021)
        if (rf_chip->type == RF_IC_LR2021)
            (void)radio_lr2021->setCRC(len);
#endif
}

#endif

// this is still not in the physical layer:
int32_t rf_chip_getFrequencyError(uint8_t modulation)
{
#if defined(INCLUDE_SX127X)
        if (rf_chip->type == RF_IC_SX1276
            && (modulation == RF_MODULATION_TYPE_LORA || modulation == RF_MODULATION_TYPE_2FSK)) {
            return radio_sx1276->getFrequencyError();
        }
#endif
#if defined(INCLUDE_SX126X)
        if (rf_chip->type == RF_IC_SX1262
            && modulation == RF_MODULATION_TYPE_LORA) {
            int32_t rfe = radio_sx1262->getFrequencyError();
if (settings->debug_flags)
Serial.printf("sx1262 getFrequencyError() = %d Hz\r\n", rfe);
/*
if (settings->debug_flags) {
uint8_t b[3] = { 0 };
int16_t st = radio_sx1262->readRegister(0x076B, b, 3);
Serial.printf("st=%d raw=%02X %02X %02X\r\n", st, b[0], b[1], b[2]);
}
*/
            return rfe;
        }
#endif
#if defined(INCLUDE_LR11X0)
        if (rf_chip->type == RF_IC_LR1110
            && modulation == RF_MODULATION_TYPE_LORA) {
            int32_t rfe = radio_lr1110->getFrequencyError();
if (settings->debug_flags)
Serial.printf("LR1110 getFrequencyError() = %d Hz\r\n", rfe);
            return rfe;
        }
#endif
#if defined(INCLUDE_LR2021)
        if (rf_chip->type == RF_IC_LR2021
            && modulation == RF_MODULATION_TYPE_LORA) {
            return radio_lr2021->getFrequencyError();
        }
#endif
    return 0;
}

int16_t rf_chip_begin(const rf_proto_desc_t *protocol_ptr)
{
#if defined(ADD_ON_RADIO)
    // phy->warmStart may have been preset to COLD
    if (main_radio_was_reset) {
      // sx1276 does not use the BUSY pin!
      // assume the on-board sx1276 is done resetting by the time the add-on reset & begin() is done
      if (rf_chip->type != RF_IC_SX1276) {
        delay(10);
        uint32_t start = millis();
        while (radio_pins.busy != SOC_UNUSED_PIN && digitalRead(radio_pins.busy) == HIGH) {
            delay(10);
            if (millis() > start + 800) {
                Serial.println("on-board radio BUSY pin timeout after reset!");
                return(RADIOLIB_ERR_SPI_CMD_TIMEOUT);
            }
        }
if (settings->debug_flags)
Serial.printf("rf_chip_begin() busy duration: %d ms\r\n", 10 + millis() - start);
      }
      main_radio_was_reset = false;
      phy->warmStart = RADIOLIB_BEGIN_WARM;   // since was already reset
    }
#else

#endif
//if (phy->warmStart != RADIOLIB_BEGIN_HOT) {
//Serial.println("...calling rf_chip->begin(not HOT)");
//}
    int16_t rl_state = rf_chip->begin(protocol_ptr);
    if (rl_state == RADIOLIB_ERR_NONE) {
        // once done a COLD or WARM begin(), do future begin()s HOT (quick)
        phy->warmStart = RADIOLIB_BEGIN_HOT;
    } else {
        Serial.println("rf_chip->begin() failed, will do a cold re-setup");
        radio_setup_time = 0xFFFFFFFF;   // trigger a full cold re-setup of the radio(s)
    }
    return rl_state;
}

int16_t rf_chip_setup(const rf_proto_desc_t *protocol_ptr, bool tx)
{
  static bool prev_tx = false;
  int16_t rl_state;

  if (phy == NULL)
      return RADIOLIB_ERR_CHIP_NOT_FOUND;

  uint32_t time0 = millis();

  if (receive_active) {
      rl_state = phy->finishReceive();   // does a standby() and clearIrqStatus()
      if (rl_state != RADIOLIB_ERR_NONE) {
          Serial.println(F("RadioLib standby() error!"));
          return rl_state;
      }
      receive_active = false;
  }

  uint32_t time1 = millis();

//bool re_set = (radio_setup_time == 0xFFFFFFFF);

  if (radio_setup_time == 0xFFFFFFFF) {
#if defined(ADD_ON_RADIO)
      if (phy2 != NULL)
          rl_state = add_on_rf_chip_setup();   // reset add-on before main
      if (main_radio_was_reset == false)      // else it is WARM
          phy->warmStart = RADIOLIB_BEGIN_COLD;
#else
      phy->warmStart = RADIOLIB_BEGIN_COLD;
#endif
      prev_protocol = NULL;           // ensure rf_chip_begin() is called below
      radio_setup_time = millis();    // anticipating non-HOT begin() soon
  }

  uint32_t time2 = millis();

  pkt_size = protocol_ptr->payload_offset + protocol_ptr->payload_size +
                      protocol_ptr->crc_size;

/*
if (re_set) {
if (settings->debug_flags) {
Serial.print("rf_chip_setup()... prot=");
Serial.print(protocol_ptr->type, HEX);
Serial.print("  pkt_size=");
Serial.print(pkt_size);
Serial.print("  tx=");
Serial.println(tx);
}
}
*/

  if (protocol_ptr->type != RF_PROTOCOL_ADSB_1090
        && protocol_ptr->whitening == RF_WHITENING_MANCHESTER && use_hardware_manchester == false )
      pkt_size += pkt_size;

  if (pkt_size > RADIOLIB_MAX_DATA_LENGTH)
      pkt_size = RADIOLIB_MAX_DATA_LENGTH;

  bool prev_lora = (prev_protocol != NULL && prev_protocol->modulation_type == RF_MODULATION_TYPE_LORA);
  bool prev_fsk  = (prev_protocol != NULL && prev_protocol->modulation_type == RF_MODULATION_TYPE_2FSK);
#if defined(INCLUDE_LR2021)
  bool prev_ook  = (prev_protocol != NULL && prev_protocol->modulation_type == RF_MODULATION_TYPE_PPM);
#endif

  uint16_t preamble_size_tx;  // for FSK, as bits, while protocol->preamble_size is bytes
  uint16_t preamble_size_rx;
  uint8_t *syncword;
  uint8_t syncword_size;
  if (protocol_ptr->modulation_type == RF_MODULATION_TYPE_2FSK) {
      syncword = (uint8_t *) protocol_ptr->syncword;
      syncword_size = protocol_ptr->syncword_size;
      if (tx == false) {   // for rx skip some leading sync bytes
          syncword += protocol_ptr->syncword_skip;
          syncword_size -= protocol_ptr->syncword_skip;
      }
      if (protocol_ptr->type == RF_PROTOCOL_P3I) {
          preamble_size_tx = (uint16_t)protocol_ptr->preamble_size << 3;
          preamble_size_rx = 16;   // what Pawel uses
      } else {
          preamble_size_tx = (uint16_t)protocol_ptr->preamble_size << 3;
          if (rf_chip->type == RF_IC_SX1276)
              preamble_size_rx = 8;    // 0 doesn't work on the sx1276 ?
          else
              preamble_size_rx = 0;    // what Pawel uses on sx1262
      }
  }

  if (protocol_ptr == prev_protocol) {    // no need to re-setup everything
    if (current_frequency != prev_frequency)
        rf_chip_setfreq();
    if (tx == prev_tx)
        return RADIOLIB_ERR_NONE;
    // only tx changed, only need to change sync word (and preamble size) if FSK
    if (protocol_ptr->modulation_type == RF_MODULATION_TYPE_2FSK) {
      phy->setSyncWord(syncword, syncword_size);
      /*
      if (rf_chip->type == RF_IC_SX1276) {
          // sx1276 only accepts one preamble-length parameter
          // - modified SX127x.cpp to setup PreambleDetectorSize
          if (tx)
              phy->setPreambleLength(preamble_size_tx);
          else
              phy->setPreambleLength(preamble_size_rx);
      }
      */
    // } else if (protocol_ptr->modulation_type == RF_MODULATION_TYPE_LORA) {
      //phy->explicitHeader();    // now in physical layer, but called from begin()
      // <<< work around a bug that clobbered the header type on each tx
      // <<< can remove this once RadioLib is updated to 8.x
    }
    prev_tx = tx;
    return RADIOLIB_ERR_NONE;
  }

  prev_protocol = NULL;   // will be set later
  prev_tx = tx;

  switch (protocol_ptr->modulation_type)
  {
  case RF_MODULATION_TYPE_LORA:
  
    if (prev_lora) {

        if (current_frequency != prev_frequency)
            rf_chip_setfreq();                   // otherwise will be done in begin()

    } else {

        uint32_t bw = RF_FreqPlan.Bandwidth;

        LORAcfg.frequency = current_frequency;
        LORAcfg.bandwidth = bw;   // needs to be in hertz as an integer
        LORAcfg.spreadingFactor = 7;
        LORAcfg.codingRate = 5;
        LORAcfg.syncWord = protocol_ptr->syncword[0];
        LORAcfg.power = tx_power;

#if RADIOLIB_DEBUG_BASIC
Serial.print("calling rf_chip_begin(LORA), freq=");
Serial.print(current_frequency);
Serial.print(", power=");
Serial.println(tx_power);
#endif
        rl_state = rf_chip_begin(protocol_ptr);
        if (rl_state != RADIOLIB_ERR_NONE) {
              Serial.print(F("LORA begin() failed, code "));
              Serial.println(rl_state);
              prev_protocol = NULL;
              return rl_state;
        }
    }

if (settings->debug_flags & 0x20) {
Serial.print("begin(LORA) duration ms: ");
Serial.println(millis()-time0);
}
#if 1
    // allow testing effect of LORA CRC
    if (settings->debug_flags & 0x20000000) {
        (void)phy->setCRC((uint8_t) 0);    // now in physical layer
    } else {
        (void)phy->setCRC((uint8_t) 2);    // RadioLib default
#if defined(INCLUDE_SX127X)
        if (rf_chip->type == RF_IC_SX1276)
            (void)radio_sx1276->setCrcFiltering(true);
#endif
    }
#else
    // allow testing effect of LORA CRC
    if (settings->debug_flags & 0x20000000)
        rf_chip_setCRC(0);
    else
        rf_chip_setCRC(2);    // RadioLib default
#endif

    break;    // end of case LORA

#if defined(INCLUDE_LR2021)
    case RF_MODULATION_TYPE_PPM:   // OOK, for ADS-B ES1090

    if (! prev_ook) {

//if (re_set) {
//Serial.println("...calling rf_chip_begin(re_set)");
//}
        rl_state = rf_chip_begin(protocol_ptr);
        if (rl_state != RADIOLIB_ERR_NONE) {
          Serial.print(F("OOK begin() failed, code "));
          Serial.println((int16_t) rl_state);
          prev_protocol = NULL;
          return rl_state;
        }
        // fixedPacketLengthMode() was called within lr2021_begin_ook()
    }

//if (re_set) {
//Serial.println("...rf_chip_begin() returned");
//}

if (settings->debug_flags & 0x20)
Serial.printf("begin(OOK) duration ms: %d (%d + %d + %d)\r\n", millis()-time0, time1-time0, time2-time1, millis()-time2);

    break;    // end of case OOK
#endif

  //case RF_MODULATION_TYPE_2FSK:
  default:

    uint32_t br = protocol_ptr->bitrate;
    uint32_t fdev = protocol_ptr->deviation;
    uint32_t bw = protocol_ptr->bandwidth;

  uint32_t time3 = millis();

    if (prev_fsk) {

        // already set up for FSK, don't call beginFSK(), but:
        // may have switched to a different protocol within FSK, so set these:

        if (current_frequency != prev_frequency)
            rf_chip_setfreq();                   // otherwise will be done in begin()

        if (br != cached_br)
            rl_state = phy->setBitRate(br);
        if (fdev != cached_fdev)
            rl_state = phy->setFrequencyDeviation(fdev);
        if (bw != cached_bw) {
#if 1
            rl_state = phy->setRxBandwidth(bw);    // now in physical layer
#else
            rf_chip_setRxBandwidth(bw);
#endif
        }
        if (preamble_size_tx != cached_pre_tx || preamble_size_rx != cached_pre_rx)
            rl_state = phy->setPreambleLength(preamble_size_tx, preamble_size_rx);
        if (tx_power != cached_pwr)
            rl_state = phy->setOutputPower(tx_power);  // may differ between protocols

    } else {

        FSKcfg.frequency = current_frequency;
        FSKcfg.bitRate = br;
        FSKcfg.frequencyDeviation = fdev;
        FSKcfg.receiverBandwidth = bw;
        FSKcfg.power = tx_power;
        FSKcfg.preambleLength = preamble_size_tx;

//#if RADIOLIB_DEBUG_BASIC
//Serial.print("calling rf_chip_begin(FSK), freq=");
//Serial.print(current_frequency);
//Serial.print(", power=");
//Serial.println(tx_power);
//#endif
        rl_state = rf_chip_begin(protocol_ptr);
        if (rl_state != RADIOLIB_ERR_NONE) {
          Serial.print(F("FSK begin() failed, code "));
          Serial.println((int16_t) rl_state);
          prev_protocol = NULL;
          return rl_state;
        }

        // still need to set the preamble detector length, so re-do this:
        /*
        if (rf_chip->type == RF_IC_SX1276) {
            if (tx)
                phy->setPreambleLength(preamble_size_tx);
            else
                phy->setPreambleLength(preamble_size_rx);
        } else {
        */
            phy->setPreambleLength(preamble_size_tx, preamble_size_rx);
        //}
    }

uint32_t time4 = millis();

    cached_br = br;
    cached_fdev = fdev;
    cached_bw = bw;
    cached_pre_tx = preamble_size_tx;
    cached_pre_rx = preamble_size_rx;
    cached_pwr = tx_power;

//Serial.print("fixedPacketLengthMode(): ");
//Serial.println(pkt_size);
#if 1
    rl_state = phy->fixedPacketLengthMode(pkt_size);  // now in physical layer
    rl_state = phy->setCRC((uint8_t) 0);              // now in physical layer
#else
    rf_chip_fixedPacketLengthMode(pkt_size);
    rf_chip_setCRC(0);
#endif

    /* Work around premature P3I syncword detection */
    if (protocol_ptr->type == RF_PROTOCOL_P3I && protocol_ptr->syncword_size == 2) {
      uint8_t preamble = protocol_ptr->preamble_type == RF_PREAMBLE_TYPE_AA ?
                         0xAA : 0x55;
      uint8_t sword[4] = { preamble,
                           preamble,
                           syncword[0],
                           syncword[1]
                         };
      rl_state = phy->setSyncWord(sword, 4);
    } else {

/*
if (settings->debug_flags && protocol_ptr==&adsl_proto_desc && !tx) {
Serial.print("rf_chip_setup() full adsl rx, pkt_size=");
Serial.print(pkt_size);
Serial.print(", sync=");
Serial.println(bytes2Hex((byte *) syncword, syncword_size));
}
*/
      rl_state = phy->setSyncWord((uint8_t *) syncword, syncword_size);
    }

    if (protocol_ptr->whitening == RF_WHITENING_MANCHESTER && use_hardware_manchester)
        phy->setEncoding(RADIOLIB_ENCODING_MANCHESTER);
    else
        phy->setEncoding(RADIOLIB_ENCODING_NRZ);

    if (protocol_ptr->type == RF_PROTOCOL_P3I)
        phy->setDataShaping(RADIOLIB_SHAPING_1_0);
    else // if (protocol_ptr->type == RF_PROTOCOL_ADSL)
        phy->setDataShaping(RADIOLIB_SHAPING_0_5);

//if (settings->debug_flags & 0x20) {
//Serial.print("begin(FSK) duration ms: ");
//Serial.println(millis()-time0);
//}
if (settings->debug_flags & 0x20)
Serial.printf("begin(FSK) duration ms: %d (%d + %d + %d)\r\n", millis()-time0, time3-time0, time4-time3, millis()-time4);


    break;   // end of case FSK

  }  // end of switch (protocol_ptr->modulation_type)

  prev_protocol = protocol_ptr;
  //prev_frequency = current_frequency;   // done in rf_chip_setfreq()
  return RADIOLIB_ERR_NONE;
}


#if defined(ADD_ON_RADIO)

uint8_t add_on_rf_chip_receive(uint8_t *packet)
{
  int16_t rl_state;

  if (receive2_active == false) {
    rl_state = add_on_rf_chip_setup();
    if (rl_state != RADIOLIB_ERR_NONE) {
        Serial.println("add_on_rf_chip_setup() error");
        return 0;
    }
    receive2_complete = false;
    phy2->setIrqAction(receive2_handler);
    rl_state = phy2->startReceive();
    if (rl_state != RADIOLIB_ERR_NONE) {
        Serial.print("RadioLib startReceive() error ");
        Serial.println(rl_state);
        add_on_prev_protocol = NULL;       // so will (hot) re-set-up of the radio
        return 0;
    }
    receive2_active = true;
    return 0;
  }

  if (receive2_complete == false) {
    return 0;
  }

  // a packet has arrived!

  receive2_complete = false;
  receive2_active = false;
  receive_cb_count++;

#if RADIOLIB_DEBUG_BASIC
Serial.println("add-on radio received a packet");
#endif

  int rssi = phy2->getRSSI();
  RF_last_rssi = (rssi < -126? -126 : rssi);
  //RF_last_rssi = phy2->getRSSIint();

  size_t length = pkt_size2;   // 14
++count1090;
  if (opt_df17 == 0)   // hardware Manchester
      length -= 3;     // skip the CRC, it is not returned by the radio
  else                 // software Manchester
      length += length;
  if (length > RADIOLIB_MAX_DATA_LENGTH-2)
      length = RADIOLIB_MAX_DATA_LENGTH-2;
//#if OPT_DF17 == 3
if (opt_df17 == 3) {
  // the detected-preamble + syncword swallowed the first byte of the ADS-B packet
  // thus need to insert it manually into the packet buffer:
  packet[0] = 0x95;
  packet[1] = 0xA6;
  rl_state = phy2->readData(&packet[2], length-2);
//#elif OPT_DF17 != 0
} else if (opt_df17 != 0) {
  packet[0] = 0x95;
  rl_state = phy2->readData(&packet[1], length-1);
//#else
} else {
  rl_state = phy2->readData(packet, length);
}
//#endif
  (void) phy2->finishReceive();
  if (rl_state != RADIOLIB_ERR_NONE) {
if (rl_state != RADIOLIB_ERR_CRC_MISMATCH) {
Serial.print("rx readData() error ");
Serial.println(rl_state);
//} else if (settings->debug_flags & DEBUG_ADSB) {
//Serial.println("ADS-B CRC error");
}
      return 0;
  }

if (settings->debug_flags & DEBUG_ADSB) {
  Serial.print(F("add-on radio rcvd "));
  Serial.print(length);
  Serial.print(" bytes at ms ");
  Serial.print(millis()-ref_time_ms);
  Serial.print(F(", getRSSI(): "));
  Serial.println(RF_last_rssi);
}

  RF_last_from_add_on_radio = true;
  return length;
}

#endif  // defined(ADD_ON_RADIO)

uint8_t rf_chip_receive(uint8_t *packet)
{
  size_t length;
  int16_t rl_state;

//Serial.println("rf_chip_receive()...");

  // once in a while do a complete re-setup of the radio in case it's in a bad state
  // - including reset
  // - is this really necessary?
  // - if done, it resets the add-on radio too (they share the reset GPIO pin)

  //if (radio_setup_time == 0 && millis() < 60000)        // first time, if quick GPS fix
  //    radio_setup_time = millis();
  if (radio_setup_time != 0xFFFFFFFF && millis() > radio_setup_time + 119000
                          && RF_current_slot == 1 && ((RF_time & 0x01) == 0)) {
      if (settings->debug_flags) {
          Serial.println("-------------------------------------------------------------");
          Serial.println("Re-setting-up radio");
      }
      if (avg_freq_err != 0) {
          Serial.print("Recent average frequency error (relative to source), KHz: ");
          Serial.println(avg_freq_err/1000);
          if (settings->freq_err)
              settings->freq_err = (7000*(int32_t)settings->freq_err + avg_freq_err) / 8000;
          else
              settings->freq_err = avg_freq_err / 1000;
      }
      radio_setup_time = 0xFFFFFFFF;
  }

  bool is_lora = (curr_rx_protocol_ptr->modulation_type == RF_MODULATION_TYPE_LORA);
  bool is_fsk  = (curr_rx_protocol_ptr->modulation_type == RF_MODULATION_TYPE_2FSK);

#if defined(INCLUDE_SX127X)
  // these are specific to FSK on the sx1276
  static uint32_t rssi_timer;
  static uint8_t rssi_period;
  static uint8_t rssi_sample = 0;
  bool sx1276_fsk = (rf_chip->type == RF_IC_SX1276 && is_lora == false);
#endif

  if (receive_active == false || curr_rx_protocol_ptr != prev_protocol || radio_setup_time == 0xFFFFFFFF) {
      // some things need to be set up even if just switched from tx to rx

//Serial.println("...rf_chip_setup()...");
      rl_state = rf_chip_setup(curr_rx_protocol_ptr, /* tx = */ false);
      if (rl_state != RADIOLIB_ERR_NONE) {
          Serial.print("rf_chip_setup() error ");
          Serial.println(rl_state);
          return 0;
      }
//Serial.println("...returned");
  } else {
      // even if nothing else has changed, as time goes by the frequency may have
      if (current_frequency != prev_frequency)
          rf_chip_setfreq();
  }

  if (receive_active == false) {

    receive_complete = false;
    phy->setIrqAction(receive_handler);
//Serial.println("...startReceive()...");
    rl_state = phy->startReceive();
    if (rl_state != RADIOLIB_ERR_NONE) {
        Serial.print("RadioLib startReceive() error ");
        Serial.println(rl_state);
        prev_protocol = NULL;       // force (hot) re-set-up of the radio
        return 0;
    }
//Serial.println("...returned");
    receive_active = true;
#if defined(INCLUDE_SX127X)
    if (sx1276_fsk) {
        rssi_timer = millis();
        rssi_period = ((curr_rx_protocol_ptr->air_time + 1) >> 1);
        rssi_sample = 0;
    }
#endif
    return 0;

  }

  if (receive_complete == false) {

#if defined(INCLUDE_SX127X)
    if (sx1276_fsk) {
        // - getRSSIint() does an SPI transaction to read the register
        // - that takes some time, and also
        // - that may reduce the rx sensitivity?
        // - so limit to about once-per-airtime/2
        //    (3 ms for FLR/ADSL/OGNTP, 5 ms for PAW)
        if (millis() >= rssi_timer + rssi_period) {
            //rssi_sample = radio_sx1276->getRSSIint();
            rssi_sample = (uint8_t) radio_sx1276->getRSSI(false, true);
            rssi_timer = millis();
        }
    }
#endif

#if defined(ADD_ON_RADIO)
    // we gave priority to the main RF chip, but it has no new packet,
    // so check the add-on RF chip for a received packet
    if (phy2 != NULL)
        return add_on_rf_chip_receive(packet);
#endif

    return 0;
  }

  // a packet has arrived!

  receive_complete = false;
  receive_active = false;
  receive_cb_count++;

#if RADIOLIB_DEBUG_BASIC
if (current_RX_protocol == RF_PROTOCOL_ADSB_1090)
Serial.println("received OOK packet");
#endif

#if defined(INCLUDE_SX127X)
  if (sx1276_fsk) {
      if (rssi_sample != 0 && millis() <= rssi_timer + rssi_period)  // sample was taken recently enough
          RF_last_rssi = rssi_sample;
  } else
#endif
  {
      int rssi = phy->getRSSI();
      RF_last_rssi = (rssi < -126? -126 : rssi);
      //RF_last_rssi = phy->getRSSIint();
  }

  length = pkt_size;
  if (is_lora) {
      length = phy->getPacketLength();     // actual received length
      if (length == 0) {
if (settings->debug_flags)
Serial.println("LORA rx 0 bytes");
          (void) phy->finishReceive();
          return 0;
      }
//Serial.println("...received LORA packet");
  }

  if (is_lora || (is_fsk && RF_current_slot == 0 && (RF_time & 0x07) == 0x06)) {  // once in 4-8 sec
//Serial.println("...getFrequencyError()...");
      int32_t freq_err = rf_chip_getFrequencyError(curr_rx_protocol_ptr->modulation_type);
      if (freq_err) {
          if (avg_freq_err)
              avg_freq_err = (15 * avg_freq_err + freq_err) / 16;
          else
              avg_freq_err = freq_err / 2;
      }
  }

#if defined(INCLUDE_LR2021)
  if (curr_rx_protocol_ptr->type == RF_PROTOCOL_ADSB_1090) {
      ++count1090;
      if (opt_df17 == 0)   // hardware Manchester
          length -= 3;     // skip the CRC, it is not returned by the radio
      else                 // software Manchester
          length += length;
      if (length > RADIOLIB_MAX_DATA_LENGTH-2)
          length = RADIOLIB_MAX_DATA_LENGTH-2;
//#if OPT_DF17 == 3
if (opt_df17 == 3) {
      // the detected-preamble + syncword swallowed the first byte of the ADS-B packet
      // thus need to insert it manually into the packet buffer:
      packet[0] = 0x95;
      packet[1] = 0xA6;
      rl_state = phy->readData(&packet[2], length-2);
//#elif OPT_DF17 != 0
} else if (opt_df17 != 0) {
      packet[0] = 0x95;
      rl_state = phy->readData(&packet[1], length-1);
//#else
} else {
      rl_state = phy->readData(packet, length);
}
//#endif
  } else {   // protocols other than ADS-B
      if (length > RADIOLIB_MAX_DATA_LENGTH)
          length = RADIOLIB_MAX_DATA_LENGTH;
//Serial.println("...readData()...");
      rl_state = phy->readData(packet, length);
  }
#else   // not LR2021
  if (length > RADIOLIB_MAX_DATA_LENGTH)
      length = RADIOLIB_MAX_DATA_LENGTH;
  rl_state = phy->readData(packet, length);
#endif

//Serial.println("...finishReceive()...");
  (void) phy->finishReceive();

if (settings->debug_flags & DEBUG_DEEPER2) {
  Serial.print(F("rcvd "));
  Serial.print(length);
  Serial.print(F(" bytes, getRSSI(): "));
  Serial.println(RF_last_rssi);
}

  if (rl_state != RADIOLIB_ERR_NONE) {
if (rl_state != RADIOLIB_ERR_CRC_MISMATCH) {
Serial.print("rx readData() error ");
Serial.println(rl_state);
//} else if (settings->debug_flags & DEBUG_ADSB) {
//Serial.println("ADS-B CRC error");
}
      return 0;
  }

  RF_last_from_add_on_radio = false;
  return length;
}

int16_t rf_chip_transmit(uint8_t *packet, size_t length)
{
  if (curr_tx_protocol_ptr->type == RF_PROTOCOL_ADSB_1090 ||
      curr_tx_protocol_ptr->type == RF_PROTOCOL_ADSB_UAT) {
    return RADIOLIB_ERR_NONE; /* no transmit on 1090 or 978 MHz */
  }

  // some things need to be set up even if just switching from rx to tx
  int16_t rl_state = rf_chip_setup(curr_tx_protocol_ptr, true);
  if (rl_state != RADIOLIB_ERR_NONE)
      return (rl_state);
        
#if defined(INCLUDE_SX127X)
// if (rf_chip->type == RF_IC_SX1276)
//     (void) phy->clearTxBuffer();   // now does the FIFO-overun thing
// - now done from within SX127x::transmit() in the modified version of RadioLib
#endif

  RadioLibTime_t timeout = curr_tx_protocol_ptr->air_time;
  timeout *= (curr_tx_protocol_ptr->modulation_type==RF_MODULATION_TYPE_LORA? 2 : 5);
  timeout += 5;    // ms - timeout param skips TOA calculation within transmit()
  rl_state = phy->transmit(packet, length, timeout);
  return (rl_state);
}

void rf_chip_shutdown()
{
  (void) phy->standby();
  //(void) phy->sleep(false, 0);
  (void) phy->sleep();          // >>> (true,0) - only version available in the physical layer
#if defined(ADD_ON_RADIO)
  if (phy2) {
      (void) phy2->standby();
      //(void) phy2->sleep(false, 0);
      (void) phy2->sleep();
  }
  Radio2SPI.end();
#endif
  RadioSPI.end();
}

/******************************************************/


bool rf_chips_probe()
{
    if (settings->rx2_type > ADSB_RX_GNS5892) {
#if defined(ADD_ON_RADIO)
#if defined(INCLUDE_LR2021)
// at this point the only add-on radio supported is LR2021, and only receiving ADS-B
        Serial.println(F("Probing add-on LR2021..."));
        if (add_on_lr2021_probe()) {                     // resets the on-board radio too if shared
          Serial.println(F("Add-on LR2021 found"));
          if (settings->rx2_type & 0x80) {              // only use the add-on receiver
              rf_chip = &lr2021_ops;
              radio_lr2021 = radio2_lr2021;
              phy = (PhysicalLayer*)radio_lr2021;
              radio2_lr2021 = NULL;
          } else {
              phy2 = (PhysicalLayer*)radio2_lr2021;
              phy2->warmStart = RADIOLIB_BEGIN_HOT;
              // for now the only protocol used in the add-on radio is ADS-B
              add_on_radio_decode = &es1090_decode;
              add_on_radio_rx_protocol_ptr = &es1090_proto_desc;
          }
        } else {
          Serial.println(F("Add-on LR2021 not detected"));
        }
#endif
#endif
    }
    if (phy == NULL)   // not using the add-on radio instead of the on-board one
        Serial.println(F("Probing on-board radio..."));
    if (phy != NULL) {
        Serial.println(F("Using *only* the add-on LR2021"));
#if defined(INCLUDE_SX127X)
    } else if (sx1276_probe()) {
      rf_chip = &sx1276_ops;
      phy = (PhysicalLayer*)radio_sx1276;
#endif
#if defined(INCLUDE_SX126X)
    } else if (sx1262_probe()) {
      rf_chip = &sx1262_ops;
      phy = (PhysicalLayer*)radio_sx1262;
#endif
#if defined(INCLUDE_LR11X0)
    } else if (lr1110_probe()) {
      rf_chip = &lr1110_ops;
      phy = (PhysicalLayer*)radio_lr1110;
#endif
#if defined(INCLUDE_LR2021)
    } else if (lr2021_probe()) {
      rf_chip = &lr2021_ops;
      phy = (PhysicalLayer*)radio_lr2021;
#endif
    }

    if (rf_chip && rf_chip->name) {
      Serial.print(rf_chip->name);
      Serial.println(F(" RFIC detected"));
      if (rf_chip->type != RF_IC_LR2021) {
          if (settings->altprotocol == RF_PROTOCOL_ADSB_1090)
              settings->altprotocol = RF_PROTOCOL_NONE;
          if (settings->rf_protocol == RF_PROTOCOL_ADSB_1090)
              settings->rf_protocol = settings->altprotocol;
          if (settings->rf_protocol == RF_PROTOCOL_NONE)
              settings->rf_protocol = RF_PROTOCOL_LATEST;
      }
      phy->warmStart = RADIOLIB_BEGIN_HOT;
      return true;
    }
    
    Serial.println(F("WARNING! None of supported RFICs is detected!"));    
    return false;
}
