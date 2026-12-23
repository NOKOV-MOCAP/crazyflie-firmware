/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--´  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2019 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 *
 * nokovActiveMarkerDeck.c - Deck driver for the Nokov Active Marker deck
 *
 * Nokov fork of the Bitcraze Active Marker deck driver. A Nokov deck is
 * identified by ONE Tag ID (the per-arm marker IDs of the original deck are
 * not used). I2C register map (I2C1, addr 0x2E):
 *
 *   reg 0x00 (W, 4B) - per-LED brightness 0~255 (PWM / MODULATED mode only)
 *   reg 0x01 (W, 1B) - mode: 0 OFF / 1 PWM / 2 MODULATED / 3 NOKOV
 *   reg 0x02 (R, 1B) - user button, bit0 = 1 while pressed
 *   reg 0x03 (W, 1B) - Tag ID (1~170)
 *   reg 0x04 (W, 1B) - default frame rate 1~255 fps
 *   reg 0x05 (W, 4B) - MODULATED frequency, u32 LE, 8~100000 Hz
 *   reg 0x06 (W, 2B) - strobe burst duration, u16 LE, 50~5000 us
 *   reg 0x07 (W, 1B) - const-on sync timeout, 0 = disabled, else 1~255 s
 *   reg 0x10 (R,12B) - version string "NokovAMV1.0" (verified here)
 *
 * The deck keeps all of the above in RAM only; no deck UART (SAVE) is
 * required. The driver pushes the complete config once after boot and
 * pushes a register again whenever its CF parameter changes.
 */

#include "stm32fxxx.h"
#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

#include "system.h"
#include "deck.h"
#include "log.h"
#include "param.h"
#include "eventtrigger.h"
#include "i2cdev.h"

#define DEBUG_MODULE "NOKOV_AM"
#include "debug.h"

#define LED_COUNT 4

#define MEM_ADR_LED 0x00
#define MEM_ADR_MODE 0x01
#define MEM_ADR_BUTTON_SENSOR 0x02
#define MEM_ADR_TAG_ID 0x03
#define MEM_ADR_FPS 0x04
#define MEM_ADR_MODF 0x05
#define MEM_ADR_BURST 0x06
#define MEM_ADR_CONTIMEOUT 0x07
#define MEM_ADR_VER 0x10

#define DEFAULT_UPDATE_PERIOD_MS 1000
#define POLL_UPDATE_PERIOD_MS 10

/* Nokov Tag ID range (protocol table 3.6: 0x01 ~ 0xAA) */
#define TAG_ID_MIN 1
#define TAG_ID_MAX 170

/* Default uniform LED brightness in PWM / MODULATED mode (0~255) */
#define BRIGHTNESS_DEFAULT 255

/* Defaults / limits of the config registers (deck firmware validates them
 * again; out-of-range values are silently dropped by both sides) */
#define FPS_DEFAULT 160
#define MOD_FREQ_DEFAULT 42000
#define MOD_FREQ_MIN 8
#define MOD_FREQ_MAX 100000
#define BURST_US_DEFAULT 400
#define BURST_US_MIN 50
#define BURST_US_MAX 5000
#define CONTIMEOUT_DEFAULT 1

/* Deck identification, stored in the DS28E05 at offset 0x05 (VID) / 0x06 (PID).
 * Must differ from the Bitcraze active marker deck (0xBC:0x11) so that the two
 * drivers never claim the same deck. */
#define NOKOV_AM_DECK_VID 0xA0
#define NOKOV_AM_DECK_PID 0x01

static bool isInit = false;
static bool isVerified = false;

// current* != requested* at startup to make sure the config is pushed to the deck
static uint8_t currentTagId = 0xff;
static uint8_t requestedTagId = TAG_ID_MIN;

static uint16_t currentBrt = 0xffff;
static uint8_t requestedBrt = BRIGHTNESS_DEFAULT;

#define MODE_OFF 0
#define MODE_PWM 1
#define MODE_MODULATED 2
#define MODE_NOKOV 3

static uint8_t currentDeckMode = 0xff;   // sentinel: push requested mode after boot
static uint8_t requestedDeckMode = MODE_NOKOV;

// Config pushed to the deck; current* sentinels force one push after boot
static uint16_t currentFps = 0xffff;
static uint8_t requestedFps = FPS_DEFAULT;

static uint32_t currentModFreq = 0;
static uint32_t requestedModFreq = MOD_FREQ_DEFAULT;

static uint16_t currentBurstUs = 0;
static uint16_t requestedBurstUs = BURST_US_DEFAULT;

static uint16_t currentConstTimeout = 0xffff;
static uint8_t requestedConstTimeout = CONTIMEOUT_DEFAULT;

// The deck button and sensor data is polled when doPollDeckButtonSensor > 0. Used for production test.
static uint8_t doPollDeckButtonSensor = 0;
static uint8_t deckButtonSensorValue = 0;
static uint32_t nextPollTime = 0;
static const uint32_t pollIntervall = M2T(100);
static bool i2cOk = false;

// defines eventTrigger_nokovModeChanged
EVENTTRIGGER(nokovModeChanged, uint8, mode)

#ifdef NOKOV_AM_DECK_TEST
static bool nokovDeckCanStart = false;
#endif


#define VERSION_STRING_LEN 12
#define VERSION_READ_ATTEMPTS 5
#define VERSION_RETRY_DELAY_MS 50

static char versionString[VERSION_STRING_LEN + 1];

static void task(void* param);

static void nokovActiveMarkerDeckInit(DeckInfo *info) {
  if (isInit) {
    return;
  }

  xTaskCreate(task, NOKOV_AM_TASK_NAME,
              NOKOV_AM_TASK_STACKSIZE, NULL, NOKOV_AM_TASK_PRI, NULL);

  isInit = true;
}

#ifndef NOKOV_AM_DECK_TEST
/* Read and validate the deck version string (register 0x10). Reading the
 * register also makes the deck take over (switch to NOKOV_SELF). Called from
 * the test function after system init (avoids I2C bus conflicts with other
 * deck backends during init). */
static bool readDeckVersion(void) {
  for (int attempt = 0; attempt < VERSION_READ_ATTEMPTS; attempt++) {
    memset(versionString, 0, VERSION_STRING_LEN + 1);
    i2cOk = i2cdevReadReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_VER, VERSION_STRING_LEN, (uint8_t*)versionString);
    if (i2cOk && 0 == strcmp("NokovAMV1.0", versionString)) {
      isVerified = true;
      return true;
    }

    if (attempt + 1 < VERSION_READ_ATTEMPTS) {
      vTaskDelay(M2T(VERSION_RETRY_DELAY_MS));
    }
  }

  isVerified = false;
  return false;
}
#endif

static bool nokovActiveMarkerDeckTest() {
  if (!isInit) {
    return false;
  }

#ifndef NOKOV_AM_DECK_TEST
  bool ok = readDeckVersion();
  DEBUG_PRINT("Deck FW %s\n", versionString);
  if (!ok) {
    DEBUG_PRINT("Incompatible deck FW: %s\n", versionString);
  }
#else
  isVerified = true;
#endif

  return isVerified;
}

static bool isBrightnessMode(uint8_t mode) {
  return (mode == MODE_PWM) || (mode == MODE_MODULATED);
}

/* Tag ID is a single parameter and goes to its own register; it is valid in
 * every mode (the deck stores it and applies it in NOKOV mode). */
static void handleTagIdUpdate() {
  if (requestedTagId < TAG_ID_MIN || requestedTagId > TAG_ID_MAX) {
    return;
  }

  if (currentTagId != requestedTagId) {
    if (i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_TAG_ID, 1, &requestedTagId)) {
      currentTagId = requestedTagId;
    }
  }
}

/* Uniform brightness for the four LEDs, only meaningful in PWM / MODULATED
 * mode where reg 0x00 is the per-LED brightness (in NOKOV mode the same
 * register carries LED IDs, so it must not be written here). */
static void handleBrightnessUpdate() {
  if (!isBrightnessMode(currentDeckMode)) {
    return;
  }

  if (currentBrt != requestedBrt) {
    uint8_t brightness[LED_COUNT];
    for (int led = 0; led < LED_COUNT; led++) {
      brightness[led] = requestedBrt;
    }
    if (i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_LED, LED_COUNT, brightness)) {
      currentBrt = requestedBrt;
    }
  }
}

/* The config registers are one-shot values (no LED output involved) and are
 * pushed once after boot and whenever the CF parameter changes. */
static void handleFpsUpdate() {
  if (currentFps != requestedFps) {
    if (i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_FPS, 1, &requestedFps)) {
      currentFps = requestedFps;
    }
  }
}

static void handleModFreqUpdate() {
  if (requestedModFreq < MOD_FREQ_MIN || requestedModFreq > MOD_FREQ_MAX) {
    return;
  }

  if (currentModFreq != requestedModFreq) {
    uint8_t payload[4];
    payload[0] = (uint8_t)(requestedModFreq & 0xff);
    payload[1] = (uint8_t)((requestedModFreq >> 8) & 0xff);
    payload[2] = (uint8_t)((requestedModFreq >> 16) & 0xff);
    payload[3] = (uint8_t)((requestedModFreq >> 24) & 0xff);
    if (i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_MODF, 4, payload)) {
      currentModFreq = requestedModFreq;
    }
  }
}

static void handleBurstUpdate() {
  if (requestedBurstUs < BURST_US_MIN || requestedBurstUs > BURST_US_MAX) {
    return;
  }

  if (currentBurstUs != requestedBurstUs) {
    uint8_t payload[2];
    payload[0] = (uint8_t)(requestedBurstUs & 0xff);
    payload[1] = (uint8_t)((requestedBurstUs >> 8) & 0xff);
    if (i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_BURST, 2, payload)) {
      currentBurstUs = requestedBurstUs;
    }
  }
}

static void handleConstTimeoutUpdate() {
  if (currentConstTimeout != requestedConstTimeout) {
    if (i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_CONTIMEOUT, 1, &requestedConstTimeout)) {
      currentConstTimeout = requestedConstTimeout;
    }
  }
}

static void handleModeUpdate() {
  if (currentDeckMode != requestedDeckMode) {
    if (!i2cdevWriteReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_MODE, 1, &requestedDeckMode)) {
      return;
    }

    uint8_t prevMode = currentDeckMode;
    currentDeckMode = requestedDeckMode;

    // Re-send the brightness when entering a brightness mode
    currentBrt = 0xffff;

    // A sentinel (0xff) means this is the initial config push, not a real change
    if (prevMode != 0xff) {
      eventTrigger_nokovModeChanged_payload.mode = currentDeckMode;
      eventTrigger(&eventTrigger_nokovModeChanged);
    }
  }
}

static void handleButtonSensorRead() {
  if (doPollDeckButtonSensor) {
    uint32_t now = xTaskGetTickCount();
    if (now > nextPollTime) {
      i2cdevReadReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_BUTTON_SENSOR, 1, &deckButtonSensorValue);
      nextPollTime = now + pollIntervall;
    }
  }
}

static void task(void *param) {
  systemWaitStart();

#ifdef NOKOV_AM_DECK_TEST
  while (!nokovDeckCanStart) {
    vTaskDelay(100);
  }
  i2cOk = i2cdevReadReg8(I2C1_DEV, NOKOV_ACTIVE_MARKER_DECK_I2C_ADDRESS, MEM_ADR_VER, VERSION_STRING_LEN, (uint8_t*)versionString);
#endif

  while (1) {
    if (isVerified) {
      handleModeUpdate();
      handleTagIdUpdate();
      handleBrightnessUpdate();
      handleFpsUpdate();
      handleModFreqUpdate();
      handleBurstUpdate();
      handleConstTimeoutUpdate();
      handleButtonSensorRead();
    }

    int delay = DEFAULT_UPDATE_PERIOD_MS;
    if (doPollDeckButtonSensor) {
      delay = POLL_UPDATE_PERIOD_MS;
    }

    vTaskDelay(M2T(delay));
  }

}

static const DeckDriver nokovDeckInfo = {
  .vid = NOKOV_AM_DECK_VID,
  .pid = NOKOV_AM_DECK_PID,
  .name = "nokovAM",
  .requiredKalmanEstimatorAttitudeReversionOff = true,

  .init = nokovActiveMarkerDeckInit,
  .test = nokovActiveMarkerDeckTest,
};

DECK_DRIVER(nokovDeckInfo);

/**
 *
 * The Nokov Active Marker deck is designed for the Nokov mocap system. The
 * deck has 4 arms with one IR LED on the tip of each arm and a light sensor
 * (with a user button) in the center of the deck.
 *
 * The deck is configured using the parameter sub system, for details on which
 * parameter to use, see below. Changed values are pushed to the deck over
 * I2C within about one second, and the full parameter set is pushed once
 * after boot.
 * Values survive a copter power cycle only when stored as persistent
 * parameters (cfclient "Persistent" column or cflib persistent_store),
 * otherwise they fall back to the defaults on power up.
 */
PARAM_GROUP_START(nokovAMD)

/**
 * @brief Nokov Tag ID (default: 1, range: 1 - 170)
 *
 * The deck is identified by a single Tag ID in the range 1 - 170. The deck
 * firmware derives the flash pattern of the four LEDs from this ID.
 *
 * Written to deck register 0x03 and valid in every mode (the deck stores it
 * and applies it in NOKOV mode). Out-of-range values are ignored.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_PERSISTENT, id, &requestedTagId)

/**
 * @brief LED brightness in PWM / MODULATED mode (default: 255, range: 0 - 255)
 *
 * Brightness of all four LEDs, 0 - 255, written to deck register 0x00. Only
 * used in PWM and MODULATED mode; in NOKOV mode the flash pattern is defined
 * by the Tag ID and this register carries LED IDs instead, so it is not
 * written.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_PERSISTENT, brt, &requestedBrt)

/**
 * @brief Default frame rate (default: 160, range: 1 - 255 fps)
 *
 * Written to deck register 0x04, equivalent to the deck's FPS= command. The
 * deck self-drives its frame interval in NOKOV_SELF / NOKOV_COAST, so this is
 * the strobe rate when the deck is not locked to an IR sync signal.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_PERSISTENT, fps, &requestedFps)

/**
 * @brief MODULATED frequency (default: 42000, range: 8 - 100000 Hz)
 *
 * Written to deck register 0x05 (u32, little endian), equivalent to the
 * deck's MODF command. Applies immediately while in MODULATED mode;
 * out-of-range values are ignored.
 */
PARAM_ADD_CORE(PARAM_UINT32 | PARAM_PERSISTENT, modf, &requestedModFreq)

/**
 * @brief Strobe burst duration (default: 400, range: 50 - 5000 us)
 *
 * Written to deck register 0x06 (u16, little endian), equivalent to the
 * deck's FLASHUS= command. Shorter bursts are dimmer but less likely to be
 * picked up as ambient IR by the cameras.
 */
PARAM_ADD_CORE(PARAM_UINT16 | PARAM_PERSISTENT, burst, &requestedBurstUs)

/**
 * @brief Const-on sync timeout (default: 1, 0 = disabled, range: 0 - 255 s)
 *
 * Written to deck register 0x07, equivalent to the deck's CONTIMEOUT=
 * command. Only const-on entered from the IR receiver times out; an explicit
 * CF / USB mode change is not affected.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_PERSISTENT, contimeout, &requestedConstTimeout)

/**
 * @brief Off(0), pwm(1), modulated(2) or nokov(3)
 *
 * |    Mode    |    Value      |         Comment             | \n
 * | -          | -             | -                           | \n
 * | OFF        |   0           |    Always off               | \n
 * | PWM        |   1           |    Always on, PWM modulated | \n
 * | MODULATED  |   2           |    Switching                | \n
 * | NOKOV      |   3 (default) |    Nokov Active Marker mode | \n
 *
 *
 * ### Off mode
 *
 * All marker LEDs are turned off.
 *
 * ### PWM mode
 *
 * The marker LEDs are turned on and PWM modulated. The brightness of the LEDs
 * is set by the brt parameter, in the range 0 - 255.
 *
 * ### Modulated mode
 *
 * The LEDs are switched on and off at around 42 kHz (24 micro seconds cycle).
 * The brightness of the LEDs during the "on" part of the cycle is set by the
 * brt parameter, in the range 0 - 255.
 *
 * ### Nokov mode
 *
 * In this mode the deck emits the Nokov active marker code sequence for the
 * Tag ID set by the id parameter. The Nokov camera system identifies the tag
 * by the flash pattern of its four LEDs.
 *
 * A mode change is written to deck register 0x01 and raises the
 * nokovModeChanged event. A Crazyflie boot that probes the deck (version
 * register 0x10) also switches the deck to Nokov mode.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_PERSISTENT, mode, &requestedDeckMode)

/**
 * @brief Poll the deck button at 10 ms for production test (default: 0)
 *
 * 0 = off (normal operation). Any other value enables polling of the deck
 * button register 0x02 and reduces the configuration update period from 1 s
 * to 10 ms; the button state is then available in the nokovAMD.btSns log
 * variable. Keep 0 unless running the deck production test.
 */
PARAM_ADD(PARAM_UINT8, poll, &doPollDeckButtonSensor)

#ifdef NOKOV_AM_DECK_TEST
/**
 * @brief Production test only: release the deck task to read the version (default: 0)
 *
 * Present only in NOKOV_AM_DECK_TEST builds; the deck task waits until this
 * parameter is set, so the version read and handshake can be observed at a
 * controlled moment.
 */
PARAM_ADD(PARAM_UINT8, canStart, &nokovDeckCanStart)
#endif

PARAM_GROUP_STOP(nokovAMD)

/**
 * The deck parameter group tells us which decks are connected.
 * There is one parameter per official deck and the parameter is nonzero if the
 * deck is connected.
 */
PARAM_GROUP_START(deck)

/**
 * @brief Nonzero if the Nokov Active Marker deck driver is loaded
 *
 * Set when the deck is discovered (1) and 0 otherwise. Loading only means the
 * driver runs; use the nokovAMD.i2cOk log variable to check that the version
 * handshake with the deck succeeded.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, nokovActiveMarker, &isInit)

PARAM_GROUP_STOP(deck)

LOG_GROUP_START(nokovAMD)
LOG_ADD(LOG_UINT8, btSns, &deckButtonSensorValue)
LOG_ADD(LOG_UINT8, i2cOk, &i2cOk)
LOG_GROUP_STOP(nokovAMD)