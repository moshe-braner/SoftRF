/*
 * Buzzer.h
 * Copyright (C) 2016-2021 Linar Yusupov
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

#ifndef BUZZERHELPER_H
#define BUZZERHELPER_H

#define ALARM_TONE_HZ     2700
#define ALARM_TONE_MS     1000

/* different sounds for different alarm levels: */
#if defined(ESP32)
#define ALARM_TONE_HZ_LOW        2700
#define ALARM_TONE_HZ_IMPORTANT  3000
#define ALARM_TONE_HZ_URGENT     3300
#else  // nRF52
// changed frequencies to fit X1 and T1000E acoustical repsonse
#define ALARM_TONE_HZ_LOW        (hw_info.model == SOFTRF_MODEL_CARD_MK3?  860 : 2300)
#define ALARM_TONE_HZ_IMPORTANT  (hw_info.model == SOFTRF_MODEL_CARD_MK3? 1160 : 2500)
#define ALARM_TONE_HZ_URGENT     (hw_info.model == SOFTRF_MODEL_CARD_MK3? 1340 : 2700)
#endif

#define ALARM_BEEPS_LOW        1
#define ALARM_BEEPS_IMPORTANT  2
#define ALARM_BEEPS_URGENT     5
#define ALARM_TONE_MS_LOW       700
#define ALARM_TONE_MS_IMPORTANT 250
#define ALARM_TONE_MS_URGENT    140
#define ALARM_MULTI_GAP_MS 50

enum
{
	BUZZER_OFF,
	BUZZER_VOLUME_LOW,
	BUZZER_VOLUME_FULL,
	BUZZER_EXT
};

void Buzzer_setup(void);
bool Buzzer_Notify(int8_t, bool);
void Buzzer_loop(void);
void Buzzer_fini(void);

#endif /* BUZZERHELPER_H */
