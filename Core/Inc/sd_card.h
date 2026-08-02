/*
 * sd_card.h
 *
 *  Created on: 2 Ağu 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_SD_CARD_H_
#define INC_SD_CARD_H_

#include <stdbool.h>

// SD Kart Modülü Fonksiyonları
void SD_Card_Init(void);
bool SD_Card_Enqueue(const char* data_string);
void SD_Card_Process(void);


#endif /* INC_SD_CARD_H_ */
