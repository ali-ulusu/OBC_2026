/*
 * sd_card.c
 *
 * Created on: 2 Ağu 2026
 * Author: BURHAN ULUSU
 * Updated: DMA/SPI ControllersTech Kütüphanesi Entegrasyonu
 */

#include "sd_card.h"
#include "sd_functions.h" // YENİ: ControllersTech üst seviye kütüphanesi
#include "fatfs.h"
#include <string.h>
#include <stdio.h>

#define MAX_QUEUE_SIZE 5       // Kuyrukta maksimum bekleyebilecek satır sayısı
#define MAX_STRING_LENGTH 300  // Şartname telemetri paketi genişliği
#define FILE_NAME "TMUY_Ucus.csv" // Dosya adı (FatFs 8.3 formatına uygun kısalttık, emin olmak için)

// Dairesel Tampon (Ring Buffer) Değişkenleri
static char sd_queue[MAX_QUEUE_SIZE][MAX_STRING_LENGTH];
static uint8_t head = 0; // Okunacak verinin indeksi (Çıkış)
static uint8_t tail = 0; // Yazılacak verinin indeksi (Giriş)
static uint8_t count = 0; // Kuyruktaki mevcut eleman sayısı

static bool is_sd_ready = false;

// STM32 başlarken sadece 1 kere çağrılacak
void SD_Card_Init(void) {
    // 1. Yeni kütüphanenin güvenli Mount fonksiyonunu kullan
    if (sd_mount() == FR_OK) {
        is_sd_ready = true;

        // 2. CSV için başlık (Header) satırını yaz
        // Kütüphanedeki sd_write_file (FA_CREATE_ALWAYS) kullanıyoruz.
        // Varsa siler baştan yazar, yoksa oluşturur. Temiz başlangıç.
        char header[] = "PAKET NUMARASI,UYDU STATÜSÜ,HATA KODU,GÖNDERME SAATİ,BASINÇ,YÜKSEKLİK,İNİŞ HIZI,SICAKLIK,PİL GERİLİMİ,GPS LATITUDE,GPS LONGITUDE,GPS ALTITUDE,PITCH,ROLL,YAW,RHRHRH,TAKIM NUMARASI\n";

        if (sd_write_file(FILE_NAME, header) == FR_OK) {
            // Başlık başarıyla yazıldı
        } else {
            is_sd_ready = false; // Yazılamadıysa kart bozuk olabilir
        }
    } else {
        is_sd_ready = false; // Mount edilemedi
    }
}

// Telemetri paketini (veya herhangi bir logu) RAM'deki kuyruğa atar (BLOKLAMAZ)
bool SD_Card_Enqueue(const char* data_string) {
    if (count >= MAX_QUEUE_SIZE) {
        return false; // Kuyruk dolu!
    }

    // Gelen string'i kuyruğun tail (giriş) ucuna kopyala
    strncpy(sd_queue[tail], data_string, MAX_STRING_LENGTH - 1);
    sd_queue[tail][MAX_STRING_LENGTH - 1] = '\0'; // Güvenlik (Null terminator)

    tail = (tail + 1) % MAX_QUEUE_SIZE;
    count++;
    return true;
}

// Ana Super-Loop (while(1)) içinden periyodik çağrılır.
// İşlemci müsaitse SD karta 1 satır yazar.
void SD_Card_Process(void) {
    // SD kart hazır değilse veya kuyruk boşsa anında çık
    if (!is_sd_ready || count == 0) {
        return;
    }

    // Kuyruğun başındaki (head) veriyi SD karta APPEND (Sona ekle) yöntemiyle yaz
    // sd_append_file fonksiyonu içeride f_open, f_write ve en önemlisi f_close yapar.
    // f_close yapıldığı için veri anında fiziksel diske ZORLANIR (f_sync gibi).
    // Güç o an kesilse bile veri kurtulur.
    int res = sd_append_file(FILE_NAME, sd_queue[head]);

    if (res == FR_OK) {
        // Başarıyla diske yazıldı, kuyruktan çıkar
        head = (head + 1) % MAX_QUEUE_SIZE;
        count--;
    } else {
        // Eğer hata verdiyse (Örn: titreşimden SD kart temassızlığı)
        // Bir sonraki döngüde tekrar denemesi için head/count değiştirmeden çık.
        // İstersen burada ufak bir sd_mount() denemesi bile tetikleyebilirsin.
    }
}
