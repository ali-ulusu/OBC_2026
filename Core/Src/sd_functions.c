/*
 * sd_functions.c
 * Orijinal Yazar: ControllersTech
 * Revize Eden: TMUY Uçuş Takımı (OBC Optimizasyonu)
 * Açıklama: Printf bağımlılıkları kaldırılmış, sadece uçuş (loglama)
 * için gerekli olan FatFs fonksiyonlarını barındırır.
 */

#include "sd_functions.h" // Kendi projendeki isme göre değiştir (sd_functions.h olabilir)
#include "fatfs.h"
#include "sd_diskio_spi.h"
#include "sd_spi.h"
#include <string.h>
#include "ff.h"

char sd_path[4];
FATFS fs;

// --- UÇUŞ BİLGİSAYARI İÇİN GEREKLİ FONKSİYONLAR ---

int sd_mount(void) {
    FRESULT res;

    // SPI Sürücüsünü FatFs'ye Bağla
    if (FATFS_LinkDriver(&SD_Driver, sd_path) != 0) {
        return FR_DISK_ERR;
    }

    // Diski Donanımsal Olarak Başlat
    DSTATUS stat = disk_initialize(0);
    if (stat != 0) {
        return FR_NOT_READY;
    }

    // Dosya Sistemini Bağla (Mount)
    res = f_mount(&fs, sd_path, 1);
    if (res == FR_OK) {
        return FR_OK; // Başarılı
    }

    return res; // Hata kodunu döndür
}

int sd_unmount(void) {
    FRESULT res = f_mount(NULL, sd_path, 1);
    return res;
}

// Dosyayı baştan oluşturup yazar (Header/Başlık için kullanılır)
int sd_write_file(const char *filename, const char *text) {
    FIL file;
    UINT bw;
    FRESULT res = f_open(&file, filename, FA_CREATE_ALWAYS | FA_WRITE);
    if (res != FR_OK) return res;

    res = f_write(&file, text, strlen(text), &bw);
    f_close(&file);

    return (res == FR_OK && bw == strlen(text)) ? FR_OK : FR_DISK_ERR;
}

// Otonomi sırasında veriyi dosyanın sonuna ekler (Sürekli Loglama)
int sd_append_file(const char *filename, const char *text) {
    FIL file;
    UINT bw;

    // Dosyayı aç veya yoksa oluştur
    FRESULT res = f_open(&file, filename, FA_OPEN_ALWAYS | FA_WRITE);
    if (res != FR_OK) return res;

    // İmleci dosyanın sonuna götür
    res = f_lseek(&file, f_size(&file));
    if (res != FR_OK) {
        f_close(&file);
        return res;
    }

    // Veriyi yaz
    res = f_write(&file, text, strlen(text), &bw);

    // ZORUNLU: Dosyayı kapat ki veri kalıcı olarak SD karta çakılsın
    f_close(&file);

    return (res == FR_OK && bw == strlen(text)) ? FR_OK : FR_DISK_ERR;
}
