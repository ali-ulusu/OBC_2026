from pymavlink import mavutil
import time

# DİKKAT: USB-TTL dönüştürücünün takılı olduğu COM portunu buraya yaz
PORT = 'COM7' 
BAUD_RATE = 115200

print(f"Sanal F405 {PORT} üzerinden başlatılıyor...")
try:
    master = mavutil.mavlink_connection(PORT, baud=BAUD_RATE)
except Exception as e:
    print(f"Hata: Port açılamadı. Kabloyu ve port numarasını kontrol et. Hata: {e}")
    exit()

print("Bağlantı başarılı. Sahte GPS verileri gönderiliyor...")

# Sistemin çalışma anını sıfır noktası kabul ediyoruz (Zaman taşmasını önlemek için)
start_time = time.time()

# Aksaray Tuz Gölü Yarışma Alanı civarı başlangıç koordinatları
base_lat = 38.831800 
base_lon = 33.305600
gps_alt = 0.0

while True:
    current_time = time.time()
    time_boot_ms = int((current_time - start_time) * 1000)

    # 1. Heartbeat Mesajı (ArduPilot yaşadığını belli eder)
    master.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_QUADROTOR, 
        mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 
        0, 0, 0
    )
    
    # Rüzgarda sürükleniyormuş gibi koordinatları ufak ufak değiştirelim
    base_lat += 0.000010
    base_lon += 0.000015
    gps_alt += 1.5 # GPS irtifası da saniyede 1.5 metre artsın
    
    # MAVLink protokolü koordinatları tam sayı olarak (1E7 ile çarpılmış) ister
    lat_int = int(base_lat * 10000000)
    lon_int = int(base_lon * 10000000)
    alt_mm = int(gps_alt * 1000)
    
    # 2. GPS (Global Position Int) Mesajı
    # (time_boot_ms, lat, lon, alt, relative_alt, vx, vy, vz, hdg)
    master.mav.global_position_int_send(
        time_boot_ms, 
        lat_int, 
        lon_int, 
        alt_mm,     # Deniz seviyesi irtifası
        alt_mm,     # Yerden yükseklik
        0, 0, 0, 0  # Hız verilerini şimdilik 0 gönderiyoruz
    )
    
    print(f"MAVLink -> Lat: {base_lat:.6f} | Lon: {base_lon:.6f} | GPS_Alt: {gps_alt:.1f} m")
    
    time.sleep(1) # Saniyede 1 kere (1 Hz) gönder