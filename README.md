# IDIS Demiryolu Dronu

ArduPilot SITL, Gazebo ve ROS2 tabanlı otonom ray hattı takip sistemi. Drone, kamera görüntüsü üzerinden SegFormer modeli ile rayı segmente eder; LQR kontrolcüsü ile yanal ve yaw hatalarını minimize ederek ray üzerinde uçuş yapar.

---

## Sistem Mimarisi

```
Gazebo
  └─ /camera/image ──► [rail_segmentation]
                              │
                    /ray_center_yaw [lat_err_m, yaw_err_rad]
                              │
                       [rail_follower_lqr] ──► /mavros/setpoint_raw/local ──► ArduPilot SITL
                              │
                      ~/rail_logs/*.csv

                   /segmentation_overlay ──► (görselleştirme)
```

---

## Bağımlılıklar

| Kategori | Paket / Araç |
|---|---|
| ROS2 | Humble |
| Uçuş kontrolü | MAVROS, ArduPilot SITL, ardupilot_gz |
| Simülasyon | Gazebo Harmonic|
| Python | `torch` (CUDA olmalı), `transformers`, `opencv-python`, `numpy` |
| GUI | `PySide6` (yalnızca `custom_gcs` için) |
| Model | SegFormer checkpoint — `MODEL_PATH` değişkenine yol verilmeli |
Gazebo Model Dosyaları | idis_drone.zip içinde bulunan model dosyaları models altına eklenmeli ve Gazebo model yoluna bashrcden bu yol eklenmeli

---

## Kurulum

**1. Repoyu klonla:**
```bash
cd ~/ros2_ws/src
git clone https://github.com/yakupgulcan/idis_drone.git
```

**2. Gazebo model dosyalarını ekle:**

`idis_drone.zip` içindeki `models/` klasörünü paket dizinine kopyala:
```bash
unzip idis_drone.zip -d /tmp/idis_drone_models
cp -r /tmp/idis_drone_models/models/* ~/ros2_ws/src/idis_drone/models/
```

Ardından Gazebo'nun bu model klasörünü görmesi için `~/.bashrc` dosyasına yolu ekle:
```bash
echo 'export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/ros2_ws/src/idis_drone/models' >> ~/.bashrc
source ~/.bashrc
```

**3. Paketi derle:**
```bash
cd ~/ros2_ws
colcon build --packages-select idis_drone
source install/setup.bash
```

---

## Simülasyon Başlatma

Paket içinde iki farklı Gazebo dünyası bulunur:

```bash
# İstasyon ortamı (düz ray + yapılar)
ros2 launch idis_drone idis_rail_stations.launch.py

# Boş ortam (kavisli ray)
ros2 launch idis_drone rail_empty_world.launch.py
```

Launch dosyaları Gazebo sunucusunu, GUI'yi ve Iris quadcopter modelini birlikte başlatır.

---

## Otonom Ray Takibi (5 Terminal)

**Terminal 1 — Simülasyon (Gazebo + ArduPilot SITL):**
```bash
ros2 launch idis_drone idis_rail_stations.launch.py
```

**Terminal 2 — MAVROS:**
```bash
ros2 launch mavros apm.launch.py fcu_url:="udp://:14550@127.0.0.1:14555"
```

> MAVROS bağlantısı kurulmadan diğer node'lar irtifa verisi ve kontrol komutu gönderemez. FCU URL, ArduPilot SITL'in UDP ayarlarına göre değişebilir.

**Terminal 3 — Ray Segmentasyonu:**
```bash
ros2 run idis_drone rail_segmentation
```

**Terminal 4 — LQR Kontrolcüsü:**
```bash
# Temel kullanım
ros2 run idis_drone rail_follower_lqr

# Log dosyasına isim etiketi eklemek için
ros2 run idis_drone rail_follower_lqr --log-file altitude=5m_kp=09
# Kaydedilen dosya: ~/rail_logs/rail_log_20260430_143022_altitude=5m_kp=09.csv
```

**Terminal 5 — GCS GUI:**

Manuel uçurma ve dronu ray hattı üzerine getirip segmentasyonu başlatma için kullanılır.
```bash
ros2 run idis_drone custom_gcs
```

---

## Node Referansı

### rail_segmentation

| | |
|---|---|
| ROS2 node adı | `segformer_node` |
| Subscribe | `/camera/image` (sensor_msgs/Image) |
| Subscribe | `/mavros/global_position/rel_alt` (std_msgs/Float64) — metre dönüşümü için irtifa |
| Publish | `/ray_center_yaw` (std_msgs/Float32MultiArray) — `[lat_err_m, yaw_err_rad]` |
| Publish | `/segmentation_overlay` (sensor_msgs/Image) — segmentasyon görselleştirmesi |

**Ayarlanabilir sabitler** ([rail_segmentation.py](idis_drone/rail_segmentation.py) başında):

```python
MODEL_PATH = "/home/yakupn22/Downloads/checkpoint-3184"  # SegFormer checkpoint yolu
INPUT_SIZE = (384, 384)   # Model giriş çözünürlüğü
_vis_every = 3            # Her N frame'de bir overlay çiz (1 = her frame)
```

Segmentasyon bulunamazsa (piksel sayısı < 50) hata sıfır olarak yayınlanır (failsafe).

---

### rail_follower_lqr

| | |
|---|---|
| ROS2 node adı | `rail_follower_lqg` |
| Subscribe | `/ray_center_yaw` (std_msgs/Float32MultiArray) |
| Subscribe | `/mavros/local_position/velocity_body` (geometry_msgs/TwistStamped) |
| Publish | `/mavros/setpoint_raw/local` (mavros_msgs/PositionTarget) — BODY_NED frame |

**Kontrol parametreleri** ([rail_follower_lqr.py](idis_drone/rail_follower_lqr.py)):

| Parametre | Değer | Açıklama |
|---|---|---|
| `dt` | 0.1 s | Kontrol döngüsü periyodu (10 Hz) |
| `max_vy` | 0.2 m/s | Maksimum yanal hız komutu |
| `max_wz` | 0.1 rad/s | Maksimum yaw rate komutu |
| `velocity.x` | 2.0 m/s | Sabit ileri hız (değiştirilirse K yeniden hesaplanmalı) |

**CLI argümanı:**

```bash
--log-file SUFFIX
```

Log dosyaları `~/rail_logs/` klasörüne kaydedilir. Format: `rail_log_YYYYMMDD_HHMMSS[_SUFFIX].csv`

**CSV sütunları:** `timestamp_s`, `raw_ey`, `raw_epsi`, `cmd_vy`, `cmd_wz`, `act_vx`, `act_vy`, `act_yaw_rate`

---

### rail_data_logger

Uçuş verilerini görselleştirmek için kullanılır.

```bash
# Terminalden grafik göster
ros2 run idis_drone rail_data_logger --file ~/rail_logs/rail_log_XXX.csv

# PNG olarak kaydet
ros2 run idis_drone rail_data_logger --file ~/rail_logs/rail_log_XXX.csv --save-png cikti.png
```

4 subplot üretir: yanal hata, yaw hatası, LQR komutları, gerçek gövde hızları.

---

## Yardımcı Node'lar

| Komut | Açıklama |
|---|---|
| `ros2 run idis_drone show_camera` | `/camera/image` topic'ini OpenCV penceresinde gösterir |
| `ros2 run idis_drone save_frames` | 3 fps ile kare kaydeder; GPS metadata'sı JSON olarak yazılır (`~/frames_*/`) |
| `ros2 run idis_drone save_video` | Kamera akışını `output_video.mp4` olarak kaydeder |
| `ros2 run idis_drone custom_gcs` | PySide6 GCS GUI (mission planlama, manuel kontrol, harita, parametre okuma/yazma) |
| `ros2 run idis_drone two_meter_forward` | Test: kalk → Y ekseninde 10m hareket → in |

---

## Repo Yapısı

```
idis_drone/
├── idis_drone/
│   ├── rail_segmentation.py      # SegFormer çıkarımı, /ray_center_yaw yayını
│   ├── rail_follower_lqr.py      # LQR + Luenberger observer, MAVROS komutu
│   ├── rail_data_logger.py       # CsvWriter (logger) + RailPlotter (görselleştirme)
│   ├── custom_gcs.py             # PySide6 GCS GUI
│   ├── show_camera.py            # Kamera görüntüleyici
│   ├── save_frames.py            # Frame kaydedici
│   ├── save_video.py             # Video kaydedici
│   └── two_meter_forward.py      # Test mission scripti
├── launch/
│   ├── idis_rail_stations.launch.py   # İstasyon dünyası
│   └── rail_empty_world.launch.py     # Boş kavisli ray dünyası
├── models/                       # Gazebo ray, tren ve sahne modelleri
├── worlds/                       # Gazebo SDF dünya dosyaları
├── package.xml
└── setup.py
```
