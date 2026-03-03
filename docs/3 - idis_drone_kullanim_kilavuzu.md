# YMIDIS Railway Drone Kullanım Kılavuzu

**Hazırlayan(lar):** [Yakup Gülcan]  
**Tarih:** [03.03.2026]  

---

## 1. Simülasyon Ortamının Başlatılması
Kurulum adımlarını tamamladıktan sonra sistemi kullanmaya başlamak için simülasyon ortamının ve haberleşme köprülerinin çalıştırılması gerekmektedir:

### 1.1. SITL ve Gazebo'nun Çalıştırılması
Terminalde aşağıdaki komutu çalıştırarak ArduPilot SITL, Gazebo ve RVIZ ortamını başlatın:
```bash
ros2 launch ardupilot_gz_bringup rail_empty_world.launch.py
```


### 1.2. MAVROS Bağlantısının Sağlanması
Yeni bir terminal açarak ROS 2 ile ArduPilot (SITL) arasındaki haberleşmeyi sağlayacak MAVROS düğümünü başlatın. SITL genellikle `tcp:5760` veya `udp://127.0.0.1:14551@14555` portlarına çıkış verir:
```bash
ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14551@14555
```
Bağlantıyı doğrulamak için farklı bir terminalde `ros2 topic echo /mavros/state` komutunu çalıştırarak `connected: true` ibaresini görebilirsiniz.

---

## 2. Gelişmiş Drone Kontrol Arayüzü (GCS)
Proje kapsamında MAVROS üzerinden dronun yönetimini sağlamak ve kamera görüntülerini izleyebilmek için özel bir Yer Kontrol İstasyonu (GCS) arayüzü geliştirilmiştir.

### 2.1. Arayüzün Başlatılması
Arayüzü başlatmak için sisteminizde aşağıdaki komutu çalıştırın:
```bash
ros2 run idis_drone custom_gcs.py
```

### 2.2. Arayüz Bileşenleri ve Kullanımı
Arayüz birden fazla sekmeye ve özelliğe sahiptir:
- **Kamera Görüntüsü (Sol Panel):** Dronun alt veya ön kamerasından simülasyon içerisinde yayınlanan canlı görüntü (`/camera/image`) bu alanda izlenebilir.
- **Drone Durumu:** Mevcut uçuş modu (STABILIZE, GUIDED, AUTO vb.), ARM durumu, irtifa ve GPS/Lokal konum bilgileri anlık olarak üst kısımda tablo halinde sunulur.
- **Ana Kontrol Sekmesi:** 
  - **Otonom Görev (Waypoint):** `.waypoints` uzantılı qgroundcontrol/missionplanner görev dosyanızı seçip "GÖREVİ YÜKLE VE BAŞLAT" butonuna bastığınızda, dron otomatik olarak GUIDED moduna geçer, ARM olur, kalkış yapar (10m) ve görev noktalarını (AUTO moduyla) dolaşmaya başlar.
  - **Gimbal Kontrolü:** Kameranın bakış açısını Roll, Pitch, Yaw değerleri girerek manuel olarak yönlendirebilirsiniz. (Örn: Ekranın tam altını görmek için Pitch değerini -90 olarak ayarlayın).
  - **Acil Durum & Hızlı Komutlar:** RTL (Eve Dönüş) ve LAND (İniş) butonları ile acil durumlarda drona anında müdahale edebilir veya belirlenen irtifada stabil kalkış testleri gerçekleştirebilirsiniz.
- **Uçuş Modları Sekmesi:** STABILIZE, LOITER, GUIDED, AUTO, RTL gibi modlar arası tek tıkla geçiş yapmanızı sağlar.
- **Harita Sekmesi:** Dronun lokal konumunu (X/Y ekseni) ve ona atanmış waypoint (hedef nokta) koordinatlarını grafik üzerinde anlık olarak çizer.
- **Manuel Kontrol Sekmesi:** Klavyenizdeki Yön Tuşları ile `W, A, S, D` tuşlarını kullanarak drone'u simülasyon içerisinde manuel uçurabilmenize olanak tanır (hız kontrolü `TwistStamped` üzerinden sağlanmaktadır). Hızlıca durdurmak için Boşluk (Space) tuşu kullanılabilir.
- **Parametreler Sekmesi:** Otopilot üzerindeki parametreleri (Örn: `RTL_ALT`, `GPS_TYPE`) canlı olarak okumanızı (GET) ve yeni değerler yazmanızı (SET) sağlar.

---

## 3. Yapay Zeka ile Ray Tespiti (Segmentasyon) Segmenti
Kameradan alınan görüntüler, eğitilmiş Segformer modeli üzerinden geçirilerek tren raylarının tespiti yapılır. Bu tespitler sonucunda dronun ray merkezine olan yanal sapması (lateral error) ve yönelim hatası (yaw error) hesaplanır.

### 3.1. Algoritmanın Başlatılması
Model yükleme ve işlem süreçlerini başlatmak için ayrı bir terminalde şu komutu çalıştırın:
```bash
ros2 run idis_drone rail_segmentation.py
```

### 3.2. Çalışma Mantığı ve Görüntü Çıktıları
- Algoritma, `SegformerForSemanticSegmentation` ağını kullanarak görüntüdeki rayları segmentlere ayırır (yeşil maske).
- Hedef ray merkezine (kırmızı çizgi) dron kamerasının merkez ekseninden (sarı çizgi) bir vektör çizilerek sapma oranları ekrana yansıtılır.
  - **Mor Çizgi:** Dronun merkezi ile tespit edilen rayın merkezi arasındaki dikey hizadaki *Yanal Sapmayı* piksel ve metre bazında görselleştirir.
- **Canlı Görüntü:** Algoritma çalışırken ekranda `SegFormer Prediction + Centerline` adlı bir OpenCV penceresi açılır ve işlenmiş görüntüyü anlık olarak gösterir.
- **ROS 2 Üzerinden Yayınlanan Veriler:** Algoritma aynı zamanda kontrol döngüsünde (örn: PID) kullanılması amacıyla matematiksel sonuçları topic'ler üzerinden yayınlar:
  - `/segmentation_overlay`: Üzerine çizgiler ve hata metinleri eklenmiş işlenmiş görüntü (RVIZ'den de izlenebilir).
  - `/ray_center_yaw`: Dronun rayı otonom şekilde ortalayabilmesi için `Float32MultiArray` tipinde iki kritik veri yayınlar:
    1. `data[0]`: Yanal sapma miktarı (Lateral error - Metre cinsinden).
    2. `data[1]`: Yönelim hatası (Yaw error - Radyan cinsinden).

*Elde edilen bu iki hata metriği ile drona hız veya ivme komutları (`/mavros/setpoint_velocity/cmd_vel`) gönderilerek rayların otonom olarak uçtan uca takip edilmesi sağlanır.*
