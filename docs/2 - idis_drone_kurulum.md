# YMIDIS Railway Drone Bölüm 2: Proje Paketi ve Ek Kurulumlar

**Hazırlayan(lar):** [Yakup Gülcan]  
**Tarih:** [03.03.2026]  

---

## 1. Ön Koşullar (Prerequisites)
Bu kuruluma geçmeden önce Birinci Bölümdeki (`1 - ardupilot_sitl_kurulum.md`) adımların başarıyla tamamlanmış olması gerekmektedir:
- **ROS-2:** Humble sürümü kurulu olmalı.
- **ArduPilot SITL:** ArduPilot 4.5 sürümünün ve gerekli paketlerin (MAVProxy vb.) kurulu olması.
- **Gazebo Harmonic:** Kurulmuş ve `~/.bashrc` dosyasında `GZ_VERSION` vb. ortam değişkenlerinin tanımlanmış olması.
- **MAVROS:** İlgili ROS 2 paketlerinin ve datasetlerin (GeographicLib) kurulu olması.

---

## 2. Kurulum Adımları
Adım adım kurulum süreçleri:

### 2.1. idis_drone Paketinin İndirilmesi ve Derlenmesi
1. Çalışma alanınızın `src` dizinine giderek projeyi GitHub'dan klonlayın:
   ```bash
   cd ~/ros2_ws/src
   git clone https://github.com/yakupgulcan/YMIDIS_Railway_Drone.git
   ```
2. `git clone` işleminin ardından `src` dizini altında oluşturulan proje klasörünün adını (Örn: `YMIDIS_Railway_Drone`), dosyalarda sorun yaşamamak için `idis_drone` olarak değiştiriniz:
   ```bash
   mv YMIDIS_Railway_Drone idis_drone
   ```
3. Bağımlılıkları ve paketi derlemek için çalışma alanınızın kök dizinine dönüp aşağıdaki colcon kodunu çalıştırın:
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select idis_drone --symlink-install
   ```
4. Derleme işlemi sonrasında paketinizin terminalde görünür olması için çalışma alanınızı source edin:
   ```bash
   source install/setup.bash
   ```

### 2.2. Gerekli Python Kütüphanelerinin Kurulumu
Özel GCS arayüzü (`custom_gcs.py`) ve yapay zeka tabanlı ray tespiti scriptlerinin (`rail_segmentation.py`) çalışabilmesi için ek Python kütüphanelerine (Örn: PySide6, Torch) ihtiyaç duyulmaktadır:
1. Sisteminizde bir Nvidia grafik kartı (GPU) bulunuyorsa, bu kart için gerekli NVIDIA sürücülerini indirerek **PyTorch'u CUDA destekli olarak** kurmanız, görüntü işleme (segmentasyon) performansı açısından son derece önemlidir. Hangi komutla kuracağınızı öğrenmek için yapay zeka araçlarından (ChatGPT vb.) veya [PyTorch resmi sitesinden](https://pytorch.org/get-started/locally/) destek alarak kurulumunuzu gerçekleştirebilirsiniz.
2. Geriye kalan gerekli kütüphaneleri sisteminize kurmak için aşağıdaki pip komutunu çalıştırın:
   ```bash
   pip3 install PySide6 matplotlib torchvision opencv-python numpy transformers
   ```

### 2.3. Model ve World Dosyalarının İndirilmesi
Gazebo simülasyon ortamında projenin test edilebilmesi için özel tren ve drone modellerine ek olarak projenin dünya (world) dosyalarına ihtiyaç duyulmaktadır:
1. Aşağıdaki Google Drive bağlantısından ilgili modeli ve dünya dosyasını indirin:
   - **Model ve World Dosyaları İndirme Linki:** [Link Buraya Gelecek]
2. İndirdiğiniz arşiv dosyasını dizine çıkartarak ilgili dosyaları Gazebo veya `ros2_ws` proje dizinlerine kopyalayın. Örneğin:
   - Modelleri: `~/ros2_ws/src/idis_drone/models` dizinine,
   - Dünya dosyalarını: `~/ros2_ws/src/idis_drone/worlds` dizinine taşıyın.
3. Paketin altındaki bu özel Gazebo model dosyalarınızı sisteme tanıtabilmek için `~/.bashrc` dosyanıza aşağıdaki satırları ekleyerek terminalinizi kapatıp açın *(veya `source ~/.bashrc` yapın)*:
   ```bash
   export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:/home/$USER/ros2_ws/src/idis_drone/models
   ```
   *(Not: `$USER` değişkeni sistemdeki kullanıcı adınızı otomatik olarak alır.)*

### 2.4. Segformer Model Checkpoint Dosyalarının İndirilmesi
Kameradan algılanan görüntü üzerinde ray tespiti yapılabilmesi için daha önce eğitilmiş bilgisayarlı görü model ağırlıklarının (checkpoint) kullanılması gerekmektedir:
1. Aşağıdaki bağlantıdan Segformer model checkpoint dosyalarını sisteminize indirin:
   - **Segformer Checkpoint İndirme Linki:** [Link Buraya Gelecek]
2. İndirdiğiniz dosyaları sisteminizde istediğiniz bir konuma yerleştirin ve zip'ten çıkarın. 
3. Çalışma alanınızdaki `idis_drone/rail_segmentation.py` dosyasını bir metin editörü ile açın ve içerisindeki `MODEL_PATH` değişkenini klasörün güncel çıkartıldığı yolu işaret edecek şekilde düzenleyin. 
   *(Örn: `MODEL_PATH = "/home/$USER/Downloads/checkpoint-3184"`)*

---

## 3. Çalıştırma Doğrulamaları
Bu adıma kadar olan tüm paket kurulumlarınız tamamlanmıştır. 

Simülasyon ortamını başlatmak, GCS (Yer İstasyonu) arayüzünü kullanmak ve ray tespitini çalıştırmak için **`3 - idis_drone_kullanim_kilavuzu.md`** belgesini referans alabilirsiniz. MAVROS/ROS 2 hataları alırsanız 1. dökümandaki "Troubleshooting" sekmesine göz atınız.
