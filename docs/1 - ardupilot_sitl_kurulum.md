# YMIDIS Railway Drone Bölüm 1: ArduPilot SITL Kurulum Rehberi

**Hazırlayan(lar):** [Yakup Gülcan]  
**Tarih:** [03.03.2026]  

---

## 1. Ön Koşullar (Prerequisites)
Bu kurulumu yapmadan önce sistemde yüklü veya hazır olması gereken donanım ve yazılımlar:
- **İşletim Sistemi:** Ubuntu 22.04 Dual boot veya tek işletim sistemi olarak kurulmuş olmalıdır. (Dual boot kurulum için video -> [Ubuntu Kurulumu](https://www.youtube.com/watch?v=BEEbB7D9tCE))

## 2. Kurulum Adımları
Adım adım kurulum süreçleri:

### 2.1. ROS2 Humble Kurulumu
1. ROS2 Humble Desktop Full sürümünün kurulumu için resmi [ROS2 Humble Kurulumu](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) bağlantısındaki adımları sırasıyla takip edin.
2. ROS2 kurulumunuz tamamlandıktan sonra işlemlerinize devam edebilirsiniz.
3. Terminalin her açılışında ortam değişkenlerinin source edilebilmesi için `~/.bashrc` dosyasını düzenleyin:
   ```bash
   cd ~
   gedit ~/.bashrc
   ```
4. Açılan dosyanın en altına aşağıdaki satırları ekleyip kaydedin:
   ```bash
   source /opt/ros/humble/setup.bash
   source /usr/share/colcon_cd/function/colcon_cd.sh
   export _colcon_cd_root=/opt/ros/humble/
   source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
   ```

### 2.2. ArduPilot SITL ve Gerekli Paketlerin Kurulumu
1. Gerekli araç kurulumları için aşağıdaki komutları çalıştırın:
   ```bash
   sudo apt install python3-pip
   sudo apt install python3-vcstool
   sudo apt install python3-rosdep2
   sudo apt install python3-dev libtool libffi-dev
   ```
2. MAVProxy kurulumunu gerçekleştirin ve executable path değişkenini dışa aktarın:
   ```bash
   pip3 install --user MAVProxy
   export PATH=$PATH:~/.local/bin
   ```
3. Ardupilot SITL kurulumu için [ROS2 Ardupilot Kurulumu](https://ardupilot.org/dev/docs/ros2.html) ve [ROS2 SITL](https://ardupilot.org/dev/docs/ros2-sitl.html) bağlantılarındaki adımları sırasıyla uygulayın. *(İkinci bağlantıdaki adımda Ardupilot 4.5 sürümünü seçtiğinizden emin olun, kurulumlarda bulunan test kısımlarını atlayabilirsiniz.)*
4. ROS 2 çalışma alanınızı (workspace) `~/.bashrc` dosyanıza tanıtın:
   ```bash
   cd ~
   gedit ~/.bashrc
   ```
5. Açılan dosyanın en altına setup dosyanızı ekleyip kaydedin (Eğer çalışma alanınızın adı farklıysa `ros2_ws` kısmını kendi çalışma alanınızın adıyla güncelleyin):
   ```bash
   source ~/ros2_ws/install/setup.bash
   ```

> [!NOTE] 
> `colcon build` aşamasında paketlerin derlenememesi sorunu ile karşılaşıyorsanız dökümanın sonunda bulunan karşılaşılan hatalar (Troubleshooting) kısmından **bellek yetersizliği** kısmına bakarak swap alanı oluşturunuz.

### 2.3. Gazebo Harmonic Kurulumu
1. [Gazebo Harmonic Kurulumu](https://ardupilot.org/dev/docs/ros2-gazebo.html) bağlantısındaki adımları takip ederek ArduPilot SITL ile uyumlu olan Gazebo Harmonic sürümünü kurun.
2. Klasik Gazebo objelerini (modelleri) tutmak için home klasöründe `models` adlı bir klasör oluşturunuz. Bu klasör daha sonrasında Gazebo için kullanacağınız özel modelleri tutmak için gereklidir:
   ```bash
   mkdir -p ~/models
   ```
3. Kendi oluşturduğunuz Gazebo model dosyalarınızı tanıtabilmek için `~/.bashrc` dosyanıza aşağıdaki satırları ekleyin:
   ```bash
   export GZ_VERSION=harmonic
   export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:/home/$USER/models
   ```
   *(Not: `$USER` değişkeni sistemdeki kullanıcı adınızı otomatik olarak alır)*

### 2.4. MAVROS Kurulumu
1. `apt` paket yöneticisini kullanarak gerekli MAVROS ROS 2 paketlerinin kurulumunu yapın:

   ```
   sudo apt install -y python3-vcstool python3-rosinstall-generator python3-osrf-pycommon

   # 1. Create the workspace: unneeded if you already has workspace
   mkdir -p ~/ros2_ws/src
   cd ~/ros2_ws

   # 2. Install MAVLink
   #    we use the Kinetic reference for all ROS distros as it's not distro-specific and up to date
   rosinstall_generator --format repos mavlink | tee /tmp/mavlink.repos

   # 3. Install MAVROS: get source (upstream - released)
   rosinstall_generator --format repos --upstream mavros | tee -a /tmp/mavros.repos
   # For fetching all the dependencies into your ros2_ws, just add '--deps' to the above scripts
   # ex: rosinstall_generator --format repos --upstream mavros --deps | tee -a /tmp/mavros.repos

   # 4. Create workspace & deps
   vcs import src < /tmp/mavlink.repos
   vcs import src < /tmp/mavros.repos
   rosdep install --from-paths src --ignore-src -y

   # 5. Install GeographicLib datasets:
   ./src/mavros/mavros/scripts/install_geographiclib_datasets.sh

   # 6. Build source
   colcon build

   # 7. Make sure that you use setup.bash or setup.zsh from workspace.
   #    Else ros2 run can't find nodes from this workspace.
   source install/setup.bash

   ```

### 2.5. MissionPlanner Kurulumu (İsteğe Bağlı Olarak)
1. MissionPlanner, Ubuntu'da native olarak desteklenmediği için `mono` kullanılarak çalıştırılmalıdır. [Mission Planner Ubuntu Kurulum Rehberi](https://ardupilot.org/planner/docs/mission-planner-installation.html) bağlantısındaki adımları takip ederek kurulumu tamamlayın.

---

## 3. Doğrulama (Verification)
Kurulumun başarıyla tamamlandığını test etmek için:

1. Aşağıdaki komut satırını çalıştırarak Ardupilot SITL + Gazebo ortamını başlatmayı deneyin:
   ```bash
   ros2 launch ardupilot_gz_bringup iris_runway.launch.py
   ```
2. Yeni bir terminal açıp aşağıdaki komutu çalıştırarak MAVROS'u bağlayın:
   ```bash
   ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14551@14555
   ```
3. MAVROS çalıştıktan sonra doğrulamayı şu komutla yapabilirsiniz (Yeni bir terminalde):
   ```bash
   ros2 topic echo /mavros/state
   ```
   Çıktı olarak `connected: true` ibaresini gördüğünüzden emin olun. Bu ibare sistemlerin başarılı bir şekilde haberleştiğini gösterir.

---

## 4. Karşılaşılabilecek Hatalar (Troubleshooting)
- **Hata:** `colcon build` aşamasında kasma veya işlemin durması.
  **Çözüm:** 16 GB bellek yetersiz kalabilir. Sorunu çözmek için [bu bağlantıyı](https://askubuntu.com/questions/178712/how-to-increase-swap-space) takip ederek 8GB civarında bir swap bellek alanı oluşturun.
  
- **Hata:** MAVROS komutunu çalıştırırken bağlantı kurulamaması veya timeout alınması.
  **Çözüm:** SITL farklı bir porta çıkış veriyor olabilir (Genellikle `tcp:5760` portu). MAVROS'u aşağıdaki gibi çalıştırmayı deneyin:
  ```bash
  ros2 run mavros mavros_node --ros-args --param fcu_url:=tcp://127.0.0.1:5760
  ```

- **Hata:** `ros2 command not found` veya çalışma alanınızdaki paketlerin bulunamaması durumu.
  **Çözüm:** Path değişkenlerini ve setup dosyalarınızı source etmemiş olabilirsiniz. `source ~/.bashrc` komutunu deneyin ya da mevcut terminali kapatıp yeni bir terminal açarak işlemleri tekrarlayın.
