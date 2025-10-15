# Moria Project 🤖  
*A ROS2-based multi-package framework for autonomous mapping, navigation, and simulation.*

---

## 📚 Table of Contents

### 🇬🇧 English
1. [Overview](#1-overview)
2. [Package Summary](#2-package-summary)
3. [Installation](#3-installation)
4. [Running the Project](#4-running-the-project)
5. [Core Algorithms](#5-core-algorithms)
6. [Known Issues & Future Plans](#6-known-issues--future-plans)

### 🇹🇷 Türkçe
1. [Genel Bakış](#1-genel-bakış)
2. [Paket Özeti](#2-paket-özeti)
3. [Kurulum](#3-kurulum)
4. [Çalıştırma](#4-çalıştırma)
5. [Temel Algoritmalar](#5-temel-algoritmalar)
6. [Bilinen Sorunlar ve Gelecek Planları](#6-bilinen-sorunlar-ve-gelecek-planları)

---

## 🇬🇧 English Version

### 1. Overview

The **Moria Robot Project** is a comprehensive ROS2 workspace that integrates simulation, mapping, and autonomous navigation capabilities for the **Moria mobile robot**.  
It provides a full framework for developing, testing, and deploying robotic algorithms in both 2D and 3D environments using Gazebo and RViz.

Moria is designed for **research-oriented robotics**, enabling SLAM, exploration, and environmental perception through LiDAR and camera data fusion.

---

### 2. Package Summary

| Package | Description |
|----------|--------------|
| **moria_bringup** | Handles the initialization and coordinate transforms (TF) of the robot. Used for launching Moria directly in RViz. |
| **moria_cartographer** | Contains algorithms for 2D/3D mapping (SLAM, VSLAM), wall-following, and frontier-based exploration. |
| **moria_description** | Defines the robot’s URDF/Xacro models and visualization assets. |
| **moria_gazebo** | Provides Gazebo integration: sensor models, control plugins, and predefined worlds. |

---

### 3. Installation

#### 3.1 Prerequisites

- **ROS2 Humble** (recommended)
- **Gazebo**
- **Python3**, **rclpy**, **cv2**, **NumPy**, **Open3D**, **PIL**, **yaml**, **tf2_ros**, **nav2**, **slam_toolbox**

#### 3.2 Workspace Setup

1.  **ROS2 Installation:** Ensure you have ROS2 (preferably Humble) installed on your system. Follow the official ROS2 installation instructions: [https://docs.ros.org/en/humble/Installation.html](https://docs.ros.org/en/humble/Installation.html)
2.  **Colcon Build Tool:** Install Colcon, the command line tool for building ROS2 packages: `sudo apt install python3-colcon-common-extensions`
3.  **Dependencies:** Install any missing dependencies using `rosdep`. Navigate to the root of your workspace and run: `rosdep install --from-paths src --ignore-src -r -y`

4. **Installation**
```bash
mkdir -p moria_ws/src
cd moria_ws/src
git clone https://github.com/kemaltml/moria_ws.git
colcon build
source install/setup.bash
````

---

### 4. Running the Project

#### 4.1 Launch RViz

```bash
ros2 launch moria_bringup rviz2.launch.py
```

#### 4.2 Launch Gazebo Simulation

```bash
ros2 launch moria_gazebo empty_world.launch.py
```

**Available Worlds**

* `btu.launch.py` → Scaled-down 1:10 map
* `empty_world.launch.py` → Minimal empty world

#### 4.3 Mapping Workflow

1. Launch the robot in Gazebo
2. Run SLAM or VSLAM:

   ```bash
   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True
   # or
   ros2 launch moria_cartographer moria_vslam.launch.py
   ```
3. Start wall tracking:

   ```bash
   ros2 run moria_cartographer wall_track_fz.py
   ```
4. Start frontier-based exploration after wall track algorith done:

   ```bash
   ros2 run moria_cartographer frontier_exploration.py
   ```
5. Save the final map:

   ```bash
   ros2 run nav2_map_server map_saver_cli -f my_map
   ```

---

### 5. Core Algorithms

#### 5.1 Frontier Exploration

Frontier exploration identifies unexplored areas in a map and navigates to them autonomously.
The algorithm uses adjacency analysis and the **Nav2 Hybrid A*** planner for efficient pathfinding to the next best frontier.

#### 5.2 Trim Algorithm

Removes LiDAR reflections from glass or mirrors that could distort mapping accuracy.

* Converts RGB images to grayscale
* Uses **Canny** and **Laplace** transforms to detect low-contrast regions
* Filters LiDAR scan data and republishes under `/filtered_scan`

#### 5.3 Wall Tracking

A simple yet robust PD controller using LiDAR data to maintain a 1.41 m distance from nearby walls.

* Detects wall proximity
* Computes angular velocity based on distance error
* Switches sides dynamically when no wall is detected

---

### 6. Known Issues & Future Plans

**Current Limitations**

* Two small blind spots during 3D mapping due to camera field of view
* Reduced accuracy in glass-heavy environments without Trim

**Planned Improvements**

* Pick & Place manipulation
* Gesture recognition via **Intel RealSense D435**
* Dynamic obstacle avoidance with **DWA**
* Fully vision-based mapping (no LiDAR)

### 📬 Contact

Kemal Temel - kemaltml@outlook.com  
Onur Sevdi - onursevdi@gmail.com

### 📝 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

---

## 🇹🇷 Türkçe Versiyon

### 1. Genel Bakış

**Moria Robot Projesi**, **Moria mobil robotu** için geliştirilmiş, ROS2 tabanlı kapsamlı bir simülasyon, haritalama ve otonom gezinme platformudur.
Gazebo ve RViz üzerinde 2B ve 3B ortam simülasyonlarıyla robot algoritmalarının geliştirilmesi, test edilmesi ve uygulanmasını sağlar.

Moria, **araştırma odaklı** bir robot platformu olarak LİDAR ve kamera verilerini birleştirerek SLAM, keşif ve çevre algılama işlemlerini destekler.

---

### 2. Paket Özeti

| Paket                  | Açıklama                                                                                    |
| ---------------------- | ------------------------------------------------------------------------------------------- |
| **moria_bringup**      | Robotun başlatılmasını ve koordinat dönüşümlerinin (TF) yayınlanmasını sağlar.              |
| **moria_cartographer** | 2B/3B haritalama, SLAM, VSLAM, duvar takibi ve frontier exploration algoritmalarını içerir. |
| **moria_description**  | Robotun URDF/Xacro tanımlarını ve görselleştirme dosyalarını içerir.                        |
| **moria_gazebo**       | Gazebo ortamında kullanılan dünya, sensör, kontrol ve eklenti dosyalarını içerir.           |

---

### 3. Kurulum

#### 3.1 Gerekli Bağımlılıklar

* **ROS2 Humble**
* **Gazebo**
* **Python3**, **rclpy**, **cv2**, **NumPy**, **Open3D**, **PIL**, **yaml**, **tf2_ros**, **nav2**, **slam_toolbox**

#### 3.2 Çalışma Alanı Kurulumu

1. **ROS2 Kurulumu:** Sisteminizde ROS2 (tercihen Humble) kurulu olduğundan emin olun. Resmi ROS2 kurulumu için: [https://docs.ros.org/en/humble/Installation.html](https://docs.ros.org/en/humble/Installation.html)
2. **Colcon Build Aracı:** ROS2 paketleri oluşturmak için kullanılan komut satırı aracı Colcon'u yükleyin: `sudo apt install python3-colcon-common-extensions`
3. **Bağımlılıklar:** `rosdep` kullanarak eksik olan bağımlılıkları yükleyin. Çalışma ana dizinine gidin ve `rosdep install --from-paths src --ignore-src -r -y` komutunu çalıştırın.
4. Kurulum
```bash
mkdir -p moria_ws/src
cd moria_ws/src
# Paketleri src klasörüne kopyalayın veya klonlayın
colcon build
source install/setup.bash
```

---

### 4. Çalıştırma

#### 4.1 RViz’i Başlatmak

```bash
ros2 launch moria_bringup rviz2.launch.py
```

#### 4.2 Gazebo Ortamını Açmak

```bash
ros2 launch moria_gazebo empty_world.launch.py
```

**Kullanılabilir Dünyalar**

* `btu.launch.py` → 1:10 ölçekli harita
* `empty_world.launch.py` → Boş simülasyon ortamı

#### 4.3 Haritalama Süreci

1. Robotu Gazebo ortamında başlatın
2. SLAM veya VSLAM algoritmasını çalıştırın:

   ```bash
   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True
   # veya
   ros2 launch moria_cartographer moria_vslam.launch.py
   ```
3. Duvar takibi algoritmasını başlatın:

   ```bash
   ros2 run moria_cartographer wall_track.py
   ```
4. Frontier exploration algoritmasını Duvar Takibi algoritması bittikten sonra başlatın:

   ```bash
   ros2 run moria_cartographer frontier_exploration.py
   ```
5. Haritayı kaydedin:

   ```bash
   ros2 run nav2_map_server map_saver_cli -f my_map
   ```

---

### 5. Temel Algoritmalar

#### 5.1 Frontier Exploration

Bu algoritma, harita üzerindeki keşfedilmemiş bölgeleri tespit eder ve robotu bu bölgelere otomatik olarak yönlendirir.
**Nav2 Hybrid A*** planlayıcısını kullanarak en verimli rotayı hesaplar.

#### 5.2 Trim Algoritması

Cam ve ayna gibi yüzeylerden kaynaklanan LİDAR yansımalarını filtreler.

* Görüntüyü gri tonlamaya dönüştürür
* **Canny** ve **Laplace** filtreleriyle düşük kontrastlı bölgeleri tespit eder
* LİDAR verilerini filtreleyerek `/filtered_scan` ROS konusu üzerinden yayınlar

#### 5.3 Duvar Takibi

Robotun duvarlardan 1.41 m uzaklıkta kalmasını sağlayan basit bir PD kontrol algoritmasıdır.

* Duvar tespiti
* Hata bazlı açısal hız kontrolü
* Engel kaybolduğunda yön değiştirme

---

### 6. Bilinen Sorunlar ve Gelecek Planları

**Mevcut Kısıtlamalar**

* Kamera görüş açısı nedeniyle 3B haritalamada iki kör nokta bulunmaktadır
* Trim kullanılmadığında cam yüzeylerde doğruluk düşmektedir

**Planlanan Geliştirmeler**

* Pick & Place uygulaması
* Intel RealSense D435 ile jest tanıma
* **Dynamic Window Approach (DWA)** ile dinamik engellerden kaçınma
* Yalnızca kamera tabanlı haritalama (LİDAR’sız sistem)

### 📬 İletişim

Kemal Temel - kemaltml@outlook.com  
Onur Sevdi - onursevdi@gmail.com

### 📝 Lisans

Bu proje MIT Lisansı altında lisanslanmıştır - ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.


