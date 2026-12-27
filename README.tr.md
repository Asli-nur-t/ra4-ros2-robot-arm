# RA4 — Robot Kol ve Mobil Haritalama (ROS 2 Lyrical + Gazebo Jetty)

[English](README.md) · **Türkçe**

Kendi tasarımım olan 4 serbestlik dereceli robot kol (**RA4**) ve diferansiyel sürüşlü mobil
robot (**RA4 Rover**) üzerinde ROS 2 ve Gazebo ile uçtan uca geliştirilmiş bir robotik projesi.
Model, kontrol, algılama, karar verme ve haritalama aynı depoda; hesap ağırlıklı kısımlar
(kinematik, filtre, haritalama) ROS'tan bağımsız Python çekirdeklerinde yazılıp birim testleriyle
sınanır. Proje üç aşamada geliştirildi:

| Aşama | İçerik | Paketler |
|---|---|---|
| **1 — Robot kol ve simülasyon** | URDF/Xacro modeli, ros2_control ile eklem kontrolü, düz kinematik ve Gazebo'ya karşı hata analizi, bilek IMU'su ve kamerası, hareket dizisi | `ra4_description`, `ra4_bringup`, `ra4_control` |
| **2 — Sıcaklık algılama ve refleks** | Sanal sıcaklık sensörü (mesafeye bağlı, Gauss gürültülü), Kalman + histerezis ile karar, 12 durumlu durum makinesi, iki çeneli kıskaç, beş kademeli insan benzeri refleks | `ra4_thermal` |
| **3 — 2D doluluk ızgarası haritalama** | RA4 Rover, odalı daire dünyası, kendi log-odds haritalama düğümümüz (hazır SLAM paketi yok), gerçek haritayla karşılaştırma, parametre çalışması | `ra4_mapping` |

| | |
|---|---|
| **Geometrik sınıf** | R ⊢ R ∥ R ∥ R (eklemli kol + bilek) |
| **Aktif eklem** | 4 döner eklem (taban, omuz, dirsek, bilek) |
| **Sensörler** | Bilekte IMU (100 Hz) ve kamera (320×240, 10 Hz); eklem durumları; uç efektör konumu |
| **Ortam** | Ubuntu 26.04 arm64 (VMware Fusion, Apple M4), ROS 2 Lyrical, Gazebo Jetty (gz-sim 10) |

**İçindekiler**

- Aşama 1: [1. Robot kol: tasarım ve kinematik](#1-aşama-1--robot-kol-tasarım-ve-kinematik) · [2. Paketler](#2-paketler) · [3. Kurulum](#3-kurulum) · [4. Çalıştırma](#4-çalıştırma) · [5. Tasarım kararları](#5-tasarım-kararları) · [6. Sorun giderme](#6-sorun-giderme)
- [7. Aşama 2 — Sıcaklık algılama ve refleks](#7-aşama-2--sıcaklık-algılama-ve-refleks)
- [8. Aşama 3 — 2D doluluk ızgarası haritalama](#8-aşama-3--2d-doluluk-ızgarası-haritalama)
- [9. Hesaplar: kodda adım adım](#9-hesaplar-kodda-adım-adım) (kutupsal → kartezyen, Bresenham, log-odds, düz kinematik, Kalman) ve [hesapların kodda yeri](#hesapların-kodda-yeri)

## 1. Aşama 1 — Robot kol: tasarım ve kinematik

### Linkler ve eklemler

Tüm ölçüler tek bir dosyadan okunur: [`ra4_description/config/geometry.yaml`](src/ra4_description/config/geometry.yaml).
URDF modeli ve Python kinematik kodu aynı dosyayı kullandığı için ikisi her zaman tutarlıdır.

| Frame | Link | Eklem (parent → child) | Eklem ekseni | Öteleme (parent frame'inde) | Limit [rad] |
|---|---|---|---|---|---|
| 0 | `base_link` | `world_joint` (sabit) | — | (0, 0, 0) | — |
| 1 | `turret_link` | `joint1` taban dönüşü | z | (0, 0, h0 = 0.08) | ±3.05 |
| 2 | `upper_arm_link` | `joint2` omuz | y | (0, 0, h1 = 0.17) | ±1.70 |
| 3 | `forearm_link` | `joint3` dirsek | y | (0, 0, l2 = 0.32) | ±2.30 |
| 4 | `wrist_link` | `joint4` bilek | y | (0, 0, l3 = 0.26) | ±2.00 |
| 5 | `tool0` | `tool_joint` (sabit) | — | (0, 0, l4 = 0.11) | — |

- `joint1` ekseni (z) ile `joint2` ekseni (y) omuz noktasında 90° kesişir → **⊢**
- `joint2`, `joint3`, `joint4` eksenleri paraleldir → **∥ ∥**
- q = 0 iken kol dik yukarı bakar; uç efektör (0, 0, 0.94) m'dedir. Erişim yarıçapı 0.69 m.
- Kamera `wrist_link` üzerinde, uç efektör yönüne (+z) bakar (`camera_link`).
![RA4 Gazebo'da hareket dizisi](ra4_demo.gif)
### Düz kinematik

Her frame bir öncekine göre z boyunca ötelenir, ardından kendi eklem ekseni etrafında döner:

```
0T1 = Trans(0,0,h0) · Rot_z(q1)
1T2 = Trans(0,0,h1) · Rot_y(q2)
2T3 = Trans(0,0,l2) · Rot_y(q3)
3T4 = Trans(0,0,l3) · Rot_y(q4)
4T5 = Trans(0,0,l4)

0T5 = 0T1 · 1T2 · 2T3 · 3T4 · 4T5
```

Kapalı form (φ2 = q2, φ3 = q2+q3, φ4 = q2+q3+q4):

```
r = l2·sin φ2 + l3·sin φ3 + l4·sin φ4
x = cos q1 · r
y = sin q1 · r
z = h0 + h1 + l2·cos φ2 + l3·cos φ3 + l4·cos φ4
```

Matris çarpımı URDF zincirinden bağımsız bir kütüphaneyle (yourdfpy) 2000 rastgele konfigürasyonda
karşılaştırıldı; en büyük fark 3·10⁻¹⁶ (kayan nokta hassasiyeti).

Herhangi bir konfigürasyonun ara matrislerini yazdırmak için:

```bash
ros2 run ra4_control fk_calc 0.5 0.4 0.6 0.3
```

## 2. Paketler

| Paket | Tür | İçerik |
|---|---|---|
| `ra4_description` | ament_cmake | Xacro modeli, `geometry.yaml`, RViz yapılandırması, `display.launch.py` |
| `ra4_bringup` | ament_cmake | Gazebo dünyası, `sim.launch.py`, ros_gz köprüsü ve ros2_control kontrolcü ayarları |
| `ra4_control` | ament_python | Kinematik kütüphanesi ve node'lar (aşağıda), birim testleri |
| `ra4_thermal` | ament_python | Aşama 2: sanal sıcaklık sensörü, kıskaçla sıcaklığa göre ayıklama, panel, değerlendirici |
| `ra4_mapping` | ament_python | Aşama 3: RA4 Rover, daire dünyası, log-odds haritalama düğümü, harita kaydı/karşılaştırma |

`ra4_control` node'ları:

| Komut | Görev |
|---|---|
| `ee_pose_publisher` | Uç efektörün tabana göre konumunu yayınlar: `/ra4/ee_pose` (Gazebo fizik motorundan), `/ra4/ee_pose_fk` (ölçülen açılardan FK) |
| `fk_eval` | 10 konfigürasyonda FK ile Gazebo konumunu karşılaştırır; Öklid hatası, ortalama ve std, CSV çıktısı |
| `sequence` | Başlangıç → A → B → C → başlangıç hareket dizisi (FollowJointTrajectory action) |
| `visualizer` | Eklem açıları, IMU açısal hızı, uç efektör konumu grafikleri ve kamera görüntüsü |
| `fk_calc` | Komut satırından FK hesaplayıcı (ara matrisleri de yazdırır) |

### Topic ve action'lar

| İsim | Tip | Açıklama |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | Eklem açıları [rad] ve hızları |
| `/ra4/ee_pose` | `geometry_msgs/PoseStamped` | Uç efektör, `base_link`'e göre (Gazebo) |
| `/ra4/imu` | `sensor_msgs/Imu` | Bilek IMU |
| `/ra4/camera/image` | `sensor_msgs/Image` | Bilek kamerası, rgb8 320×240 |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Eklem hedefi (topic), radyan |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Eklem hedefi (action), radyan |

## 3. Kurulum

```bash
mkdir -p ~/ra4_ws && cd ~/ra4_ws
# depoyu klonla ya da arşivi aç (src/ klasörü bu dizinde olmalı)
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Gazebo, bu sanal makinede GPU sürücüsü Ogre2 shader'larını derleyemediği için yazılımsal
render ile çalıştırılır (`~/.bashrc` içinde `export LIBGL_ALWAYS_SOFTWARE=1`).

## 4. Çalıştırma

```bash
# Modeli RViz'de incele (kaydırıcılarla eklemleri oynat)
ros2 launch ra4_description display.launch.py

# Simülasyon (Gazebo + kontrolcüler + köprü + uç efektör yayını)
ros2 launch ra4_bringup sim.launch.py            # RViz için: rviz:=true
```

Simülasyon açıkken, ayrı terminallerde:

```bash
# Kontrolcüler aktif mi?
ros2 control list_controllers

# Eklemleri topic ile hareket ettir (radyan)
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.5, 0.6, 0.8, 0.4], time_from_start: {sec: 3}}]}"

# ... ya da action ile
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 3}}]}}"

# Sensörleri oku
ros2 topic echo /ra4/ee_pose --once
ros2 topic hz /ra4/imu
ros2 topic hz /ra4/camera/image

# Hata analizi (sonuçlar ~/ra4_results/ altına CSV olarak yazılır)
ros2 run ra4_control fk_eval

# Hareket dizisi + görselleştirme (iki ayrı terminal)
ros2 run ra4_control visualizer
ros2 run ra4_control sequence
```

Birim testleri: `colcon test --packages-select ra4_control && colcon test-result --verbose`

## 5. Tasarım kararları

- **Uç efektörün "ölçülen" konumu Gazebo fizik motorundan alınır** (`PosePublisher` sistemi →
  `/ra4/gz_link_poses` → `ee_pose_publisher`). TF ağacı da aynı URDF'ten aynı formülle
  hesaplandığı için ona göre hata her zaman ~0 çıkardı. Fizik motorundan okunan konum kontrolcünün
  takip hatasını da içerir. `fk_eval` iki hatayı ayrı raporlar:
  - komut edilen açılarla FK – Gazebo (ana metrik)
  - `/joint_states`'ten ölçülen açılarla FK – Gazebo (denklemin doğruluğu, ~0 beklenir)
- **Kamera çözünürlüğü 320×240, 10 Hz.** Sanal makinede kamera görüntüsü işlemcide çiziliyor
  (yazılımsal render). TurtleBot3 Waffle Pi testinde kamera ve lidar açıkken simülasyon hızı
  gerçek zamanın ~%79'undan ~%33'üne düştü; düşük çözünürlük bu yükü azaltır.
- Kamera için referans nesneleri kolun erişemeyeceği mesafeye (0.8 m) konmuştur; çarpışma olmaz.
- Gölgeler, yazılımsal render yükünü azaltmak için kapalıdır.

## 6. Sorun giderme

- **"Another world of the same name is running"**: önceki Gazebo süreci kapanmamış.
  `pkill -9 -f gz-sim-main; pgrep -af gz` (çıktı boş olmalı), sonra tekrar başlat.
- Ağdaki başka bilgisayarların ROS topic'lerini görmemesi için:
  `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
- **`[gazebo-1] Killed`** (dünya yüklenmeden): işletim sistemi belleği yetmediği için Gazebo'yu
  kapatmıştır. `sudo dmesg | grep -i "killed process"` ile doğrulanır. Sanal makinedeki tarayıcı
  gibi büyük programları kapatıp yeniden başlatın.
- **`Command of at least one joint is out of limits`** satırları zararsızdır: ros2_control,
  eklemin hız sınırından hızlı istenen bir hareketi sınıra indirir ve bunu ERROR olarak yazar
  (çene için 4 rad/s, yani 10 ms'de en fazla 0.04 rad). Eklem yine hedefe gider.
- **Kol Gazebo'da kayboldu**: fizik çözücüsü kararsızlaşıp eklem açıları NaN olmuştur. Düğümler
  bu durumda `Eklem acilari gecersiz (NaN/inf)` hatası yazar ve bu değerleri kullanmaz.
  Simülasyonu kapatıp (`gzkill`) yeniden başlatın.

## 7. Aşama 2 — Sıcaklık algılama ve refleks

Kolun ucuna iki çeneli bir **kıskaç** ve avuç içine bir **sıcaklık sensörü** eklendi. Robotun
önünde sıcaklıkları farklı nesneler, arkasında üç bırakma plakası (SOĞUK mavi, ILIK yeşil,
SICAK turuncu) var. Robot her nesneye yaklaşır, sıcaklığını hisseder ve kademesine göre davranır.

![RA4 nesneleri sıcaklığa göre ayırıyor (5 kat hızlı)](docs/media/thermal_demo.gif)

*Gazebo'da bir çalıştırma, 5 kat hızlı: çok sıcak ve çok soğuk nesnelerde refleks, diğerleri plakalarına taşınıyor.*

Kademelere göre davranışlar:

| Hissedilen | Kademe | Kol | Kıskaç |
|---|---|---|---|
| ≤ 5 °C | ÇOK SOĞUK | Tutmaz; yavaşça geri çekilir, bilek 3 kez titrer (`COLD_REFLEX`) | Çekilirken yumruk olur, titreme boyunca takırdar, sonra açılır |
| 5–18 °C | SOĞUK | Tutar, **yavaş** taşır (×0.7), **SOĞUK** plakasına bırakır | Derinden kavrar (avuç nesnenin 5 mm üstünde), 1.2 s'de sıkıca kapanır, yavaşça bırakır |
| 18–38 °C | ILIK | Tutar, normal hızda **ILIK** plakasına bırakır | Nesnenin %65 yüksekliğinden normal kavrar (0.5 s) |
| 38–50 °C | SICAK | Tutar, **hızlı** taşır (×1.4), **SICAK** plakasına bırakır | Yalnızca tırnak uçlarıyla üst kenardan, anında kavrar; bırakınca ardına kadar açılıp silkelenir |
| ≥ 50 °C | ÇOK SICAK | Tutmaz; eklemlerin izin verdiği en kısa sürede (≈1 s) yukarı-geri çekilir (`HOT_REFLEX`) | Anında ardına kadar açılır (irkilme), sonra iki kez silkelenir |
| geçersiz | — | Ölçüm yüksekliğinde geçerli ölçüm yoksa "ölçüm yok" ile atlar | Açık kalır |

Bütün kol yörüngeleri gönderilmeden önce eklem hız sınırlarına göre yeniden zamanlanır: ara
noktalarda hız sıfır verildiği için kontrolcü kübik spline kullanır ve en yüksek hız ortalamanın
1.5 katıdır; her parça, bu tepe hız sınırın %86'sını aşmayacak kadar uzatılır. Refleks gibi hızlı
hareketler böylece eklemlerin izin verdiği en kısa sürede yapılır ve gz_ros2_control'ün hız
sınırlayıcısı devreye girmez.

Kıskaç davranışı insan eline benzetildi: soğuk bir içecek derinden ve sıkıca kavranıp yavaş
taşınır; sıcak bir fincan, avucu (ve sensörü) korumak için yalnızca parmak uçlarıyla üst
kenarından tutulur, temas süresini kısaltmak için hızlı taşınır ve bırakılınca el silkelenir.
Değerler `thermal_core.GRIP_STYLES` içindedir. Çene hareketleri kol hareketiyle eş zamanlı bir
çene dizisi (`'jaw'` adımı) ya da yavaş kapanma rampası (`'grip', açı, süre`) olarak oynatılır;
çene açısı 0 = normal açık, 0.8 rad = yumruk, −0.45 rad = ardına kadar açık.

![Kıskacın kademeye göre hareketleri](docs/media/gripper_modes.png)

Aşırı kademelerde refleks iniş sırasında, eşik onaylandığı anda tetiklenir: daha sıcak bir
nesneden robot daha uzaktayken elini çeker. Gazebo'daki nesnelerin hepsi aynı gri renktedir;
robot sıcaklığı yalnızca sensörden öğrenir. Eşikler parametre olarak değiştirilebilir.

### Aşama 1'e göre değişiklikler

- `ra4.urdf.xacro`: `tool0`'a sabit **kıskaç** ve avuç yüzünde `thermo_sensor_link` eklendi.
  Kıskaç: avuç + kenarlarındaki iki mafsal + mafsallara **döner eklemle** (`finger_left_joint`,
  `finger_right_joint`; −0.45 rad ardına kadar açık, 0 normal açık, 0.8 rad yumruk) bağlı iki çene. Her çene mafsal → dirsek
  → uç → içe kıvrık tırnak ve ucunda lastik pedden oluşur; kapanınca tırnaklar nesneyi iki
  yandan kavrar. Ölçüler `geometry.yaml → gripper` bölümünde; aynı sayılar `thermal_core.Gripper`
  içinde kapanma açısını hesaplar (nesne yarıçapına göre ikiye bölme ile: 25 mm yarıçap → 27°).
- `controllers.yaml` + `sim.launch.py`: çeneler için `gripper_controller`
  (`forward_command_controller/ForwardCommandController`, `interface_name: position`; komut `/gripper_controller/commands`,
  radyan).
- `kinematics.py`: kapalı form **ters kinematik** (`inverse_kinematics`, araç ekseninde ofsetli
  hedef için `tool_offset`) ve `tool_point`; birim testleri.
- Yeni paket `ra4_thermal`: sanal sensör, karar mekanizması, nesne taşıyıcı, sıcaklık paneli,
  değerlendirici, senaryo üretici.
- Aşama 1'in son hali `v1.0` sürüm etiketiyle işaretlidir.

### Sanal sensör modeli (`virtual_thermo_sensor`)

Sensör avuç yüzündedir (çenelerin arasında). Konumu `/joint_states` + düz kinematikle bulunur.
Algılama alanındaki **en yakın** nesnenin sıcaklığı mesafeyle üstel sönümlenerek hissedilir:

```
d         = sensörün nesne yüzeyine en kısa mesafesi (silindir)
w(d)      = exp(-d / λ)                     λ = 0.06 m
T_gerçek  = T_ortam + (T_nesne − T_ortam) · w(d)
T_ölçülen = T_gerçek + n,   n ~ N(0, σ²)    σ = 1.0 °C   (Gauss gürültüsü)
```

- **Algılama mesafesi:** 0.12 m. Bu mesafede nesne yoksa ölçüm **geçersizdir**:
  `temperature = NaN` yayınlanır ve `/ra4/ee_temperature/valid` = `false` olur.
- Gürültü her ölçüme bağımsız eklenir (beyaz Gauss gürültüsü), ortalaması sıfırdır.
- Yayın: `/ra4/ee_temperature` (`sensor_msgs/Temperature`, °C, 20 Hz, frame `thermo_sensor_link`).
- Taşınan nesnelerin yeni konumları sensöre bildirilir; tutulan nesne avuca değdiği için
  taşıma sırasında sensör onun sıcaklığını okur (panelde **TEMAS**).

### Karar mekanizması (`thermal_reflex`)

```mermaid
stateDiagram-v2
    [*] --> WAIT_SYSTEM
    WAIT_SYSTEM --> HOME: kontrolcüler hazır
    HOME --> SELECT
    SELECT --> APPROACH: sıradaki nesne
    SELECT --> DONE: nesne kalmadı
    APPROACH --> PROBE: çeneler açık, nesnenin üstünde
    PROBE --> HOT_REFLEX: ÇOK SICAK (onaylı, iniş sırasında)
    PROBE --> COLD_REFLEX: ÇOK SOĞUK (onaylı, iniş sırasında)
    PROBE --> GRASP: SOĞUK / ILIK / SICAK (ölçüm yüksekliğinde 20 ölçüm)
    PROBE --> NO_READING: 3 s geçerli ölçüm yok
    GRASP --> TRANSPORT: çeneler kapandı, nesne kaldırıldı
    TRANSPORT --> PLACE: kendi plakasının üstünde
    PLACE --> SELECT: bırakıldı
    HOT_REFLEX --> SELECT
    COLD_REFLEX --> SELECT
    NO_READING --> SELECT
    DONE --> [*]
```

**Gürültüye dayanıklılık** üç katmanlıdır:

1. **1-B Kalman filtresi** (tahmin + güncelleme): sıcaklık rastgele yürüyüş modeliyle izlenir
   (`Q = 0.5`, `R = σ² = 1.0`). Tek ölçümlük sıçramalar bastırılır, sensör yaklaştıkça değişen
   sıcaklık da gecikmeden izlenir.
2. **Histerezis:** her kademe sınırında ±1.5 °C. Örneğin SICAK'tan ÇOK SICAK'a 51.5 °C'de geçilir,
   48.5 °C'nin altına inmeden geri dönülmez; sınır çevresinde gidip gelme olmaz.
3. **Onay sayacı:** kademe değişikliği için yeni kademenin art arda 4 ölçümde (0.2 s) görülmesi
   gerekir. Tutulabilir kademelerde karar için ölçüm yüksekliğinde 20 ölçüm (1 s) beklenir.

Senaryo üretecindeki nesne sıcaklıkları, ölçüm yüksekliğinde hissedilen değer kademe
sınırlarından en az ~3.5 °C uzak kalacak şekilde seçildi. Çevrimdışı testte
(`test/test_thermal_core.py`) her kademeden 300 rastgele nesnenin hepsi doğru sınıflandı;
gürültü iki katına (σ = 2 °C) çıkarıldığında doğruluk %97'nin üstünde kaldı.

Robot nesnelerin **konumlarını** senaryo dosyasından okur (görev tanımı); sıcaklık ve kademe
alanlarını okumaz.

### Tutma ve taşıma (`object_carrier`)

Çeneler gerçek eklemlerdir ve tırnaklar nesneye değecek kadar kapanır. Nesne ise sürtünmeyle değil,
çeneler kapandığı anda kıskaca "bağlanarak" taşınır: `object_carrier`, tutma noktasının
konumunu düz kinematikle hesaplayıp nesneyi Gazebo'da `/world/ra4_world/set_pose` servisiyle
(ros_gz_bridge üzerinden) 10 Hz'de oraya taşır; bırakınca nesne plakada kalır. Sebep: Gazebo'da
çene–nesne teması nesneyi kaydırıp fırlatabiliyor; canlı demoda güvenilir olması için bu yol
seçildi. Çene ve avuçta çarpışma geometrisi yoktur. Görev nesnelerinde de yoktur (bırakma
plakalarında olduğu gibi): nesneler statik ve taşıma kinematik olduğu için çarpışma bir işe
yaramaz; kol statik bir nesneye değdiğinde ise fizik çözücüsü kararsızlaşıp modeli yok
edebiliyordu. Aynı sebeple çene ekleminin sınırı komut aralığından 0.1 rad geniştir
(komutlar −0.45…0.8, sınır −0.55…0.9): çeneler hiçbir zaman sert durağa itilmez.

Bırakma plakalarında üç yuva **radyal** doğrultuda dizilidir (merkez, iç, dış; 6.5 cm arayla).
Kıskacın çeneleri teğet yönde açıldığı için açık çene yandaki nesnenin içinden geçmez.

### Sıcaklık kontrol paneli (`thermal_visualizer`)

![Sıcaklık kontrol paneli](docs/media/thermal_panel.png)

Simülasyonla eşzamanlı çalışan canlı pencere. Tüm göstergeler gelen ROS mesajlarıyla 10 Hz'de
güncellenir; zaman ekseni simülasyon saatidir, bu yüzden Gazebo duraklatılınca panel de durur.

- **Sensör:** büyük, kademe rengine boyanmış anlık sıcaklık; Kalman tahmini; nesneye mesafe
  (TEMAS / mm / menzil dışı); −20…100 °C renk ölçeği.
- **Simülasyon kontrolü:** Duraklat / Devam ve duraklatılmışken 0.1 s adım
  (`/world/ra4_world/control`, `ros_gz_interfaces/srv/ControlWorld` köprüsüyle); simülasyon saati
  ve gerçek zaman oranı.
- **Eklemler:** q1…q4 (derece), çene açıklığı (mm) ve kıskacın o anki hareketi (ör. "irkildi:
  ardına kadar açık", "tırnak ucuyla, hızlı").
- **Üstten canlı görünüm:** kolun izdüşümü, sensörün algılama alanı (12 cm), nesneler (karar
  rengine boyanır; tutulan nesne kıskaçla birlikte hareket eder) ve üç bırakma bölgesi.
- **Grafik:** son 40 s'nin sıcaklık–zaman grafiği (ham ölçüm + Kalman, kademe bantları).
- **Tablo:** her nesne için hissedilen sıcaklık, kademe, yapılan işlem ve süre; işlenen nesne
  vurgulanır.

### Ortam ve senaryolar

Varsayılan senaryoda 8 nesne vardır: 2 çok sıcak, 2 çok soğuk, 2 ılık (senaryo koşulu) + 1 soğuk,
1 sıcak. Konum ve sıcaklıklar her çalıştırmada değiştirilebilir:

- `config/scene_default.yaml`: sabit senaryo.
- `seed:=N`: N ile tekrarlanabilir rastgele yerleşim. Nesneler robotun önündeki yarım halkaya
  (0.34–0.50 m, ±95°), birbirine en az 0.17 m uzağa konur (biri ölçülürken komşusu menzile girmez).
- `scene_file:=...`: kendi senaryo dosyan (giriş değerleri doğrulanır).

### Çalıştırma

```bash
cd ~/ra4_ws && colcon build --symlink-install && source install/setup.bash

# Sabit senaryo (Gazebo + sıcaklık paneli)
ros2 launch ra4_thermal thermal_demo.launch.py

# Rastgele yerleşim, RViz de açık
ros2 launch ra4_thermal thermal_demo.launch.py seed:=3 rviz:=true

# İzleme (ayrı terminallerde)
ros2 topic echo /ra4/thermal/alert
ros2 topic echo /ra4/ee_temperature
ros2 topic echo /ra4/thermal/state
```

### Deney: 5 farklı yerleşim

```bash
ros2 run ra4_thermal thermal_experiments            # seed 1..5 (--seeds 1 2 3 ... ile değişir)
```

Her yerleşim ayrı bir `ros2 launch` olarak çalışır; bitince süreç grubu kapatılır ve geride Gazebo
sunucusu kalmadığından emin olunur (kalırsa sonraki çalıştırma eski dünyaya bağlanıp takılır).
Sonuçlar `~/ra4_results/thermal/deney_<tarih>/` altına yazılır ve sonda özet basılır; özet
sonradan `ros2 run ra4_thermal thermal_summary --dir <klasör>` ile yeniden alınabilir.

Tek bir çalıştırmanın değerlendirici çıktısı (seed 1, Gazebo):

```text
SONUC  senaryo=scene_seed1  dogru siniflandirma=8/8 (100.0%)  dogru davranis=8/8  gorev suresi=139.18 s
  OK  obj_8  gercek=cold      (   7.9 C) tahmin=cold      islem=cold      hissedilen=12.15
  OK  obj_5  gercek=very_hot  (  76.5 C) tahmin=very_hot  islem=rejected  hissedilen=53.69
  OK  obj_7  gercek=warm      (  34.4 C) tahmin=warm      islem=warm      hissedilen=31.26
  OK  obj_1  gercek=warm      (  31.3 C) tahmin=warm      islem=warm      hissedilen=28.94
  OK  obj_3  gercek=very_cold (  -9.8 C) tahmin=very_cold islem=rejected  hissedilen=2.51
  OK  obj_2  gercek=very_hot  (  92.4 C) tahmin=very_hot  islem=rejected  hissedilen=53.69
  OK  obj_4  gercek=hot       (  51.4 C) tahmin=hot       islem=hot       hissedilen=42.81
  OK  obj_6  gercek=very_cold ( -18.1 C) tahmin=very_cold islem=rejected  hissedilen=2.5
```

Çok sıcak ve çok soğuk nesnelerde "hissedilen" değer, refleksin tetiklendiği andaki (iniş
sırasındaki) filtrelenmiş değerdir; tutulabilir nesnelerde ölçüm yüksekliğindeki (2 cm) değerdir.

### Gürültüye dayanıklılık çalışması (ROS gerektirmez)

```bash
ros2 run ra4_thermal thermal_noise_study           # ham / Kalman / simetrik / varsayılan
```

Hissedilen sıcaklık kademe sınırlarının iki yanına konur; her karar katmanının yanlış karar,
yanlış refleks ve kaçırılan refleks sayıları basılır. Refleks kademesine giriş daha dar
histerezisle yapılır (`reflex_hysteresis: 0.5`): belirsizlikte tutmak yerine geri çekilir.

Her çalıştırma sonuç klasörüne nesne bazında bir CSV yazar ve `summary.csv`'ye
bir satır ekler: doğru sınıflandırma oranı, doğru davranış oranı (reddedildi / doğru plaka),
görev süresi. Süreler simülasyon saatiyle ölçülür.

Birim testleri: `colcon test --packages-select ra4_thermal ra4_control && colcon test-result --verbose`

## 8. Aşama 3 — 2D doluluk ızgarası haritalama

Diferansiyel sürüşlü **RA4 Rover**, gürültüsüz bir lazer tarayıcıyla odalı ve koridorlu bir
dairede elle sürülür. Haritayı **kendi yazdığımız** `occupancy_mapper` düğümü çıkarır
(slam_toolbox, Cartographer, gmapping vb. kullanılmaz) ve `/map` konusuna
`nav_msgs/OccupancyGrid` olarak yayınlar. Robotun pozu bilinir: Gazebo'nun gerçek konumu
(`OdometryPublisher`, `/ground_truth/odom`) kullanılır.

### Robot: RA4 Rover (`urdf/ra4_rover.urdf.xacro`)

| | |
|---|---|
| Gövde | 0.32 × 0.24 × 0.08 m, 3 kg |
| Sürüş | İki tahrikli teker (r = 0.05 m, aralık 0.30 m) + önde/arkada sürtünmesiz sarhoş teker; Gazebo `DiffDrive`, `/cmd_vel` |
| Lazer | `gpu_lidar`, 360°, 360 ışın (1°), 0.12–8 m, 10 Hz, yerden 0.16 m; **gürültü yok** |
| Poz | `OdometryPublisher`: modelin dünya pozu → `/ground_truth/odom` (dünya = `map` çerçevesi) |

Ölçüler `config/rover.yaml`'dadır; haritalama düğümü lazerin gövdeye göre konumunu aynı dosyadan
okur.

### Dünya: odalı daire (`worlds/`)

**Kaynak:** bu proje için kendi tasarımımız. 12 m × 8 m daire: ortada doğu–batı koridoru
(1.5 m), kuzeyde salon, yatak odası ve çalışma odası (yatak–çalışma arasında ara kapı, döngü),
güneyde mutfak ve yarım bölmeli büyük salon; 10 kutu mobilya ve 2 kolon. Duvar ve mobilyalar
statiktir.

Tek kaynak `apartment.layout.yaml`'dır. `ros2 run ra4_mapping make_world --out-dir
src/ra4_mapping` bu dosyadan hem Gazebo dünyasını (`ra4_apartment.sdf`) hem de **gerçek
haritayı** (`maps/ground_truth.pgm|yaml`, 0.05 m) üretir. Böylece karşılaştırdığımız gerçek harita
Gazebo'daki duvarlarla birebir aynı geometridir.

### Haritalama algoritması (`grid_mapping.py`)

Her hücre için doluluk olasılığının log-odds değeri tutulur:
$l = \log\frac{p}{1-p}$, başlangıçta $l = 0$ ($p = 0.5$, bilinmiyor). Her taramada:

1. Taramanın zaman damgasındaki robot pozu, iki komşu gerçek poz arasında doğrusal ara
   değerlenir (yaw için en kısa açı farkı). 0.1 s içinde poz yoksa tarama **atlanır**
   (yanlış pozla işaretlenen hücre haritayı bozar).
2. Lazerin harita pozu = robot pozu ∘ lazer ofseti.
3. Her ışın için lazerin hücresinden ışının bittiği hücreye **Bresenham** doğrusu çizilir:

| Hücre | Güncelleme | Anlamı |
|---|---|---|
| Işının geçtiği hücreler (son hücre hariç) | $l \leftarrow l - 0.25$ ($l_{free}$) | burada engel yok: **boş** kanıtı |
| Işının bittiği hücre | $l \leftarrow l + 0.85$ ($l_{occ}$) | engel yüzeyi: **dolu** kanıtı |
| Çarpmayan ışın (+∞ ya da menzil sınırında) | menzil sınırına kadar $l_{free}$, dolu hücre yok | açık alan |
| NaN ya da `range_min`'den kısa | yok sayılır | geçersiz ölçüm |
| Hiç ışın geçmemiş hücre | dokunulmaz | **bilinmiyor** (−1) |

4. $l$ değeri $[-4, 4]$ aralığında kırpılır ($p$ ≈ 0.02…0.98): tek bir hatalı ölçüm haritayı
   kalıcı bozmaz, değişen ortama uyum sağlanabilir.
5. Bir taramada bir hücre en fazla bir kez güncellenir; aynı taramada hem boş hem dolu görülen
   hücre dolu sayılır.

Yayında hücre değeri $p = 1 - 1/(1 + e^{l})$ ile 0–100 arası olasılıktır, hiç gözlenmemiş hücre
−1'dir. Kayıtta (trinary) $p \ge 0.65$ dolu, $p \le 0.25$ boş, arası bilinmiyor sayılır.

**Neden $|l_{free}| < l_{occ}$?** Engel yüzeyi çoğu zaman bir hücreyi ortadan böler. Yüzeye
yatık gelen ışınlar bu hücrenin boş yarısından geçip onu "boş" diye işaretler. Boş kanıtı dolu
kanıtı kadar güçlü olursa (ör. −0.40), duvar boyunca giden robotun gördüğü yüzey hücreleri
zamanla boşa döner ve duvar haritada incelir ya da kopar (aşağıdaki D takımı). −0.25 ile bir
hücre, görülmelerinin yaklaşık %23'ünde ışın ucu olmuşsa dolu kalır
($0.85 \cdot h - 0.25 \cdot (1-h) > 0 \Rightarrow h > 0.23$).

### Topic'ler

| İsim | Tip | Açıklama |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gürültüsüz lazer (Gazebo → ROS) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | Bilinen poz |
| `/cmd_vel` | `geometry_msgs/Twist` | Sürüş komutu (teleop → Gazebo) |
| `/map` | `nav_msgs/OccupancyGrid` | Harita, 1 Hz, latched (transient local) |
| `/mapping/stats` | `std_msgs/String` (JSON) | işlenen/atlanan tarama, bilinen alan, ms/tarama |
| `/odom` | `nav_msgs/Odometry` | Teker odometrisi (yalnızca bilgi) |

### Çalıştırma

Ek paketler (bir kez):

```bash
sudo apt install ros-lyrical-teleop-twist-keyboard ros-lyrical-nav2-map-server
```

```bash
# Terminal 1: simülasyon + haritalama + RViz; sürüş kaydı ~/ra4_results/mapping/surus_<tarih>
ros2 launch ra4_mapping mapping.launch.py record:=true
# (yavaşsa Gazebo penceresiz: ... gui:=false; RViz'de harita yine görünür)

# Terminal 2: klavyeyle sürüş (i ileri, j/l dön, k dur, , geri; q/z hız)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=false
```

Bütün odaları dolaşın; mobilyaların arkasını görmek için odaların içine girin. Sonra
(Terminal 1 açıkken):

```bash
# Haritayı kaydet (nav2 map_saver ya da kendi kaydedicimiz; ikisi de aynı biçim)
ros2 run nav2_map_server map_saver_cli -f ~/ra4_results/mapping/harita --ros-args -p save_map_timeout:=10.0
ros2 run ra4_mapping save_map -f ~/ra4_results/mapping/harita_ra4

# Gerçek haritayla karşılaştır: ölçütler + fark görüntüsü (harita_fark.png)
ros2 run ra4_mapping map_compare ~/ra4_results/mapping/harita.yaml
```

Terminal 1'i kapatınca kayıt biter. Kaydı launch dışında da alabilirsiniz:
`ros2 bag record -o ~/ra4_results/mapping/surus_1 --topics /scan /ground_truth/odom /odom /cmd_vel`.
Parametre karşılaştırması aynı sürüşle yapılır:

```bash
ros2 run ra4_mapping map_from_bag ~/ra4_results/mapping/surus_<tarih>
# -> ~/ra4_results/mapping/karsilastirma/: her takım için harita, fark görüntüsü ve
#    karsilastirma.csv
```

### Değerlendirme ölçütleri (`map_eval.py`)

Gerçek harita, karşılaştırılan haritanın ızgarasında (aynı çözünürlük ve orijin) düzen
dosyasından yeniden üretilir; böylece farklı çözünürlükler adil karşılaştırılır.

| Ölçüt | Tanım |
|---|---|
| kapsama | gerçekte boş alanın haritada bilinen kısmı |
| boş doğruluğu | haritada boş denen hücrelerin gerçekte de boş olanı |
| dolu kesinlik | haritada dolu denen hücrelerin, 1 hücre içinde gerçek engele denk geleni |
| dolu duyarlılık | gerçek engel yüzeyi hücrelerinin (boşluğa komşu), 1 hücre içinde haritada dolu olanı |
| F1 | kesinlik ve duyarlılığın harmonik ortalaması |
| ort./maks. hata | haritadaki dolu hücrenin en yakın gerçek yüzey hücresine uzaklığı (cm) |

Görülemeyen yüzeyler (dolabın duvara bakan yüzü, kanepenin arkası) duyarlılığı düşürür; bu
yüzden %100 beklenmez.

### Parametre karşılaştırması (`config/variants.yaml`)

| Takım | Değişen | Beklenen etki |
|---|---|---|
| A_varsayilan | — (0.05 m, $l_{occ}$ 0.85, $l_{free}$ −0.25, ±4, 8 m) | referans |
| B_kaba_cozunurluk | çözünürlük 0.10 m | 4 kat az hücre, daha hızlı; duvarlar kalınlaşır, hata büyür |
| C_kisa_menzil | menzil 3.5 m | ucuz lazer gibi; uzak duvarlar için daha çok sürüş gerekir |
| D_guclu_bos_kaniti | $l_{free}$ −0.40 | yatık ışınlar yüzey hücrelerini boşa çevirir: duyarlılık düşer |
| E_agresif_guncelleme | $l_{occ}$ 2.0, $l_{free}$ −1.0, ±2 | hızlı karar, tek ölçüme duyarlı |

Gazebo'suz doğrulama: birim testlerindeki sentetik sürüş (aynı düzen, gürültüsüz ışın izleme,
bütün odalar, 2534 tarama) A takımıyla kapsama %99.1, dolu kesinlik 1.00, duyarlılık 0.90,
F1 0.95, ortalama hata 0.5 cm verdi. B 0.94, C 0.95, D 0.89, E 0.85 F1 verdi.

**Gazebo sonuçları.** Sürüş 1 canlı haritalandı ve kaydedildi (`harita`, `harita_nav2`):

| Kapsama | Boş doğruluğu | Dolu kesinlik | Dolu duyarlılık | F1 | Hücre doğruluğu | Ort. / maks. hata |
|---|---|---|---|---|---|---|
| 0.998 | 0.983 | 1.000 | 0.934 | 0.966 | 0.977 | 1.78 / 25.5 cm |

| RViz'de canlı harita (Sürüş 1) | Gerçek haritayla fark (A takımı) |
|---|---|
| ![RViz'de harita](docs/media/map_rviz.png) | ![Fark görüntüsü](docs/media/map_diff.png) |

Fark görüntüsünde siyah doğru engel, kırmızı yanlış engel, mavi kaçırılan engel yüzeyi, turuncu
gerçekte dolu iken boş denen hücre, sarı keşfedilmemiş boş alan, gri bilinmiyor.

3097 dolu hücrenin %99'u gerçek yüzeye en fazla 1 hücre (5 cm) uzaklıktadır; 10 cm'den uzak
yalnızca 9 hücre vardır. Bunlar masa–duvar ve dolap–duvar arasındaki 2.5 cm'lik aralıklardadır:
lazer aralıktan sızıp arkadaki duvarı görür, 5 cm'lik gerçek harita ise aralığı gösteremez.

Sürüş 2 bag olarak kaydedildi (5218 tarama, ≈9 dk) ve `map_from_bag` ile beş takımla yeniden
haritalandı (hepsinde dolu kesinlik 1.000, kapsama 0.996–0.998):

| Takım | Boş doğruluğu | Dolu duyarlılık | F1 | Hücre doğruluğu | Ort. hata | ms/tarama |
|---|---|---|---|---|---|---|
| A varsayılan | 0.987 | 0.932 | 0.965 | 0.978 | 1.25 cm | 4.8 |
| B 0.10 m | 0.972 | 0.964 | 0.982 | 0.960 | 1.98 cm | 3.5 |
| C 3.5 m | 0.996 | 0.939 | 0.968 | 0.985 | 0.81 cm | 4.4 |
| D $l_{free}$ −0.40 | 0.977 | 0.875 | 0.933 | 0.970 | 1.15 cm | 5.2 |
| E agresif | 0.972 | 0.793 | 0.884 | 0.969 | 1.18 cm | 4.9 |

B'nin yüksek F1'i yanıltıcıdır: 1 hücrelik tolerans orada 10 cm'dir. D ve E, boş kanıtının dolu
kanıtından zayıf tutulması gerektiğini sayılarla gösterir.

Birim testleri: `colcon test --packages-select ra4_mapping && colcon test-result --verbose`

## 9. Hesaplar: kodda adım adım

Bu bölüm, Aşama 2 ve 3'ün hesaplarını kodla birlikte adım adım anlatır. Parantez içindeki yerler
dosya ve satır numaralarıdır; GitHub'da dosyayı açıp adresin sonuna `#L154-L156` eklemek o
satırları vurgular. Tam liste: [Hesapların kodda yeri](#hesapların-kodda-yeri).

### Aşama 3: bir lazer ışını haritaya nasıl işlenir

Aşağıdaki adımlar her taramada (10 Hz) ve taramadaki 360 ışının her biri için yapılır
(`src/ra4_mapping/ra4_mapping/`).

**1. Robotun yönü: kuaterniyondan açıya** (`occupancy_mapper.py` 74–77, `grid_mapping.py`
209–210). `/ground_truth/odom` konumu $(x, y)$ ve yönelimi bir kuaterniyon
$(q_x, q_y, q_z, q_w)$ olarak verir. Düzlemde yalnızca düşey eksen etrafındaki dönme (yaw)
gerekir:

```math
\psi = \mathrm{atan2}\big(2(q_w q_z + q_x q_y),\ 1 - 2(q_y^2 + q_z^2)\big)
```

**2. Taramanın zamanındaki konum** (`grid_mapping.py` 235–254, `PoseBuffer.at`). Tarama ve
konum mesajları aynı anda gelmez. Taramanın zamanı $t$, komşu iki konum $t_0$ ve $t_1$
anlarında ise:

```math
w = \frac{t - t_0}{t_1 - t_0},\quad x = x_0 + w(x_1 - x_0),\quad y = y_0 + w(y_1 - y_0),\quad
\psi = \psi_0 + w\,\mathrm{atan2}\big(\sin(\psi_1-\psi_0),\ \cos(\psi_1-\psi_0)\big)
```

`atan2` kısmı açı farkını −180°…180° aralığına getirir (179°'den −179°'ye fark 2°'dir, 358° değil).
0.1 s içinde konum yoksa tarama atlanır.

**3. Lazerin haritadaki konumu** (`grid_mapping.py` 201–206, `sensor_pose`; çağrı
`occupancy_mapper.py` 93). Lazer robot merkezinin 8 cm önündedir (`config/rover.yaml`:
$l_x = 0.08,\ l_y = 0,\ l_\psi = 0$):

```math
x_s = x + l_x\cos\psi - l_y\sin\psi,\qquad y_s = y + l_x\sin\psi + l_y\cos\psi,\qquad \psi_s = \psi + l_\psi
```

**4. Kutupsal koordinattan kartezyene** (`grid_mapping.py` 142 ve 154–156). `LaserScan` her
ışın için yalnızca bir mesafe $r_i$ verir; ölçüm kutupsaldır (mesafe, açı). Açı mesajda tek
tek yazmaz, ışının sıra numarasından hesaplanır:
$\theta_i$ = `angle_min` + $i$ · `angle_increment` (bizde $-\pi$, 1° = 0.01745 rad,
360 ışın). Lazerin kendi çerçevesinde ışının ucu:

```math
x_L = r_i\cos\theta_i,\qquad y_L = r_i\sin\theta_i
```

Haritaya taşımak için $\psi_s$ kadar döndürüp $(x_s, y_s)$ kadar ötelemek gerekir:
$x_e = x_s + x_L\cos\psi_s - y_L\sin\psi_s$, $y_e = y_s + x_L\sin\psi_s + y_L\cos\psi_s$.
$\cos(a+b)$ ve $\sin(a+b)$ açılımları bu iki adımı birleştirir; kod kısa yazımı kullanır:

```math
x_e = x_s + r_i\cos(\psi_s + \theta_i),\qquad y_e = y_s + r_i\sin(\psi_s + \theta_i)
```

**5. Metreden hücreye** (`grid_mapping.py` 122–124, `to_cell`). Dizinin sol alt köşesi
$(x_0, y_0) = (-7, -5)$ m, hücre boyu $\Delta = 0.05$ m:

```math
c_x = \left\lfloor \frac{x - x_0}{\Delta} \right\rfloor,\qquad c_y = \left\lfloor \frac{y - y_0}{\Delta} \right\rfloor
```

**6. Işının geçtiği hücreler: Bresenham** (`grid_mapping.py` 91–108, çağrı 158). Lazerin
hücresinden ışının bittiği hücreye düz çizgi çizilir. Algoritma yalnızca tam sayı toplama ve
karşılaştırma kullanır: her adımda x, y ya da ikisi birden bir hücre ilerler; `err` çizilen
hücrelerin gerçek doğrudan ne kadar saptığını tutar ve hangi yöne ilerleneceğini seçer.

**7. Boş ve dolu hücreler** (`grid_mapping.py` 146–167). Işın bir yüzeye çarptıysa yolun son
hücresi dolu kümesine (164), öncekiler boş kümesine (166) eklenir: **boş alanlar burada
işaretlenir**. Çarpmayan ışın (≥ 8 m ya da sonsuz) 8 m'ye kadar yalnızca boş hücre üretir;
0.12 m'den kısa ya da NaN ölçüm atlanır. Satır 167 aynı taramada hem boş hem dolu görülen
hücreyi boş kümesinden çıkarır. Küme kullanıldığı için bir hücre bir taramada en fazla bir kez
sayılır.

**8. Log-odds güncellemesi ve kırpma** (`grid_mapping.py` 168–177). Boş kümesine
$L \leftarrow L - 0.25$ (171), dolu kümesine $L \leftarrow L + 0.85$ (175); sonra $L \in [-4, 4]$ (177).

**9. Olasılık ve `/map`** (`grid_mapping.py` 182–189, `occupancy_mapper.py` 98–110).
$p = 1 - 1/(1 + e^{L})$; `/map` değeri $\mathrm{round}(100p)$, hiç görülmemiş hücre −1. Dizi satır
satır düzenlenir: indeks $= c_y \cdot 280 + c_x$. Orijin ve çözünürlük mesajın `info` alanına
yazılır; RViz hücreleri metreye bu bilgiyle geri çevirir.

**Sayısal örnek.** Robot (1.20, −0.50) m'de, 30°'ye dönük; 120 numaralı ışın 2.00 m'de bir
duvara çarpıyor. `update()` fonksiyonuna yalnızca bu ışını içeren bir tarama verilerek kodla
doğrulandı.

| Adım | Hesap | Sonuç |
|---|---|---|
| 3. Lazerin konumu | $1.20 + 0.08\cos 30°$; $-0.50 + 0.08\sin 30°$ | (1.2693, −0.4600) m, ψ_s = 30° |
| 4. Işının açısı | $\theta_{120} = -180° + 120\cdot 1°$ | −60° |
| 4. Lazer çerçevesinde uç | $2\cos(-60°)$; $2\sin(-60°)$ | (1.000, −1.732) m |
| 4. Haritada uç | $1.2693 + 2\cos(-30°)$; $-0.46 + 2\sin(-30°)$ | (3.0013, −1.4600) m |
| 5. Lazerin hücresi | $\lfloor 165.39 \rfloor$; $\lfloor 90.8 \rfloor$ | (165, 90) |
| 5. Uç hücre | $\lfloor 200.03 \rfloor$; $\lfloor 70.8 \rfloor$ | (200, 70) |
| 6. Bresenham | (165,90) → (166,89) → (167,89) → … → (199,71) → (200,70) | 36 hücre |
| 7. Ayırma | ilk 35 hücre boş, son hücre dolu | 35 boş, 1 dolu |
| 8–9. Log-odds → olasılık → /map | boş: −0.25 → 0.438 → 44; dolu: +0.85 → 0.701 → 70 | |
| 9. `/map` dizisindeki yeri | $70\cdot 280 + 200$ | 19800 |

Kontrol (iki adımlı yazım): $x_e = 1.2693 + 1.000\cos 30° - (-1.732)\sin 30° = 3.0013$ m.

**Bir hücre kaç kez görülünce boş/dolu sayılır?** Dolu eşiği $p \ge 0.65 \Leftrightarrow L \ge 0.62$:
tek çarpma (0.85) yeter. Boş eşiği $p \le 0.25 \Leftrightarrow L \le -1.10$: 5 kez boş görülmeli
($-1.25$, $p = 0.22$). Arada kalan hücreler kaydedilen haritada gri (bilinmiyor) kalır.

### Aşama 2: eklem açılarından okunan sıcaklığa

Sensör düğümü bu adımları her 50 ms'de bir yapar (`src/ra4_control/ra4_control/kinematics.py`,
`src/ra4_thermal/ra4_thermal/`).

**1. Eklem açıları** `/joint_states`'ten: $q = (q_1, q_2, q_3, q_4)$ (`virtual_thermo_sensor.py` 70–73).

**2. Düz kinematik** (`kinematics.py` 118–135). Ardışık homojen dönüşümlerin çarpımı; $q_1$
taban dönüşü ($z$), $q_2$–$q_4$ omuz, dirsek, bilek ($y$):

```math
T = \mathrm{Trans}(0,0,h_0)R_z(q_1)\ \mathrm{Trans}(0,0,h_1)R_y(q_2)\ \mathrm{Trans}(0,0,l_2)R_y(q_3)\ \mathrm{Trans}(0,0,l_3)R_y(q_4)\ \mathrm{Trans}(0,0,l_4)
```

$h_0 = 0.08,\ h_1 = 0.17,\ l_2 = 0.32,\ l_3 = 0.26,\ l_4 = 0.11$ m. $T$'nin son sütunu tool0'ın
konumu, üçüncü sütunu araç ekseni $z_{\text{tool}}$'dur. Kapalı form (`kinematics.py` 142–149; testte
matris çarpımıyla karşılaştırılır):

```math
r = l_2\sin q_2 + l_3\sin(q_2{+}q_3) + l_4\sin(q_2{+}q_3{+}q_4),\quad x = r\cos q_1,\quad y = r\sin q_1,\quad
z = h_0 + h_1 + l_2\cos q_2 + l_3\cos(q_2{+}q_3) + l_4\cos(q_2{+}q_3{+}q_4)
```

**3. Sensör noktası** (`kinematics.py` 156–163, `tool_point`; çağrı `virtual_thermo_sensor.py` 78):
$p_s = p_{\text{tool0}} + 0.012 \cdot z_{\text{tool}}$ (avuç yüzü).

**4. Nesne yüzeyine mesafe** (`thermal_core.py` 258–269; en yakın nesne 285–291):

```math
d_r = \max\!\big(0,\ \sqrt{(x_s-x_o)^2+(y_s-y_o)^2} - R\big),\qquad
d_z = \begin{cases} z_s - z_{\text{üst}} & z_s > z_{\text{üst}} \\ z_{\text{alt}} - z_s & z_s < z_{\text{alt}} \\ 0 & \text{yan taraf} \end{cases},\qquad
d = \sqrt{d_r^2 + d_z^2}
```

**5. Sıcaklık ve gürültü** (`thermal_core.py` 293–304). $d > 0.12$ m ise ölçüm geçersizdir
(NaN, varyans 0; `virtual_thermo_sensor.py` 79–91). Değilse:

```math
T = T_{\text{ortam}} + (T_{\text{nesne}} - T_{\text{ortam}})\,e^{-d/\lambda} + \mathcal{N}(0, \sigma^2),\qquad \lambda = 0.06\ \text{m},\ \sigma = 1\ °\text{C}
```

**Sayısal örnek.** Nesne (0.40, 0.10) m'de, yarıçap 0.025 m, boy 0.07 m, 76.5 °C; kol ölçüm
duruşunda (PROBE).

| Adım | Hesap | Sonuç |
|---|---|---|
| Eklem açıları (ters kinematik) | — | q = (14.04°, 56.37°, 89.50°, 34.13°) |
| Taban açısı | $\mathrm{atan2}(0.10, 0.40)$ | 14.04° |
| Araç ekseni | $q_2 + q_3 + q_4$ | 180°: dik aşağı, $z_{\text{tool}} = (0, 0, -1)$ |
| Yatay uzanım | $0.32\sin 56.37° + 0.26\sin 145.87° + 0.11\sin 180°$ | 0.4123 m |
| tool0 | $0.4123\cos 14.04°$; $0.4123\sin 14.04°$; $0.25 + 0.1772 - 0.2152 - 0.11$ | (0.400, 0.100, 0.102) m |
| Sensör | $z = 0.102 - 0.012$ | (0.400, 0.100, 0.090) m |
| Mesafe | $d_r = 0$, $d_z = 0.090 - 0.070$ | 0.020 m |
| Sıcaklık | $22 + 54.5 \cdot e^{-0.02/0.06} = 22 + 54.5\cdot 0.7165$ | 61.05 °C (+ gürültü) |

**6. Kalman filtresi** (`thermal_core.py` 322–331):

```math
P^- = P + Q,\qquad K = \frac{P^-}{P^- + R},\qquad x \leftarrow x + K(z - x),\qquad P \leftarrow (1-K)P^-
```

$Q = 0.5$, $R = \sigma^2 = 1$; ilk ölçümde $x = z$, $P = R$.

| Ölçüm | z (°C) | $P^-$ | K | x | P |
|---|---|---|---|---|---|
| 1 | 61.8 | — | — | 61.80 | 1.00 |
| 2 | 60.2 | 1.50 | 0.600 | 60.84 | 0.60 |
| 3 | 62.0 | 1.10 | 0.524 | 61.45 | 0.52 |
| 4 | 60.7 | 1.02 | 0.506 | 61.07 | 0.51 |

Ölçümler 1.8 °C oynarken tahmin gerçek değere (61.05 °C) 0.02 °C yaklaşır; K 0.5'e yerleşir.

**7. Kademe kararı** (`thermal_core.py` 366–390 ve 423–437). Tahmin 61.07 °C ≥ 50 + 0.5 →
aday çok sıcak; aday art arda 4 ölçümde aynı kalırsa kademe değişir. Refleks kademeleri hemen
karar olur; tutulabilir kademelerde ölçüm yüksekliğinde 20 ölçüm beklenir.

### Hesapların kodda yeri

| Hesap | Dosya | Satır |
|---|---|---|
| **Aşama 2** | | |
| Eklem açılarını okuma | `ra4_thermal/virtual_thermo_sensor.py` | 70–73 |
| Homojen dönüşüm matrisleri (Trans, R_z, R_y) | `ra4_control/kinematics.py` | 81–100 |
| Düz kinematik (matris çarpımı) | `ra4_control/kinematics.py` | 118–135 |
| Kapalı form | `ra4_control/kinematics.py` | 142–149 |
| Sensör noktası | `ra4_control/kinematics.py`; çağrı `virtual_thermo_sensor.py` | 156–163; 78 |
| Ters kinematik | `ra4_control/kinematics.py` | 165–207 |
| Silindir yüzeyine mesafe; en yakın nesne | `ra4_thermal/thermal_core.py` | 258–269; 285–291 |
| Sıcaklık formülü ve Gauss gürültüsü | `ra4_thermal/thermal_core.py` | 293–304 |
| Geçersiz ölçüm (NaN, varyans 0) | `ra4_thermal/virtual_thermo_sensor.py` | 79–91 |
| Kalman filtresi | `ra4_thermal/thermal_core.py` | 322–331 |
| Histerezis ve onay sayısı | `ra4_thermal/thermal_core.py` | 366–390 |
| Refleks / tutma kararı | `ra4_thermal/thermal_core.py` | 423–437 |
| Ölçüm gelmezse `NO_READING` | `ra4_thermal/thermal_reflex.py` | 560–565 |
| **Aşama 3** (`ra4_mapping/`) | | |
| Konum mesajını alma | `occupancy_mapper.py` | 74–77 |
| Kuaterniyon → yaw | `grid_mapping.py` | 209–210 |
| Taramanın zamanına ara değerleme | `grid_mapping.py` | 235–254 |
| Lazerin haritadaki konumu | `grid_mapping.py`; çağrı `occupancy_mapper.py` | 201–206; 93 |
| Işın açısı $\theta_i$ | `grid_mapping.py` | 142 |
| Çarpan / menzil dışı / geçersiz ışın | `grid_mapping.py` | 146–150 |
| Kutupsal → kartezyen | `grid_mapping.py` | 154–156 |
| Metre → hücre | `grid_mapping.py` | 122–124 |
| Bresenham | `grid_mapping.py` | 91–108 |
| Boş ve dolu hücre kümeleri | `grid_mapping.py` | 159–167 |
| Log-odds toplama ve kırpma | `grid_mapping.py` | 168–177 |
| Olasılık ve `/map` değerleri | `grid_mapping.py` | 182–189 |
| `/map` mesajı | `occupancy_mapper.py` | 98–110 |
| Kayıt: üç sınıf ve PGM | `map_io.py` | 21–41 |
| Karşılaştırma ölçütleri | `map_eval.py` | 60–89 |
| Engel yüzeyi ve 1 hücrelik tolerans | `map_eval.py` | 23–47 |

## Lisans

MIT
