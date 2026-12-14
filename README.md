# RA4 — 4 Serbestlik Dereceli Robot Kol (ROS 2 Lyrical + Gazebo Jetty)

BLMU7619 Robot Teknolojileri vize ve final projesi. Kendi tasarımım olan 4-DoF eklemli robot
kolun URDF/Xacro modeli, Gazebo simülasyonu, ros2_control ile eklem kontrolü, düz kinematik hata
analizi, hareket dizisi ve sensör görselleştirmesi. Final projesinde (Soru 1) kola sanal bir
sıcaklık sensörü, iki çeneli kıskaç ve insan benzeri **sıcaklık refleksi** eklendi: bkz. [Final — Soru 1](#final--soru-1-sıcaklık-refleksi).
Soru 2'de diferansiyel sürüşlü **RA4 Rover** ve kendi yazdığımız log-odds haritalama düğümüyle
odalı bir dairenin 2D doluluk haritası çıkarıldı: bkz. [Final — Soru 2](#final--soru-2-2d-doluluk-izgarası-haritalama).

| | |
|---|---|
| **Geometrik sınıf** | R ⊢ R ∥ R ∥ R (eklemli kol + bilek) |
| **Aktif eklem** | 4 döner eklem (taban, omuz, dirsek, bilek) |
| **Sensörler** | Bilekte IMU (100 Hz) ve kamera (320×240, 10 Hz); eklem durumları; uç efektör konumu |
| **Ortam** | Ubuntu 26.04 arm64 (VMware Fusion, Apple M4), ROS 2 Lyrical, Gazebo Jetty (gz-sim 10) |

## 1. Robot tasarımı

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
| `ra4_thermal` | ament_python | Final Soru 1: sanal sıcaklık sensörü, kıskaçla sıcaklığa göre ayıklama, panel, değerlendirici |
| `ra4_mapping` | ament_python | Final Soru 2: RA4 Rover, daire dünyası, log-odds haritalama düğümü, harita kaydı/karşılaştırma |

`ra4_control` node'ları:

| Komut | Görev |
|---|---|
| `ee_pose_publisher` | Uç efektörün tabana göre konumunu yayınlar: `/ra4/ee_pose` (Gazebo fizik motorundan), `/ra4/ee_pose_fk` (ölçülen açılardan FK) |
| `fk_eval` | 10 konfigürasyonda FK ile Gazebo konumunu karşılaştırır; Öklid hatası, ortalama ve std, CSV çıktısı |
| `sequence` | Başlangıç → A → B → C → başlangıç hareket dizisi (FollowJointTrajectory action) |
| `visualizer` | Eklem açıları, IMU açısal hızı, uç efektör konumu grafikleri ve kamera görüntüsü |
| `fk_calc` | Komut satırından FK hesaplayıcı (rapor için ara matrisler) |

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

## Final — Soru 1: Sıcaklık refleksi

Kolun ucuna iki çeneli bir **kıskaç** ve avuç içine bir **sıcaklık sensörü** eklendi. Robotun
önünde sıcaklıkları farklı nesneler, arkasında üç bırakma plakası (SOĞUK mavi, ILIK yeşil,
SICAK turuncu) var. Robot her nesneye yaklaşır, sıcaklığını hisseder ve kademesine göre davranır:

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

Aşırı kademelerde refleks iniş sırasında, eşik onaylandığı anda tetiklenir: daha sıcak bir
nesneden robot daha uzaktayken elini çeker. Gazebo'daki nesnelerin hepsi aynı gri renktedir;
robot sıcaklığı yalnızca sensörden öğrenir. Eşikler parametre olarak değiştirilebilir.

### Vize sonrası değişiklikler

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
- Vize hali `v1.0-vize` etiketiyle işaretlendi.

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
seçildi. Çene ve avuçta çarpışma geometrisi yoktur.

Bırakma plakalarında üç yuva **radyal** doğrultuda dizilidir (merkez, iç, dış; 6.5 cm arayla).
Kıskacın çeneleri teğet yönde açıldığı için açık çene yandaki nesnenin içinden geçmez.

### Sıcaklık kontrol paneli (`thermal_visualizer`)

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

Varsayılan senaryoda 8 nesne vardır: 2 çok sıcak, 2 çok soğuk, 2 ılık (ödev şartı) + 1 soğuk,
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

## Final — Soru 2: 2D doluluk ızgarası haritalama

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
| Işının geçtiği hücreler (son hücre hariç) | $l \mathrel{+}= l_{free} = -0.25$ | burada engel yok: **boş** kanıtı |
| Işının bittiği hücre | $l \mathrel{+}= l_{occ} = +0.85$ | engel yüzeyi: **dolu** kanıtı |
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
hücre, görülmelerinin yaklaşık %25'inde ışın ucu olmuşsa dolu kalır.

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
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Bütün odaları dolaşın; mobilyaların arkasını görmek için odaların içine girin. Sonra
(Terminal 1 açıkken):

```bash
# Haritayı kaydet (nav2 map_saver ya da kendi kaydedicimiz; ikisi de aynı biçim)
ros2 run nav2_map_server map_saver_cli -f ~/ra4_results/mapping/harita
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
F1 0.95, ortalama hata 0.5 cm verdi. B 0.94, C 0.95, D 0.89, E 0.85 F1 verdi. Rapor için
sayılar Gazebo'daki gerçek sürüşten alınmalıdır.

Birim testleri: `colcon test --packages-select ra4_mapping && colcon test-result --verbose`

## Lisans

MIT
