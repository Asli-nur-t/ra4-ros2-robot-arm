# RA4 — 4 Serbestlik Dereceli Robot Kol (ROS 2 Lyrical + Gazebo Jetty)

BLMU7619 Robot Teknolojileri vize ve final projesi. Kendi tasarımım olan 4-DoF eklemli robot
kolun URDF/Xacro modeli, Gazebo simülasyonu, ros2_control ile eklem kontrolü, düz kinematik hata
analizi, hareket dizisi ve sensör görselleştirmesi. Final projesinde (Soru 1) kola sanal bir
sıcaklık sensörü ve insan benzeri **sıcaklık refleksi** eklendi: bkz. [Final — Soru 1](#final--soru-1-sıcaklık-refleksi).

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
| `ra4_thermal` | ament_python | Final Soru 1: sanal sıcaklık sensörü, sıcaklık refleksi durum makinesi, değerlendirici |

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

Kolun uç efektörüne bir sıcaklık sensörü eklendi. Çalışma alanında sıcaklıkları farklı nesneler
var; robot her nesneye yaklaşıp sıcaklığını "hisseder" ve insan gibi davranır:

| Hissedilen | Durum | Davranış (gözle ayırt edilir) |
|---|---|---|
| ≥ 45 °C | `HOT_REFLEX` | Çok hızlı (0.6 s) yukarı-geri çekilme, 1 s bekleme, **SICAK!** uyarısı, RViz'de kırmızı |
| ≤ 15 °C | `COLD_REFLEX` | Daha yavaş geri çekilme + bilekte 3 kez titreme, **SOĞUK!** uyarısı, mavi |
| arası | `WARM_HOLD` | Nesneye iner, 2 s tutar, kalkar, **ILIK — güvenli** mesajı, yeşil |
| geçersiz | `NO_READING` | Ölçüm yüksekliğinde geçerli ölçüm gelmezse "ölçüm yok", mor |

Eşikler insan ağrı eşiklerine yakın seçildi ve parametre olarak değiştirilebilir. Sıcak/soğuk
refleksi iniş sırasında, eşik aşıldığı anda tetiklenir: daha sıcak bir nesneden robot daha
uzaktayken elini çeker. Gazebo'daki nesnelerin hepsi aynı gri renktedir; robot sıcaklığı
yalnızca sensörden öğrenir.

### Vize sonrası değişiklikler

- `ra4_description/urdf/ra4.urdf.xacro`: `tool0`'a sabit `thermo_sensor_link` (sarı halka) eklendi.
- `ra4_control/kinematics.py`: kapalı form **ters kinematik** (`inverse_kinematics`) eklendi, birim testleri yazıldı.
- Yeni paket `ra4_thermal`: sanal sensör, karar mekanizması, değerlendirici, senaryo üretici.
- Vize hali `v1.0-vize` etiketiyle işaretlendi.

### Sanal sensör modeli (`virtual_thermo_sensor`)

Sensör uç efektördedir (`tool0`). Konum `/joint_states` + düz kinematikle bulunur. Algılama
alanındaki **en yakın** nesnenin sıcaklığı mesafeyle üstel sönümlenerek hissedilir:

```
d         = uç efektörün nesne yüzeyine en kısa mesafesi (silindir)
w(d)      = exp(-d / λ)                     λ = 0.06 m
T_gerçek  = T_ortam + (T_nesne − T_ortam) · w(d)
T_ölçülen = T_gerçek + n,   n ~ N(0, σ²)    σ = 1.0 °C   (Gauss gürültüsü)
```

- **Algılama mesafesi:** 0.12 m. Bu mesafede nesne yoksa ölçüm **geçersizdir**:
  `temperature = NaN` yayınlanır ve `/ra4/ee_temperature/valid` = `false` olur.
- Gürültü her ölçüme bağımsız eklenir (beyaz Gauss gürültüsü), ortalaması sıfırdır.
- Yayın: `/ra4/ee_temperature` (`sensor_msgs/Temperature`, °C, 20 Hz, frame `thermo_sensor_link`).

### Karar mekanizması (`thermal_reflex`)

```mermaid
stateDiagram-v2
    [*] --> WAIT_SYSTEM
    WAIT_SYSTEM --> HOME: kontrolcü hazır
    HOME --> SELECT
    SELECT --> APPROACH: sıradaki nesne
    SELECT --> DONE: nesne kalmadı
    APPROACH --> PROBE: nesnenin 16 cm üstü
    PROBE --> HOT_REFLEX: T̂ ≥ 45 °C (4 ölçüm onaylı)
    PROBE --> COLD_REFLEX: T̂ ≤ 15 °C (4 ölçüm onaylı)
    PROBE --> WARM_HOLD: ölçüm yüksekliğinde 20 ölçüm, aralıkta
    PROBE --> NO_READING: 3 s geçerli ölçüm yok
    HOT_REFLEX --> SELECT
    COLD_REFLEX --> SELECT
    WARM_HOLD --> SELECT
    NO_READING --> SELECT
    DONE --> [*]
```

**Gürültüye dayanıklılık** üç katmanlıdır:

1. **1-B Kalman filtresi** (tahmin + güncelleme): sıcaklık rastgele yürüyüş modeliyle izlenir
   (`Q = 0.5`, `R = σ² = 1.0`). Tek ölçümlük sıçramalar bastırılır, uç efektör yaklaştıkça
   değişen sıcaklık da gecikmeden izlenir.
2. **Histerezis:** "sıcak" durumuna 45 °C'de girilir, 42 °C'nin altına inmeden çıkılmaz
   (soğuk: 15 / 18 °C). Eşik çevresinde gidip gelme olmaz.
3. **Onay sayacı:** bir durum değişikliği için eşiğin art arda 4 ölçümde (0.2 s) aşılması gerekir.
   Ilık kararı için ölçüm yüksekliğine inilip 20 ölçüm (1 s) beklenir.

Çevrimdışı testte (`test/test_thermal_core.py`) her sınıftan 300 rastgele nesnenin hepsi doğru
sınıflandı; gürültü iki katına (σ = 2 °C) çıkarıldığında da ılık nesnelerde yanlış refleks oluşmadı.

Robot nesnelerin **konumlarını** senaryo dosyasından okur (görev tanımı); sıcaklık ve sınıf
alanlarını okumaz.

### Ortam ve senaryolar

En az 2 sıcak, 2 soğuk, 2 ılık nesne vardır. Konum ve sıcaklıklar her çalıştırmada değiştirilebilir:

- `config/scene_default.yaml`: sabit senaryo.
- `seed:=N`: N ile tekrarlanabilir rastgele yerleşim. Nesneler 0.36–0.50 m halkasına, birbirine en az
  0.20 m uzağa konur (biri ölçülürken komşusu menzile girmez). Sıcaklıklar: sıcak 70–95 °C,
  soğuk −15–0 °C, ılık 28–36 °C.
- `scene_file:=...`: kendi senaryo dosyan (giriş değerleri doğrulanır).

### Çalıştırma

```bash
cd ~/ra4_ws && colcon build --symlink-install && source install/setup.bash

# Sabit senaryo (Gazebo + RViz)
ros2 launch ra4_thermal thermal_demo.launch.py

# Rastgele yerleşim
ros2 launch ra4_thermal thermal_demo.launch.py seed:=3

# İzleme (ayrı terminallerde)
ros2 topic echo /ra4/thermal/alert
ros2 topic echo /ra4/ee_temperature
ros2 topic echo /ra4/thermal/state
```

### Deney: 5 farklı yerleşim

```bash
for s in 1 2 3 4 5; do
  ros2 launch ra4_thermal thermal_demo.launch.py seed:=$s rviz:=false auto_exit:=true
  sleep 3
done
ros2 run ra4_thermal thermal_summary     # tablo, ortalama doğruluk/süre, karışıklık matrisi
```

Her çalıştırma `~/ra4_results/thermal/` altına nesne bazında bir CSV yazar ve `summary.csv`'ye
bir satır ekler (doğru sınıflandırma oranı, görev süresi). Süreler simülasyon saatiyle ölçülür.

Birim testleri: `colcon test --packages-select ra4_thermal ra4_control && colcon test-result --verbose`

## Lisans

MIT
