"""RA4 sicaklik refleksi: ROS'tan bagimsiz cekirdek (sensor modeli, filtre, karar, planlama).

Node'lar (virtual_thermo_sensor, thermal_reflex, object_carrier, thermal_eval,
thermal_visualizer) bu modulu kullanir. ROS gerektirmedigi icin birim testleri dogrudan
pytest ile calisir.

Sanal sensor modeli
-------------------
Sensor kiskacin avuc yuzundedir (cenelerin arasinda). Algilama alanindaki EN YAKIN
nesnenin sicakligini, mesafeyle ustel olarak sonumlenen bir agirlikla hisseder:

    d          = sensor noktasinin nesne yuzeyine en kisa mesafesi (silindir)
    w(d)       = exp(-d / lambda)                      (d <= R_algilama)
    T_gercek   = T_ortam + (T_nesne - T_ortam) * w(d)
    T_olculen  = T_gercek + n,   n ~ N(0, sigma^2)     (Gauss gurultusu)

d > R_algilama ise olcum gecersizdir (NaN yayinlanir).

Sicaklik kademeleri (hissedilen sicaklik, C)
--------------------------------------------
    <= 5      COK SOGUK  -> refleks, tutulmaz
    5 .. 18   SOGUK      -> tutulur, SOGUK bolgesine
    18 .. 38  ILIK       -> tutulur, ILIK bolgesine
    38 .. 50  SICAK      -> tutulur, SICAK bolgesine
    >= 50     COK SICAK  -> refleks, tutulmaz

Gurultuye dayaniklilik
----------------------
1) 1 boyutlu Kalman filtresi (tahmin + guncelleme, "2 adimli"):
       tahmin   : x- = x,           P- = P + Q          (sicaklik rastgele yuruyus)
       guncelle : K = P-/(P- + R),  x = x- + K(z - x-), P = (1 - K)P-
2) Her kademe sinirinda histerezis (varsayilan +-1.5 C): sinir asilinca hemen degil,
   sinirin 1.5 C otesine gecilince kademe degisir.
3) Onay sayaci: kademe degisikligi icin yeni kademenin art arda N olcumde gorulmesi gerekir.
"""
from __future__ import annotations

import math
import random
import re
from dataclasses import dataclass, field, replace
from typing import Iterable, Optional, Sequence

import yaml

LABELS = ('very_cold', 'cold', 'warm', 'hot', 'very_hot')
LABELS_TR = {'very_cold': 'COK SOGUK', 'cold': 'SOGUK', 'warm': 'ILIK', 'hot': 'SICAK',
             'very_hot': 'COK SICAK', 'unknown': 'OLCUM YOK'}
REFLEX_LABELS = frozenset({'very_cold', 'very_hot'})
ACTION_TR = {'rejected': 'reddedildi (refleks)', 'no_reading': 'olcum yok, atlandi',
             'cold': 'SOGUK bolgeye birakildi', 'warm': 'ILIK bolgeye birakildi',
             'hot': 'SICAK bolgeye birakildi', 'unreachable': 'ulasilamiyor, atlandi'}
GRASP_LABELS = ('cold', 'warm', 'hot')
DEFAULT_BOUNDARIES = (5.0, 18.0, 38.0, 50.0)   # kademe sinirlari (hissedilen, C)

_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]{0,31}$')
MAX_OBJECTS = 20
MAX_SCENE_BYTES = 64 * 1024

# Senaryo uretecinin sinif basina NESNE sicakligi araliklari (C). Olcum yuksekliginde
# (sensor nesneye 2 cm) hissedilen deger kademe sinirlarindan en az ~3.5 C uzak kalsin diye
# secildi: boylece "dogru cevap" tartismasiz olur.
CLASS_TEMPERATURE_RANGES = {
    'very_cold': (-20.0, -8.0),
    'cold': (4.0, 10.0),
    'warm': (27.0, 36.0),
    'hot': (50.0, 55.0),
    'very_hot': (72.0, 95.0),
}


def expected_action(label: str) -> str:
    """Bir kademe icin dogru davranis: asiri kademeler reddedilir, digerleri kendi bolgesine."""
    return 'rejected' if label in REFLEX_LABELS else label


DEFAULT_COUNTS = {'very_cold': 2, 'cold': 1, 'warm': 2, 'hot': 1, 'very_hot': 2}


# ============================================================== senaryo
@dataclass(frozen=True)
class ThermalObject:
    name: str
    x: float
    y: float
    radius: float
    height: float
    temperature: float
    label: str
    z0: float = 0.0          # tabanin yuksekligi (bolge plakasinin ustunde > 0)

    @property
    def top_z(self) -> float:
        return self.z0 + self.height


@dataclass
class Scene:
    name: str
    ambient: float
    objects: list = field(default_factory=list)
    seed: Optional[int] = None


def _finite(value, what: str, lo: float, hi: float) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{what} sayi olmali') from exc
    if not math.isfinite(v) or not lo <= v <= hi:
        raise ValueError(f'{what}={value} izin verilen aralikta degil [{lo}, {hi}]')
    return v


def scene_from_dict(data: dict, default_name: str = 'scene') -> Scene:
    """Senaryo sozlugunu dogrular (allowlist + aralik kontrolleri) ve Scene dondurur."""
    if not isinstance(data, dict):
        raise ValueError('Senaryo dosyasi bir YAML sozlugu olmali')
    name = str(data.get('name', default_name))
    if not _NAME_RE.match(name):
        raise ValueError(f'Gecersiz senaryo adi: {name!r}')
    ambient = _finite(data.get('ambient_temperature', 22.0), 'ambient_temperature', -20, 50)
    raw = data.get('objects')
    if not isinstance(raw, list) or not 1 <= len(raw) <= MAX_OBJECTS:
        raise ValueError(f'objects 1..{MAX_OBJECTS} elemanli bir liste olmali')
    objects, names = [], set()
    for i, o in enumerate(raw):
        if not isinstance(o, dict):
            raise ValueError(f'objects[{i}] bir sozluk olmali')
        oname = str(o.get('name', f'obj_{i + 1}'))
        if not _NAME_RE.match(oname) or oname in names:
            raise ValueError(f'Gecersiz ya da tekrar eden nesne adi: {oname!r}')
        names.add(oname)
        label = str(o.get('label', '')).lower()
        if label not in LABELS:
            raise ValueError(f'{oname}: label {LABELS} icinden olmali')
        objects.append(ThermalObject(
            name=oname,
            x=_finite(o.get('x'), f'{oname}.x', -1.0, 1.0),
            y=_finite(o.get('y'), f'{oname}.y', -1.0, 1.0),
            radius=_finite(o.get('radius', 0.025), f'{oname}.radius', 0.01, 0.035),
            height=_finite(o.get('height', 0.07), f'{oname}.height', 0.03, 0.12),
            temperature=_finite(o.get('temperature'), f'{oname}.temperature', -50, 150),
            label=label))
    seed = data.get('seed')
    seed = int(seed) if isinstance(seed, int) and not isinstance(seed, bool) else None
    return Scene(name=name, ambient=ambient, objects=objects, seed=seed)


def load_scene(path: str) -> Scene:
    with open(path, 'rb') as f:
        raw = f.read(MAX_SCENE_BYTES + 1)
    if len(raw) > MAX_SCENE_BYTES:
        raise ValueError('Senaryo dosyasi cok buyuk')
    data = yaml.safe_load(raw.decode('utf-8'))
    stem = re.sub(r'[^A-Za-z0-9_]', '_', path.rsplit('/', 1)[-1].rsplit('.', 1)[0]) or 'scene'
    if not stem[0].isalpha():
        stem = 's_' + stem
    return scene_from_dict(data, default_name=stem[:32])


def scene_to_dict(scene: Scene) -> dict:
    d = {'name': scene.name, 'ambient_temperature': round(scene.ambient, 2), 'objects': [
        {'name': o.name, 'x': round(o.x, 4), 'y': round(o.y, 4), 'radius': o.radius,
         'height': o.height, 'temperature': round(o.temperature, 1), 'label': o.label}
        for o in scene.objects]}
    if scene.seed is not None:
        d['seed'] = scene.seed
    return d


def save_scene(scene: Scene, path: str) -> None:
    with open(path, 'w', encoding='utf-8') as f:
        f.write('# RA4 sicaklik senaryosu (make_scene ile uretildi)\n')
        yaml.safe_dump(scene_to_dict(scene), f, sort_keys=False, allow_unicode=True)


def generate_scene(seed: int, counts: Optional[dict] = None, ambient: float = 22.0,
                   r_min: float = 0.34, r_max: float = 0.50, az_max_deg: float = 95.0,
                   min_separation: float = 0.17, radius: float = 0.025, height: float = 0.07,
                   reachable=None, max_tries: int = 20000) -> Scene:
    """Rastgele (ama seed ile tekrarlanabilir) bir senaryo uretir.

    counts: kademe basina nesne sayisi; varsayilan 2 cok soguk, 1 soguk, 2 ilik, 1 sicak,
            2 cok sicak (senaryo kosulu: en az 2 fazla sicak, 2 fazla soguk, 2 ilik; + birer
            tutulabilir soguk/sicak).
    Nesneler robotun onundeki yarim halkaya (|aci| <= az_max_deg, r_min..r_max),
    birbirinden en az min_separation uzakliga konur; arkadaki bolge plakalarina girmezler.
    reachable: istege bagli fonksiyon (x, y) -> bool.
    """
    counts = counts or DEFAULT_COUNTS
    labels = [lab for lab in LABELS for _ in range(int(counts.get(lab, 0)))]
    if not 1 <= len(labels) <= MAX_OBJECTS:
        raise ValueError(f'Toplam nesne sayisi 1..{MAX_OBJECTS} olmali')
    rng = random.Random(seed)
    rng.shuffle(labels)
    placed: list = []
    tries = 0
    while len(placed) < len(labels):
        tries += 1
        if tries > max_tries:
            raise RuntimeError('Nesneler yerlestirilemedi; halka ya da ayrim mesafesini gevset')
        r = math.sqrt(rng.uniform(r_min ** 2, r_max ** 2))
        a = rng.uniform(-math.radians(az_max_deg), math.radians(az_max_deg))
        x, y = r * math.cos(a), r * math.sin(a)
        if any(math.hypot(x - px, y - py) < min_separation for px, py in placed):
            continue
        if reachable is not None and not reachable(x, y):
            continue
        placed.append((x, y))
    objects = []
    for i, ((x, y), lab) in enumerate(zip(placed, labels)):
        lo, hi = CLASS_TEMPERATURE_RANGES[lab]
        objects.append(ThermalObject(f'obj_{i + 1}', x, y, radius, height,
                                     round(rng.uniform(lo, hi), 1), lab))
    return Scene(name=f'scene_seed{seed}', ambient=ambient, objects=objects, seed=seed)


# ============================================================== birakma bolgeleri
@dataclass(frozen=True)
class Zone:
    label: str            # 'cold' | 'warm' | 'hot'
    azimuth_deg: float
    radius: float = 0.40
    size_radial: float = 0.20
    size_tangential: float = 0.10
    thickness: float = 0.004
    color: tuple = (0.5, 0.5, 0.5)
    slot_spacing: float = 0.065

    @property
    def center(self) -> tuple:
        a = math.radians(self.azimuth_deg)
        return (self.radius * math.cos(a), self.radius * math.sin(a))

    def slot(self, index: int) -> tuple:
        """Plaka uzerindeki birakma noktasi: 0 merkez, 1 ic, 2 dis (radyal dogrultuda).

        Kiskacin ceneleri teget yonde acilir; yuvalar radyal dizildigi icin acik cene yandaki
        nesnenin icinden gecmez."""
        offsets = (0.0, -self.slot_spacing, self.slot_spacing)
        off = offsets[index % len(offsets)]
        a = math.radians(self.azimuth_deg)
        cx, cy = self.center
        return (cx + off * math.cos(a), cy + off * math.sin(a))


# Robotun arkasinda uc plaka. joint1 limiti +-3.05 rad (+-174.8 derece) oldugu icin tam 180
# kullanilamaz; tum yuvalar limit icinde kalacak sekilde yerlestirildi.
ZONES = {
    'cold': Zone('cold', 125.0, color=(0.15, 0.40, 0.95)),
    'warm': Zone('warm', 165.0, color=(0.15, 0.70, 0.30)),
    'hot': Zone('hot', -130.0, color=(0.95, 0.45, 0.10)),
}


# ============================================================== sensor modeli
def surface_distance(p: Sequence[float], obj: ThermalObject) -> float:
    """Noktanin z0 tabanli dik silindirin yuzeyine en kisa mesafesi (iceride 0)."""
    px, py, pz = (float(v) for v in p)
    dr = max(0.0, math.hypot(px - obj.x, py - obj.y) - obj.radius)
    if pz > obj.top_z:
        dz = pz - obj.top_z
    elif pz < obj.z0:
        dz = obj.z0 - pz
    else:
        dz = 0.0
    return math.hypot(dr, dz)


@dataclass
class SensorModel:
    detection_range: float = 0.12   # m
    decay_length: float = 0.06      # m (lambda)
    noise_std: float = 1.0          # C (sigma)

    def __post_init__(self):
        if not 0.01 <= self.detection_range <= 1.0:
            raise ValueError('detection_range 0.01..1.0 m olmali')
        if not 0.005 <= self.decay_length <= 1.0:
            raise ValueError('decay_length 0.005..1.0 m olmali')
        if not 0.0 <= self.noise_std <= 20.0:
            raise ValueError('noise_std 0..20 C olmali')

    def nearest(self, p, objects: Iterable[ThermalObject]):
        best, best_d = None, math.inf
        for o in objects:
            d = surface_distance(p, o)
            if d < best_d:
                best, best_d = o, d
        return best, best_d

    def true_reading(self, p, objects, ambient: float) -> Optional[float]:
        """Gurultusuz deger; algilama alaninda nesne yoksa None."""
        obj, d = self.nearest(p, objects)
        if obj is None or d > self.detection_range:
            return None
        return ambient + (obj.temperature - ambient) * math.exp(-d / self.decay_length)

    def measure(self, p, objects, ambient: float, rng: random.Random) -> Optional[float]:
        t = self.true_reading(p, objects, ambient)
        if t is None:
            return None
        return t + rng.gauss(0.0, self.noise_std)


# ============================================================== filtre ve karar
class Kalman1D:
    """Rastgele yuruyus modelli skaler Kalman filtresi."""

    def __init__(self, process_var: float = 0.5, measurement_var: float = 1.0):
        if process_var <= 0 or measurement_var <= 0:
            raise ValueError('Kalman varyanslari pozitif olmali')
        self.q = process_var
        self.r = measurement_var
        self.x: Optional[float] = None
        self.p = measurement_var

    def reset(self):
        self.x, self.p = None, self.r

    def step(self, z: float) -> float:
        if self.x is None:               # ilk olcum: dogrudan baslat
            self.x, self.p = z, self.r
            return self.x
        p_pred = self.p + self.q          # 1) tahmin
        k = p_pred / (p_pred + self.r)    # 2) guncelleme
        self.x = self.x + k * (z - self.x)
        self.p = (1.0 - k) * p_pred
        return self.x


def plain_level(t: float, boundaries: Sequence[float] = DEFAULT_BOUNDARIES) -> int:
    """Histerezissiz kademe indeksi (0 = cok soguk ... 4 = cok sicak)."""
    return sum(t > b for b in boundaries)


class LevelClassifier:
    """Coklu esik + histerezis + onay sayaci ile 5 kademeli siniflandirici."""

    def __init__(self, boundaries: Sequence[float] = DEFAULT_BOUNDARIES,
                 hysteresis: float = 1.5, confirm: int = 4,
                 reflex_hysteresis: Optional[float] = 0.5):
        """reflex_hysteresis: refleks kademesine (cok soguk / cok sicak) GIRIS icin
        histerezis. Normal histerezisten kucuk tutulur: belirsizlikte tutmak yerine
        geri cekilmek guvenli taraftir (fail-safe). None -> hysteresis ile ayni."""
        b = [float(v) for v in boundaries]
        if len(b) != len(LABELS) - 1 or any(x >= y for x, y in zip(b, b[1:])):
            raise ValueError('boundaries artan sirada 4 deger olmali')
        if not 0.0 <= hysteresis < min(y - x for x, y in zip(b, b[1:])) / 2:
            raise ValueError('hysteresis 0 ile en dar kademenin yarisi arasinda olmali')
        hr = float(hysteresis) if reflex_hysteresis is None else float(reflex_hysteresis)
        if not 0.0 <= hr <= hysteresis:
            raise ValueError('reflex_hysteresis 0 ile hysteresis arasinda olmali')
        if not 1 <= int(confirm) <= 100:
            raise ValueError('confirm 1..100 olmali')
        self.boundaries, self.h, self.confirm = b, float(hysteresis), int(confirm)
        self.h_reflex = hr
        self.reset()

    def reset(self):
        self.level: Optional[int] = None
        self._pending: Optional[int] = None
        self._count = 0

    def _enter_margin(self, target: int) -> float:
        return self.h_reflex if LABELS[target] in REFLEX_LABELS else self.h

    def _candidate(self, t: float) -> int:
        lv, b = self.level, self.boundaries
        while lv < len(b) and t >= b[lv] + self._enter_margin(lv + 1):
            lv += 1
        while lv > 0 and t <= b[lv - 1] - self._enter_margin(lv - 1):
            lv -= 1
        return lv

    def update(self, t: float) -> str:
        if self.level is None:
            self.level = plain_level(t, self.boundaries)
            return LABELS[self.level]
        cand = self._candidate(t)
        if cand == self.level:
            self._pending, self._count = None, 0
        else:
            self._count = self._count + 1 if cand == self._pending else 1
            self._pending = cand
            if self._count >= self.confirm:
                self.level, self._pending, self._count = cand, None, 0
        return LABELS[self.level]

    @property
    def label(self) -> Optional[str]:
        return None if self.level is None else LABELS[self.level]


class ProbeMonitor:
    """Bir nesneye yaklasirken gelen olcumleri isler ve karar verir.

    add() su degerlerden birini dondurur:
      'very_hot' / 'very_cold' : filtrelenmis sicaklik onayli olarak asiri kademede
                                 -> refleks (inis sirasinda bile)
      'cold' / 'warm' / 'hot'  : olcum yuksekligine inildi, settle_samples gecerli olcum
                                 toplandi -> o kademeye karar
      None                     : henuz karar yok
    """

    def __init__(self, kalman: Kalman1D, classifier: LevelClassifier, settle_samples: int = 20):
        if not 1 <= int(settle_samples) <= 1000:
            raise ValueError('settle_samples 1..1000 olmali')
        self.kalman = kalman
        self.classifier = classifier
        self.settle_samples = int(settle_samples)
        self.reset()

    def reset(self):
        self.kalman.reset()
        self.classifier.reset()
        self.valid_count = 0
        self.invalid_count = 0
        self.settled = 0
        self.estimate: Optional[float] = None

    def add(self, reading: Optional[float], at_bottom: bool) -> Optional[str]:
        if reading is None or not math.isfinite(reading):
            self.invalid_count += 1
            return None
        self.valid_count += 1
        self.estimate = self.kalman.step(reading)
        label = self.classifier.update(self.estimate)
        if label in REFLEX_LABELS and self.valid_count > self.classifier.confirm:
            return label
        if at_bottom:
            self.settled += 1
            if self.settled >= self.settle_samples:
                return label
        return None


# ============================================================== kiskac ve hareket planlama
def _pt(v, name) -> tuple:
    if not (isinstance(v, (list, tuple)) and len(v) == 2):
        raise ValueError(f'{name} [y, z] biciminde olmali')
    return (float(v[0]), float(v[1]))


@dataclass(frozen=True)
class Gripper:
    """Kiskac: avuca mafsalli iki cene, her biri kendi mafsali etrafinda iceri doner.

    Cene noktalari mafsala gore (y disari, z arac ekseni boyunca asagi) ve cene ACIKKEN
    verilir; eklem acisi 0 = tam acik, pozitif = kapanma. Sol cene +y tarafindadir, sag cene
    aynasidir. Ayni sayilar URDF'te (ra4.urdf.xacro) cene gorselini de uretir.
    """
    palm_length: float = 0.012          # tool0 -> avuc yuzu (sensor noktasi)
    tcp_offset: float = 0.052           # tool0 -> tutma noktasi
    pivot_half_gap: float = 0.036       # mafsal ekseninin arac eksenine uzakligi
    pivot_drop: float = 0.005           # mafsal ekseni avuc yuzunun ne kadar altinda
    jaw_elbow: tuple = (0.016, 0.011)
    jaw_tip: tuple = (0.016, 0.031)
    jaw_hook: tuple = (0.0105, 0.0376)  # iceri kivrik uc (tirnak)
    jaw_thickness: float = 0.007
    pad_thickness: float = 0.003        # tirnak ucundaki lastik ped
    jaw_travel: float = 0.8             # rad, en fazla kapanma
    jaw_wide_open: float = -0.45        # rad, ardina kadar acik (irkilme, silkeleme)

    @staticmethod
    def _rot(p, a):
        c, s = math.cos(a), math.sin(a)
        return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)

    def pad_corners(self) -> list:
        """Lastik pedin (y, z) koseleri, mafsala gore, cene acikken."""
        ty, tz = self.jaw_tip
        hy, hz = self.jaw_hook
        ln = math.hypot(hy - ty, hz - tz)
        dy, dz = (hy - ty) / ln, (hz - tz) / ln
        ny, nz = -dz, dy
        w = self.jaw_thickness * 1.1 / 2.0
        ey, ez = hy + dy * self.pad_thickness, hz + dz * self.pad_thickness
        return [(hy + ny * w, hz + nz * w), (ey + ny * w, ez + nz * w),
                (ey - ny * w, ez - nz * w), (hy - ny * w, hz - nz * w)]

    def contact_point(self, angle: float) -> tuple:
        """Cene 'angle' kadar kapaliyken pedin arac eksenine en yakin noktasi:
        (eksene uzaklik, tool0'dan arac ekseni boyunca derinlik)."""
        pts = [self._rot(p, angle) for p in self.pad_corners()]
        y, z = min(pts, key=lambda q: q[0])
        return self.pivot_half_gap + y, self.palm_length + self.pivot_drop + z

    def inner_half_gap(self, angle: float) -> float:
        return self.contact_point(angle)[0]

    def close_command(self, object_radius: float, squeeze: float = 0.001) -> float:
        """Ceneleri nesneye degecek kadar (+ hafif sikma) kapatan eklem acisi (rad)."""
        target = object_radius - squeeze
        if self.inner_half_gap(0.0) <= target:
            return 0.0
        if self.inner_half_gap(self.jaw_travel) > target:
            return self.jaw_travel
        lo, hi = 0.0, self.jaw_travel
        for _ in range(50):                # ic bosluk aci arttikca azalir: ikiye bolme
            mid = (lo + hi) / 2.0
            if self.inner_half_gap(mid) > target:
                lo = mid
            else:
                hi = mid
        return hi


def load_gripper(geometry_path: str) -> Gripper:
    with open(geometry_path, 'r', encoding='utf-8') as f:
        g = yaml.safe_load(f).get('gripper') or {}
    try:
        grip = Gripper(palm_length=float(g['palm_length']), tcp_offset=float(g['tcp_offset']),
                       pivot_half_gap=float(g['pivot_half_gap']),
                       pivot_drop=float(g['pivot_drop']),
                       jaw_elbow=_pt(g['jaw_elbow'], 'jaw_elbow'),
                       jaw_tip=_pt(g['jaw_tip'], 'jaw_tip'),
                       jaw_hook=_pt(g['jaw_hook'], 'jaw_hook'),
                       jaw_thickness=float(g['jaw_thickness']),
                       pad_thickness=float(g['pad_thickness']),
                       jaw_travel=float(g['jaw_travel']),
                       jaw_wide_open=float(g.get('jaw_wide_open', -0.45)))
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'geometry.yaml gripper bolumu eksik/hatali: {exc}') from exc
    if not 0.0 < grip.jaw_travel <= 1.5 or grip.pivot_half_gap <= 0.0:
        raise ValueError('geometry.yaml gripper: jaw_travel (0, 1.5] rad, pivot_half_gap > 0 olmali')
    if not -1.0 <= grip.jaw_wide_open < 0.0:
        raise ValueError('geometry.yaml gripper: jaw_wide_open [-1.0, 0) rad olmali')
    return grip


@dataclass(frozen=True)
class MotionHeights:
    """Hareket yukseklikleri (m)."""
    approach: float = 0.16       # sensorun nesne ustune mesafesi (menzil disi)
    probe: float = 0.02          # olcum: sensor nesneye 2 cm (acik ceneler nesnenin iki yaninda)
    grasp_ratio: float = 0.5     # TCP (cene temas noktasi) nesne boyunun ortasinda
    transport_z: float = 0.23    # tasima sirasinda TCP yuksekligi (dunyada)
    retreat: float = 0.25        # refleks sonrasi sensorun nesne ustune mesafesi
    retreat_back: float = 0.12   # refleksle tabana dogru yatay cekilme


@dataclass(frozen=True)
class GripStyle:
    """Tutulan kademeye gore kiskac davranisi; uc kademe gozle ayirt edilir.

    Insan benzetmesi: soguk nesne (or. soguk icecek) derinden ve sikica kavranir, yavas
    tasinir; ilik nesne normal tutulur; sicak nesne (or. sicak fincan) avucu/sensoru korumak
    icin yalnizca tirnak uclariyla ust kenarindan tutulur, temas suresini kisaltmak icin hizli
    tasinir ve birakilinca ceneler silkelenir."""
    grasp_ratio: float          # cene temas yuksekligi / nesne boyu (buyuk = daha ustten)
    close_time: float           # cenelerin kapanma suresi (s); 0 = aninda
    open_time: float            # birakirken acilma suresi (s); 0 = aninda
    carry_speed: float          # tasima/kaldirma hiz carpani
    shake_after_release: bool   # birakinca ceneleri silkele


GRIP_STYLES = {
    'cold': GripStyle(grasp_ratio=0.50, close_time=1.2, open_time=1.0, carry_speed=0.7,
                      shake_after_release=False),
    'warm': GripStyle(grasp_ratio=0.65, close_time=0.5, open_time=0.5, carry_speed=1.0,
                      shake_after_release=False),
    'hot': GripStyle(grasp_ratio=0.85, close_time=0.0, open_time=0.0, carry_speed=1.4,
                     shake_after_release=True),
}


def jaw_ramp(start: float, end: float, duration: float, dt: float = 0.1) -> list:
    """Ceneyi 'duration' s'de start'tan end'e goturen (zaman, aci) noktalari."""
    if duration <= 0.0:
        return [(0.0, end)]
    n = max(1, int(round(duration / dt)))
    return [(duration * k / n, start + (end - start) * k / n) for k in range(1, n + 1)]


def jaw_shake(t0: float, wide: float, closed: float, count: int, half: float) -> list:
    """t0'dan baslayarak 'count' kez ardina kadar acip kapatma (silkeleme/takirdama)."""
    pts = []
    for i in range(count * 2):
        pts.append((t0 + i * half, closed if i % 2 == 0 else wide))
    return pts


def _tcp_z_for_sensor(obj_top: float, clearance: float, grip: Gripper) -> float:
    """Arac dik asagi bakarken sensor nesneye 'clearance' uzaktaysa TCP'nin dunya z'si."""
    return obj_top + clearance + grip.palm_length - grip.tcp_offset


def object_center_offset(obj: ThermalObject, heights: MotionHeights) -> float:
    """Tutulan nesnenin merkezinin TCP'den arac ekseni boyunca (asagi) uzakligi."""
    return heights.grasp_ratio * obj.height - obj.height / 2.0


def plan_object_targets(obj: ThermalObject, geom, grip: Gripper,
                        heights: MotionHeights = MotionHeights()):
    """Bir nesne icin eklem hedefleri (arac dik asagi, IK hedefi TCP). Ulasilamazsa ValueError."""
    from ra4_control.kinematics import inverse_kinematics

    def ik(x, y, z):
        return inverse_kinematics(x, y, z, math.pi, geom, tool_offset=grip.tcp_offset)
    r = math.hypot(obj.x, obj.y)
    ux, uy = (obj.x / r, obj.y / r) if r > 1e-9 else (1.0, 0.0)
    r_back = max(0.25, r - heights.retreat_back)
    return {
        'approach': ik(obj.x, obj.y, _tcp_z_for_sensor(obj.top_z, heights.approach, grip)),
        'probe': ik(obj.x, obj.y, _tcp_z_for_sensor(obj.top_z, heights.probe, grip)),
        'grasp': ik(obj.x, obj.y, obj.z0 + heights.grasp_ratio * obj.height),
        'lift': ik(obj.x, obj.y, heights.transport_z),
        'retreat': ik(ux * r_back, uy * r_back,
                      _tcp_z_for_sensor(obj.top_z, heights.retreat, grip)),
    }


def plan_place_targets(slot_xy, zone: Zone, obj_height: float, geom, grip: Gripper,
                       heights: MotionHeights = MotionHeights()):
    """Bolge yuvasi icin eklem hedefleri: ustunde (tasima), birakma, birakip kalkma."""
    from ra4_control.kinematics import inverse_kinematics

    def ik(z):
        return inverse_kinematics(slot_xy[0], slot_xy[1], z, math.pi, geom,
                                  tool_offset=grip.tcp_offset)
    return {
        'above': ik(heights.transport_z),
        'place': ik(zone.thickness + heights.grasp_ratio * obj_height),
    }


def with_position(obj: ThermalObject, x: float, y: float, z0: float) -> ThermalObject:
    return replace(obj, x=x, y=y, z0=z0)
