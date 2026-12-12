"""RA4 sicaklik refleksi: ROS'tan bagimsiz cekirdek (sensor modeli, filtre, karar mantigi).

Node'lar (virtual_thermo_sensor, thermal_reflex, thermal_eval) bu modulu kullanir.
ROS gerektirmedigi icin birim testleri dogrudan pytest ile calisir.

Sanal sensor modeli
-------------------
Sensor uc efektordedir (tool0). Algilama alanindaki EN YAKIN nesnenin sicakligini,
mesafeyle ustel olarak sonumlenen bir agirlikla hisseder:

    d          = uc efektorun nesne yuzeyine en kisa mesafesi (silindir)
    w(d)       = exp(-d / lambda)                      (d <= R_algilama)
    T_gercek   = T_ortam + (T_nesne - T_ortam) * w(d)
    T_olculen  = T_gercek + n,   n ~ N(0, sigma^2)     (Gauss gurultusu)

d > R_algilama ise olcum gecersizdir (NaN yayinlanir).

Gurultuye dayaniklilik
----------------------
1) 1 boyutlu Kalman filtresi (tahmin + guncelleme, "2 adimli"):
       tahmin   : x- = x,           P- = P + Q          (sicaklik rastgele yuruyus)
       guncelle : K = P-/(P- + R),  x = x- + K(z - x-), P = (1 - K)P-
2) Esik etrafinda histerezis: "sicak"a giris 45 C, cikis 42 C; "soguk"a giris 15 C, cikis 18 C.
3) Onay sayaci: bir durum degisikligi icin esigin art arda N olcumde asilmasi gerekir.
"""
from __future__ import annotations

import math
import random
import re
from dataclasses import dataclass, field
from typing import Iterable, Optional, Sequence

import yaml

LABELS = ('hot', 'cold', 'warm')
LABELS_TR = {'hot': 'SICAK', 'cold': 'SOGUK', 'warm': 'ILIK', 'unknown': 'OLCUM YOK'}
_NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]{0,31}$')
MAX_OBJECTS = 20
MAX_SCENE_BYTES = 64 * 1024

# Senaryo uretecinin sinif basina sicaklik araliklari (C). Esiklerden (15 / 45 C)
# bilerek uzak tutuldu: boylece "dogru cevap" tartismasiz olur.
CLASS_TEMPERATURE_RANGES = {
    'hot': (70.0, 95.0),
    'cold': (-15.0, 0.0),
    'warm': (28.0, 36.0),
}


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

    @property
    def top_z(self) -> float:
        return self.height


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
            radius=_finite(o.get('radius', 0.035), f'{oname}.radius', 0.01, 0.10),
            height=_finite(o.get('height', 0.08), f'{oname}.height', 0.02, 0.20),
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
                   r_min: float = 0.36, r_max: float = 0.50, min_separation: float = 0.20,
                   radius: float = 0.035, height: float = 0.08,
                   reachable=None, max_tries: int = 5000) -> Scene:
    """Rastgele (ama seed ile tekrarlanabilir) bir senaryo uretir.

    counts: sinif basina nesne sayisi, varsayilan {hot: 2, cold: 2, warm: 2}.
    reachable: istege bagli fonksiyon (x, y) -> bool; robotun o konumu isleyebilmesini dogrular.
    Nesneler r_min..r_max halkasina, birbirinden en az min_separation uzakliga yerlestirilir;
    boylece bir nesne olculurken komsusu sensor menziline girmez.
    """
    counts = counts or {'hot': 2, 'cold': 2, 'warm': 2}
    labels = [lab for lab in LABELS for _ in range(int(counts.get(lab, 0)))]
    if not 1 <= len(labels) <= MAX_OBJECTS:
        raise ValueError('Toplam nesne sayisi 1..20 olmali')
    rng = random.Random(seed)
    rng.shuffle(labels)
    placed: list = []
    tries = 0
    while len(placed) < len(labels):
        tries += 1
        if tries > max_tries:
            raise RuntimeError('Nesneler yerlestirilemedi; halka ya da ayrim mesafesini gevset')
        r = math.sqrt(rng.uniform(r_min ** 2, r_max ** 2))
        a = rng.uniform(-math.radians(170), math.radians(170))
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


# ============================================================== sensor modeli
def surface_distance(p: Sequence[float], obj: ThermalObject) -> float:
    """Noktanin zemin uzerinde duran silindirin yuzeyine en kisa mesafesi (iceride 0)."""
    px, py, pz = (float(v) for v in p)
    dr = max(0.0, math.hypot(px - obj.x, py - obj.y) - obj.radius)
    if pz > obj.height:
        dz = pz - obj.height
    elif pz < 0.0:
        dz = -pz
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


NORMAL, HOT, COLD = 'normal', 'hot', 'cold'


class HysteresisClassifier:
    """Esik + histerezis + onay sayaci ile NORMAL / HOT / COLD durumlari."""

    def __init__(self, hot_on=45.0, hot_off=42.0, cold_on=15.0, cold_off=18.0, confirm=4):
        if not (cold_on < cold_off < hot_off < hot_on):
            raise ValueError('Esikler cold_on < cold_off < hot_off < hot_on olmali')
        if not 1 <= int(confirm) <= 100:
            raise ValueError('confirm 1..100 olmali')
        self.hot_on, self.hot_off = hot_on, hot_off
        self.cold_on, self.cold_off = cold_on, cold_off
        self.confirm = int(confirm)
        self.reset()

    def reset(self):
        self.state = NORMAL
        self._count = 0

    def _count_if(self, cond: bool) -> bool:
        self._count = self._count + 1 if cond else 0
        if self._count >= self.confirm:
            self._count = 0
            return True
        return False

    def update(self, t: float) -> str:
        if self.state == NORMAL:
            if t >= self.hot_on:
                if self._count_if(True):
                    self.state = HOT
            elif t <= self.cold_on:
                if self._count_if(True):
                    self.state = COLD
            else:
                self._count = 0
        elif self.state == HOT:
            if self._count_if(t < self.hot_off):
                self.state = NORMAL
        elif self.state == COLD:
            if self._count_if(t > self.cold_off):
                self.state = NORMAL
        return self.state


class ProbeMonitor:
    """Bir nesneye yaklasirken gelen olcumleri isler ve karar verir.

    add() su degerlerden birini dondurur:
      'hot' / 'cold' : filtrelenmis sicaklik esigi onayli asti -> refleks (inis sirasinda bile)
      'warm'         : olcum yuksekligine inildi, settle_samples gecerli olcum toplandi,
                       durum hala NORMAL
      None           : henuz karar yok
    """

    def __init__(self, kalman: Kalman1D, classifier: HysteresisClassifier,
                 settle_samples: int = 20):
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
        state = self.classifier.update(self.estimate)
        if state == HOT:
            return 'hot'
        if state == COLD:
            return 'cold'
        if at_bottom:
            self.settled += 1
            if self.settled >= self.settle_samples:
                return 'warm'
        return None


# ============================================================== hareket planlama
@dataclass(frozen=True)
class ProbeHeights:
    """Uc efektorun (tool0) nesne ustune olan mesafeleri (m)."""
    approach: float = 0.16   # sensor menzilinin disi: yolculukta olcum gecersiz
    probe: float = 0.02      # olcum yuksekligi (tool0 kuresi nesneye 8 mm kalir)
    touch: float = 0.014     # ilik nesneyi "tutma" yuksekligi
    retreat: float = 0.25    # refleks sonrasi geri cekilme yuksekligi
    retreat_back: float = 0.12  # refleksle tabana dogru ne kadar cekilsin (yatay)


def plan_joint_targets(obj: ThermalObject, geom, heights: ProbeHeights = ProbeHeights()):
    """Bir nesne icin eklem hedeflerini (arac dik asagi) hesaplar. Ulasilamazsa ValueError."""
    from ra4_control.kinematics import inverse_kinematics
    down = math.pi
    r = math.hypot(obj.x, obj.y)
    ux, uy = (obj.x / r, obj.y / r) if r > 1e-9 else (1.0, 0.0)
    top = obj.top_z
    r_back = max(0.25, r - heights.retreat_back)
    return {
        'approach': inverse_kinematics(obj.x, obj.y, top + heights.approach, down, geom),
        'probe': inverse_kinematics(obj.x, obj.y, top + heights.probe, down, geom),
        'touch': inverse_kinematics(obj.x, obj.y, top + heights.touch, down, geom),
        'retreat': inverse_kinematics(ux * r_back, uy * r_back, top + heights.retreat, down, geom),
    }
