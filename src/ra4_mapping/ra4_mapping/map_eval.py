"""Uretilen haritayi gercek haritayla karsilastirma.

Gercek harita her zaman duzen dosyasindan, karsilastirilan haritanin izgarasinda (ayni
cozunurluk, orijin, boyut) yeniden uretilir; boylece farkli cozunurlukler adil karsilastirilir.

Olcutler (hucre sayilari trinary haritalar uzerinden):
  kapsama            : gercekte bos olan alanin haritada bilinen (bos/dolu) kismi
  bos_dogrulugu      : haritada bos denen hucrelerin gercekte de bos olani
  dolu_kesinlik      : haritada dolu denen hucrelerin, tol hucre icinde gercek engele denk gelen
  dolu_duyarlilik    : gercek engel yuzeyi hucrelerinin, tol hucre icinde haritada dolu olani
  F1                 : kesinlik ve duyarliligin harmonik ortalamasi
  hucre_dogrulugu    : her ikisinde de bilinen hucrelerde durum (bos/dolu) uyusmasi
  ort/maks hata (cm) : haritadaki dolu hucre merkezinin en yakin gercek dolu hucre merkezine
                       uzakligi
"""
from __future__ import annotations

import numpy as np

from ra4_mapping.layout import GridSpec, Layout, ground_truth_grid


def dilate(mask: np.ndarray, k: int = 1) -> np.ndarray:
    """8-komsulukla k hucre genisletme (scipy gerektirmez)."""
    out = mask.copy()
    for _ in range(k):
        m = out.copy()
        m[1:, :] |= out[:-1, :]
        m[:-1, :] |= out[1:, :]
        m[:, 1:] |= out[:, :-1]
        m[:, :-1] |= out[:, 1:]
        m[1:, 1:] |= out[:-1, :-1]
        m[:-1, :-1] |= out[1:, 1:]
        m[1:, :-1] |= out[:-1, 1:]
        m[:-1, 1:] |= out[1:, :-1]
        out = m
    return out


def _surface(occ: np.ndarray, free: np.ndarray) -> np.ndarray:
    """Bos hucreye 4-komsu olan dolu hucreler: lazerin gorebilecegi engel yuzeyi."""
    adj = np.zeros_like(free)
    adj[1:, :] |= free[:-1, :]
    adj[:-1, :] |= free[1:, :]
    adj[:, 1:] |= free[:, :-1]
    adj[:, :-1] |= free[:, 1:]
    return occ & adj


def _nearest_dist(src_xy: np.ndarray, dst_xy: np.ndarray, chunk=2000) -> np.ndarray:
    if src_xy.size == 0 or dst_xy.size == 0:
        return np.zeros(0)
    out = np.empty(len(src_xy))
    for i in range(0, len(src_xy), chunk):
        d = src_xy[i:i + chunk, None, :] - dst_xy[None, :, :]
        out[i:i + chunk] = np.sqrt((d ** 2).sum(-1)).min(axis=1)
    return out


def compare(built: np.ndarray, resolution: float, origin_xy, layout: Layout, tol_cells: int = 1):
    """built: trinary izgara (-1/0/100), satir = y. Olcut sozlugu ve gercek izgarayi dondurur."""
    spec = GridSpec(resolution, origin_xy[0], origin_xy[1], built.shape[1], built.shape[0])
    gt = ground_truth_grid(layout, spec)
    b_occ, b_free = built == 100, built == 0
    g_occ, g_free = gt == 100, gt == 0
    g_surf = _surface(g_occ, g_free)
    tp_occ = b_occ & dilate(g_occ, tol_cells)
    found_surf = g_surf & dilate(b_occ, tol_cells)
    prec = tp_occ.sum() / max(b_occ.sum(), 1)
    rec = found_surf.sum() / max(g_surf.sum(), 1)
    known_both = (built >= 0) & (gt >= 0)
    agree = known_both & (built == gt)
    ys, xs = np.nonzero(b_occ)
    gy, gx = np.nonzero(g_surf)
    dist = _nearest_dist(np.c_[xs, ys].astype(float), np.c_[gx, gy].astype(float)) * resolution
    metrics = {
        'cozunurluk_m': resolution,
        'kapsama': float((g_free & (built >= 0)).sum() / max(g_free.sum(), 1)),
        'bos_dogrulugu': float((b_free & g_free).sum() / max(b_free.sum(), 1)),
        'dolu_kesinlik': float(prec),
        'dolu_duyarlilik': float(rec),
        'F1': float(2 * prec * rec / max(prec + rec, 1e-12)),
        'hucre_dogrulugu': float(agree.sum() / max(known_both.sum(), 1)),
        'ort_hata_cm': float(dist.mean() * 100) if dist.size else float('nan'),
        'maks_hata_cm': float(dist.max() * 100) if dist.size else float('nan'),
        'bilinen_alan_m2': float((built >= 0).sum() * resolution ** 2),
        'dolu_hucre': int(b_occ.sum()), 'bos_hucre': int(b_free.sum()),
    }
    return metrics, gt


def diff_image(built: np.ndarray, gt: np.ndarray, tol_cells: int = 1) -> np.ndarray:
    """Karsilastirma goruntusu (RGB, satir = y):
    siyah dogru engel, kirmizi yanlis engel, mavi kacirilan engel yuzeyi, beyaz dogru bos,
    turuncu gercekte dolu iken bos denen, acik gri bilinmiyor, sari kesfedilmemis bos alan."""
    b_occ, b_free = built == 100, built == 0
    g_occ, g_free = gt == 100, gt == 0
    img = np.full(built.shape + (3,), 0.80)
    img[g_free & (built < 0)] = (1.0, 0.95, 0.70)
    img[b_free & g_free] = (1.0, 1.0, 1.0)
    img[b_free & g_occ] = (1.0, 0.55, 0.0)
    missed = _surface(g_occ, g_free) & ~dilate(b_occ, tol_cells)
    img[missed] = (0.15, 0.35, 0.95)
    near = dilate(g_occ, tol_cells)
    img[b_occ & near] = (0.0, 0.0, 0.0)
    img[b_occ & ~near] = (0.90, 0.10, 0.10)
    return img


DIFF_LEGEND = [((0, 0, 0), 'doğru engel'), ((0.9, 0.1, 0.1), 'yanlış engel'),
               ((0.15, 0.35, 0.95), 'kaçırılan engel'), ((1.0, 0.55, 0.0), 'dolu iken boş'),
               ((1.0, 0.95, 0.70), 'keşfedilmemiş boş alan'), ((0.8, 0.8, 0.8), 'bilinmiyor')]
