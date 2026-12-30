#!/usr/bin/env python3
"""AgileX Universal Master Arm (UMA) 고정판 + M5 볼트/너트 STL 생성기.

치수 출처: AgileX "Six-Axis Universal Master Arm User Manual" 5.1.1 베이스 치수도
  https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/vycs12k6g00pg27r

단위 mm. 판 좌표: X = 좌우, Y = 앞뒤(+Y가 USB 포트 쪽), Z = 위. 판 바닥이 Z=0.

사용:  python3 make_uma_mount.py      # out/ 에 STL + 미리보기 PNG 생성
"""
from __future__ import annotations

import math
import struct
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, Manifold

# ─────────────────────────────────────────────────────────────────────────────
# UMA 베이스 (공식 치수도 값). 도면 좌표: 원점 = 본체 사각형의 포트 쪽 모서리,
# x = 돌출부 방향, y = 핸들 거치대 방향. 도면은 매뉴얼 그림(왼팔용)의 윗면도와 일치.
# ─────────────────────────────────────────────────────────────────────────────
UMA = dict(
    main_w=95.0, main_d=80.0,          # 본체 사각형
    total_w=145.5, total_d=109.3,      # 전체 외곽
    lobe_y0=109.3 - 91.8,              # 돌출부가 포트 쪽에서 물러난 거리 (=17.5)
    step_x=105.49,                     # 핸들 쪽으로 튀어나온 부분의 시작 x
    slot_x=(12.5, 12.5 + 68.75),       # 고정 슬롯 중심 x  (간격 68.75)
    slot_y=(5.0, 75.0),                # 고정 슬롯 중심 y  (간격 70.00)
    slot_w=5.5,                        # 슬롯 폭 (R2.75) → M5까지 통과
    slot_len=8.2,                      # 슬롯 길이: 도면 그림에서 읽은 근사값 (미리보기 전용)
    flange_t=3.0,                      # 베이스 판 두께: 그림에서 본 추정값 (미리보기 전용)
)
CX, CY = UMA["total_w"] / 2, UMA["total_d"] / 2

# ─────────────────────────────────────────────────────────────────────────────
# 고정판 설정 (조정 가능)
# ─────────────────────────────────────────────────────────────────────────────
P = dict(
    plate_t=10.0,             # 판 두께
    ear_w=28.0,               # 좌우 날개 폭 (C클램프 자리 + 책상 나사 구멍)
    margin_y=6.0,             # 앞뒤 여유
    plate_corner_r=8.0,
    chamfer=1.0,              # 윗면 모서리 모따기

    # UMA 고정: 위에서 M5 볼트 → 판 아랫면 육각 포켓 속 M5 너트
    bolt_hole_d=5.6,          # 볼트 관통 구멍
    nut_pocket_af=8.4,        # 육각 포켓 대변 거리 (M5 너트 8.0 + 여유)
    nut_pocket_depth=6.0,
    bridge_skin=0.25,         # 포켓 천장을 깨끗이 뽑기 위한 1레이어 막 (조립 때 볼트로 뚫음)

    # 위치결정 턱: 베이스 가장자리 5곳을 잡아 옆으로 밀리지 않게 함
    tab_h=3.0, tab_t=2.5, tab_gap=0.5,

    # 책상 고정용 접시머리 나사 구멍 (네 귀퉁이)
    desk_hole_d=4.5, desk_csk_d=9.0, desk_hole_inset=10.0,
)

# 출력용 M5 볼트/너트
F = dict(
    d=5.0, pitch=0.8,
    bolt_len=12.0,            # 머리 아래 길이. 베이스 판 두께 2~5mm 범위에서 판 밑으로 안 나옴
    bolt_r_off=-0.10,         # 볼트 나사산 반경 보정 (출력 공차)
    nut_r_off=+0.18,          # 너트 나사산 반경 보정
    hex_af=8.0, head_h=3.6, flange_d=10.0, flange_h=1.2,
    nut_h=5.6,
)

SEG = 96


# ─────────────────────────────────────────────────────────────────────────────
# 형상 도우미
# ─────────────────────────────────────────────────────────────────────────────
def rect_d(x0: float, x1: float, y0: float, y1: float) -> CrossSection:
    """도면 좌표의 사각형 → 판 좌표 단면."""
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0 - CX, CY - y1))


def pt_d(x: float, y: float) -> tuple[float, float]:
    return (x - CX, CY - y)


def rrect(w: float, d: float, r: float) -> CrossSection:
    core = CrossSection.square((w - 2 * r, d - 2 * r), center=True)
    return core.offset(r, quality=SEG) if r > 0 else core


def slab(cs: CrossSection, z0: float, z1: float) -> Manifold:
    return Manifold.extrude(cs, z1 - z0).translate((0, 0, z0))


def cyl(d: float, z0: float, z1: float, x: float = 0, y: float = 0, d_top: float | None = None) -> Manifold:
    r1 = d / 2
    r2 = r1 if d_top is None else d_top / 2
    return Manifold.cylinder(z1 - z0, r1, r2, SEG).translate((x, y, z0))


def hexagon(af: float) -> CrossSection:
    return CrossSection.circle(af / math.sqrt(3), 6)


def uma_footprint() -> CrossSection:
    """UMA 베이스 바닥 외곽선 (판 좌표, 왼팔용 기준)."""
    u = UMA
    fp = (rect_d(0, u["main_w"], 0, u["main_d"])
          + rect_d(u["main_w"] - 1, u["total_w"], u["lobe_y0"], u["main_d"])
          + rect_d(u["step_x"], u["total_w"], u["main_d"] - 1, u["total_d"]))
    # 핸들 쪽 돌출부의 큰 라운드(R≈10)와 나머지 모서리 라운드(R≈3) — 도면 그림에서 읽은 근사값
    r = 10.0
    fp = fp - rect_d(u["step_x"], u["step_x"] + r, u["total_d"] - r, u["total_d"])
    fp = fp + CrossSection.circle(r, SEG).translate(pt_d(u["step_x"] + r, u["total_d"] - r))
    fp = fp.offset(-3, quality=SEG).offset(3, quality=SEG)
    fp = fp.offset(3, quality=SEG).offset(-3, quality=SEG)
    return fp


def slot_centers() -> list[tuple[float, float]]:
    return [pt_d(x, y) for y in UMA["slot_y"] for x in UMA["slot_x"]]


def letter(ch: str) -> CrossSection:
    """6.5 x 10 mm 블록 글자 (L, R)."""
    sq = lambda x0, x1, y0, y1: CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))
    if ch == "L":
        return sq(0, 2, 0, 10) + sq(0, 6.5, 0, 2)
    bowl = sq(0, 6.5, 4, 10) - sq(2, 4.5, 6, 8)
    leg = CrossSection([[(2.2, 4.2), (4.6, 0), (6.8, 0), (4.4, 4.2)]])
    return sq(0, 2, 0, 10) + bowl + leg


# ─────────────────────────────────────────────────────────────────────────────
# 고정판
# ─────────────────────────────────────────────────────────────────────────────
def build_plate(side: str = "left") -> tuple[Manifold, dict]:
    t, c, eps = P["plate_t"], P["chamfer"], 0.01
    W = UMA["total_w"] + 2 * P["ear_w"]
    D = UMA["total_d"] + 2 * P["margin_y"]

    lower = slab(rrect(W, D, P["plate_corner_r"]), 0, t - c)
    top = slab(rrect(W - 2 * c, D - 2 * c, P["plate_corner_r"] - c), t - eps, t)
    plate = Manifold.batch_hull([lower, top])

    # 위치결정 턱 (도면 좌표로 정의: 가장자리에서 tab_gap 만큼 띄움)
    g, th = P["tab_gap"], P["tab_t"]
    u = UMA
    tabs = [
        rect_d(-g - th, -g, 28, 52),                                    # 본체 왼쪽 변
        rect_d(u["total_w"] + g, u["total_w"] + g + th, 45, 80),         # 돌출부 바깥 변
        rect_d(30, 65, u["main_d"] + g, u["main_d"] + g + th),           # 본체 핸들 쪽 변
        rect_d(120, 138, u["total_d"] + g, u["total_d"] + g + th),       # 돌출부 핸들 쪽 변
        rect_d(112, 138, u["lobe_y0"] - g - th, u["lobe_y0"] - g),       # 돌출부 포트 쪽 변
    ]
    for cs in tabs:
        plate += slab(cs, t - eps, t + P["tab_h"])

    # UMA 고정 볼트 구멍 + 아랫면 너트 포켓 (+ 1레이어 브리지 막)
    pd = P["nut_pocket_depth"]
    for (x, y) in slot_centers():
        plate -= cyl(P["bolt_hole_d"], pd + P["bridge_skin"], t + 1, x, y)
        plate -= slab(hexagon(P["nut_pocket_af"]).translate((x, y)), -1, pd)

    # 책상 고정용 접시머리 구멍
    hx, hy = W / 2 - P["desk_hole_inset"], D / 2 - P["desk_hole_inset"]
    r_csk, r_thru = P["desk_csk_d"] / 2, P["desk_hole_d"] / 2
    depth = r_csk - r_thru
    desk_pts = [(-hx, -hy), (-hx, hy), (hx, -hy), (hx, hy)]
    for (x, y) in desk_pts:
        plate -= cyl(P["desk_hole_d"], -1, t + 1, x, y)
        plate -= cyl(P["desk_hole_d"], t - depth, t + eps, x, y, d_top=P["desk_csk_d"] + 2 * eps)

    if side == "right":
        plate = plate.mirror((1, 0, 0))

    # 좌/우 표시 (왼쪽 날개에 음각 0.6mm)
    mark = letter("L" if side == "left" else "R").translate((-W / 2 + P["ear_w"] / 2 - 3.25 - 1.5, -5))
    plate -= slab(mark, t - 0.6, t + 1)

    return plate, dict(W=W, D=D, t=t, desk_pts=desk_pts)


def build_uma_ghost(side: str = "left") -> Manifold:
    """미리보기용 UMA 베이스 판(슬롯 포함). 출력물 아님."""
    t = P["plate_t"]
    fp = uma_footprint()
    sl = UMA["slot_len"] - UMA["slot_w"]
    for (x, y) in slot_centers():
        fp -= CrossSection.square((sl, 0.01), center=True).offset(UMA["slot_w"] / 2, quality=48).translate((x, y))
    g = slab(fp, t + 0.05, t + 0.05 + UMA["flange_t"])
    return g.mirror((1, 0, 0)) if side == "right" else g


# ─────────────────────────────────────────────────────────────────────────────
# M5 볼트 / 너트 (ISO 미터 나사, 오른나사)
# ─────────────────────────────────────────────────────────────────────────────
def thread_solid(d: float, pitch: float, length: float, r_off: float = 0.0,
                 seg: int = 72, div_per_turn: int = 36) -> Manifold:
    """z=0..length 의 나사산 솔리드. 단면을 1피치당 360° 비틀어 올려 나선을 만든다."""
    H = math.sqrt(3) / 2 * pitch
    r_maj = d / 2 + r_off
    r_min = d / 2 - 0.625 * H + r_off
    pts = []
    for i in range(seg):
        u = i / seg
        up = min(u, 1 - u)                     # 산 꼭대기 중심에서의 거리 (0..0.5 피치)
        if up <= 1 / 16:
            r = r_maj                          # 산 평탄부 P/8
        elif up <= 6 / 16:
            r = r_maj - (up - 1 / 16) / (5 / 16) * (r_maj - r_min)   # 30° 플랭크
        else:
            r = r_min                          # 골 평탄부 P/4
        a = 2 * math.pi * u
        pts.append((r * math.cos(a), r * math.sin(a)))
    turns = length / pitch
    return Manifold.extrude(CrossSection([pts]), length, int(math.ceil(turns * div_per_turn)), 360.0 * turns)


def hex_body(af: float, h: float, chamfer_bottom: float = 0.5, chamfer_top: float = 0.0) -> Manifold:
    R = af / math.sqrt(3)
    body = Manifold.extrude(hexagon(af), h)
    parts = [Manifold.cylinder(h - chamfer_bottom - chamfer_top, R + 0.01, R + 0.01, SEG).translate((0, 0, chamfer_bottom))]
    if chamfer_bottom > 0:
        parts.append(Manifold.cylinder(0.01, R - chamfer_bottom, R - chamfer_bottom, SEG))
    if chamfer_top > 0:
        parts.append(Manifold.cylinder(0.01, R - chamfer_top, R - chamfer_top, SEG).translate((0, 0, h - 0.01)))
    return body ^ Manifold.batch_hull(parts)


def build_bolt() -> Manifold:
    """출력 자세 그대로: 머리가 바닥(Z=0), 나사가 위로."""
    hh, fh, fd, L = F["head_h"], F["flange_h"], F["flange_d"], F["bolt_len"]
    head = hex_body(F["hex_af"], hh + 0.01)
    # 플랜지: 육각 머리에서 45°로 퍼져 올라가 서포트 없이 출력됨
    flare = cyl(F["hex_af"], hh - (fd - F["hex_af"]) / 2, hh, d_top=fd)
    flange = cyl(fd, hh, hh + fh)
    r_maj = F["d"] / 2 + F["bolt_r_off"]
    th = thread_solid(F["d"], F["pitch"], L + 0.01, F["bolt_r_off"])
    tip = 0.6
    limit = Manifold.batch_hull([
        Manifold.cylinder(L - tip, r_maj + 0.01, r_maj + 0.01, SEG),
        Manifold.cylinder(0.01, r_maj - tip, r_maj - tip, SEG).translate((0, 0, L)),
    ])
    th = (th ^ limit).translate((0, 0, hh + fh - 0.01))
    return head + flare + flange + th


def build_nut() -> Manifold:
    h = F["nut_h"]
    body = hex_body(F["hex_af"], h, 0.4, 0.4)
    tap = thread_solid(F["d"], F["pitch"], h + 2, F["nut_r_off"]).translate((0, 0, -1))
    r_maj = F["d"] / 2 + F["nut_r_off"]
    lead = 0.5
    cone_b = Manifold.cylinder(lead + 0.01, r_maj + 0.2, r_maj - lead + 0.2, SEG).translate((0, 0, -0.01))
    cone_t = Manifold.cylinder(lead + 0.01, r_maj - lead + 0.2, r_maj + 0.2, SEG).translate((0, 0, h - lead))
    return body - tap - cone_b - cone_t


# ─────────────────────────────────────────────────────────────────────────────
# STL 저장 / 검사
# ─────────────────────────────────────────────────────────────────────────────
def mesh_arrays(m: Manifold) -> tuple[np.ndarray, np.ndarray]:
    mesh = m.to_mesh()
    return (np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3],
            np.asarray(mesh.tri_verts, dtype=np.int64))


def write_stl(m: Manifold, path: Path) -> None:
    v, f = mesh_arrays(m)
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0)
    rec = np.zeros(len(f), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as fh:
        fh.write(b"UMA mount - generated by make_uma_mount.py".ljust(80, b" "))
        fh.write(struct.pack("<I", len(f)))
        fh.write(rec.tobytes())


def check(m: Manifold, name: str) -> None:
    (x0, y0, z0, x1, y1, z1) = m.bounding_box()
    print(f"[{name}] status={m.status().name} tris={m.num_tri()} genus={m.genus()} "
          f"size={x1 - x0:.1f} x {y1 - y0:.1f} x {z1 - z0:.1f} mm  volume={m.volume() / 1000:.2f} cm3")


# ─────────────────────────────────────────────────────────────────────────────
# 미리보기 렌더러 (z-버퍼, 직교 투영, 외곽선)
# ─────────────────────────────────────────────────────────────────────────────
def render(parts, path: Path, az=35.0, el=28.0, size=(1500, 1050), ss=2, bg=(246, 247, 249)):
    """parts: [(Manifold, (r,g,b)), ...]"""
    from PIL import Image

    W, H = size[0] * ss, size[1] * ss
    a, e = math.radians(az), math.radians(el)
    fwd = np.array([math.cos(e) * math.sin(a), -math.cos(e) * math.cos(a), math.sin(e)])
    right = np.array([math.cos(a), math.sin(a), 0.0])
    up = np.cross(fwd, right)
    R = np.stack([right, up, fwd])
    light = np.array([0.35, 0.45, 0.82])
    light /= np.linalg.norm(light)

    data = []
    for m, col in parts:
        v, f = mesh_arrays(m)
        data.append((v @ R.T, f, np.array(col, float)))
    allv = np.vstack([d[0] for d in data])
    mn, mx = allv.min(0), allv.max(0)
    scale = 0.9 * min(W / (mx[0] - mn[0]), H / (mx[1] - mn[1]))
    cx, cy = (mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2

    zbuf = np.full((H, W), -1e18)
    nbuf = np.zeros((H, W, 3), dtype=np.float32)
    img = np.empty((H, W, 3))
    img[:] = bg
    for pv, f, col in data:
        sx = (pv[:, 0] - cx) * scale + W / 2
        sy = H / 2 - (pv[:, 1] - cy) * scale
        tri = np.stack([sx[f], sy[f], pv[:, 2][f]], axis=2)
        nrm = np.cross(pv[f[:, 1]] - pv[f[:, 0]], pv[f[:, 2]] - pv[f[:, 0]])
        ln = np.linalg.norm(nrm, axis=1)
        ok = (ln > 1e-12) & (nrm[:, 2] > 0)
        nrm = nrm[ok] / ln[ok, None]
        tri = tri[ok]
        shade = 0.38 + 0.62 * np.clip(nrm @ light, 0, 1)
        for (p0, p1, p2), s, nn in zip(tri, shade, nrm):
            x0 = max(int(math.floor(min(p0[0], p1[0], p2[0]))), 0)
            x1 = min(int(math.ceil(max(p0[0], p1[0], p2[0]))), W - 1)
            y0 = max(int(math.floor(min(p0[1], p1[1], p2[1]))), 0)
            y1 = min(int(math.ceil(max(p0[1], p1[1], p2[1]))), H - 1)
            if x1 < x0 or y1 < y0:
                continue
            den = (p1[1] - p2[1]) * (p0[0] - p2[0]) + (p2[0] - p1[0]) * (p0[1] - p2[1])
            if abs(den) < 1e-12:
                continue
            X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            w0 = ((p1[1] - p2[1]) * (X - p2[0]) + (p2[0] - p1[0]) * (Y - p2[1])) / den
            w1 = ((p2[1] - p0[1]) * (X - p2[0]) + (p0[0] - p2[0]) * (Y - p2[1])) / den
            w2 = 1 - w0 - w1
            inside = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9)
            if not inside.any():
                continue
            z = w0 * p0[2] + w1 * p1[2] + w2 * p2[2]
            zb = zbuf[y0:y1 + 1, x0:x1 + 1]
            hit = inside & (z > zb)
            zb[hit] = z[hit]
            img[y0:y1 + 1, x0:x1 + 1][hit] = col * s
            nbuf[y0:y1 + 1, x0:x1 + 1][hit] = nn
    # 외곽선: 깊이 단차 + 면 꺾임
    zz = np.where(zbuf < -1e17, mn[2] - 50.0, zbuf)
    edge = np.zeros((H, W), bool)
    thr = 0.12 * max(1.0, 7.0 / scale)
    for ax in (0, 1):
        lap = np.abs(np.roll(zz, 1, ax) + np.roll(zz, -1, ax) - 2 * zz)
        dot = (nbuf * np.roll(nbuf, 1, ax)).sum(2)
        both = (zbuf > -1e17) & (np.roll(zbuf, 1, ax) > -1e17)
        edge |= (lap > thr) | (both & (dot < 0.8))
    edge[0, :] = edge[-1, :] = False
    edge[:, 0] = edge[:, -1] = False
    for ax in (0, 1):
        edge = edge | np.roll(edge, 1, ax)
    img[edge] = img[edge] * 0.30
    Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).resize(size, Image.LANCZOS).save(path)


# ─────────────────────────────────────────────────────────────────────────────
def main() -> None:
    out = Path(__file__).resolve().parent / "out"
    out.mkdir(exist_ok=True)
    for old in out.glob("*"):
        old.unlink()

    plates = {}
    for side in ("left", "right"):
        plate, info = build_plate(side)
        plates[side] = plate
        check(plate, f"plate {side}")
        write_stl(plate, out / f"uma_plate_{side.upper()}.stl")
    bolt, nut = build_bolt(), build_nut()
    check(bolt, "bolt")
    check(nut, "nut")
    write_stl(bolt, out / "bolt_M5x12.stl")
    write_stl(nut, out / "nut_M5.stl")

    pts = slot_centers()
    print(f"  판 {info['W']:.1f} x {info['D']:.1f} x {info['t']:.0f} mm, "
          f"볼트 구멍 간격 {abs(pts[1][0] - pts[0][0]):.2f} x {abs(pts[2][1] - pts[0][1]):.2f} mm")

    blue, grey, steel = (84, 140, 214), (150, 154, 160), (226, 172, 70)
    t = P["plate_t"]
    # 조립 미리보기: 판 + UMA 베이스 판(회색) + 볼트 4개
    seat = t + UMA["flange_t"] + 0.1
    head_total = F["head_h"] + F["flange_h"]
    placed = [bolt.rotate((180, 0, 0)).translate((x, y, seat + head_total)) for (x, y) in pts]
    asm = [(plates["left"], blue), (build_uma_ghost("left"), grey)] + [(b, steel) for b in placed]
    render(asm, out / "preview_assembly_LEFT.png", az=-28, el=34)
    render([(plates["left"], blue)], out / "preview_plate_LEFT_top.png", az=-28, el=34)
    render([(plates["left"].rotate((0, 180, 0)), blue)], out / "preview_plate_LEFT_bottom.png", az=-28, el=34)
    # 좌/우 비교 (바로 위에서 본 모습)
    both = [(plates["left"].translate((0, 70, 0)), blue), (build_uma_ghost("left").translate((0, 70, 0)), grey),
            (plates["right"].translate((0, -70, 0)), blue), (build_uma_ghost("right").translate((0, -70, 0)), grey)]
    render(both, out / "preview_LEFT_vs_RIGHT_topview.png", az=0, el=89.9, size=(1100, 1400))
    # 볼트 / 너트 확대
    render([(bolt.translate((-7, 0, 0)), steel), (nut.translate((7, 0, 0)), steel)],
           out / "preview_bolt_nut.png", az=30, el=24, size=(1200, 900))
    print("saved:", *(p.name for p in sorted(out.iterdir())))


if __name__ == "__main__":
    main()
