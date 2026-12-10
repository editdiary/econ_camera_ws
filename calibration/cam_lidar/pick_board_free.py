"""판 꼭짓점 클릭 도구(자유 선택형, 노트북용, numpy+opencv 만 필요).

실행:  python pick_board_free.py            (images.json 이 있는 폴더에서)
장면·카메라 이미지를 하나씩 전체로 보여 준다. 어두운 곳 = LiDAR 가 못 보는 곳(그 안의 판은 고르지 말 것).

  1) 판을 마우스로 드래그해 네모로 감싼다 → 확대 화면이 열린다
  2) 꼭짓점을 좌상 → 우상 → 우하 → 좌하 순서로 클릭 (가려진 꼭짓점은 x)
  3) Enter 후 어느 판인지 숫자키: 1 = 작은 판(세로 44cm)  2 = 큰 판(세로 45.5cm)  0 = 모름
  4) 같은 이미지에 판이 더 있으면 1)부터 반복, 다 했으면 n = 다음 이미지

키(전체 화면):  n=다음 이미지  b=이전 이미지  u=이 이미지의 마지막 판 지우기  q/Esc=저장 후 종료
키(확대 화면):  x=꼭짓점 가려짐  z=점 취소  Enter=확정  Esc=취소
결과: board_corners_free.json (매번 저장, 다시 실행하면 이어서)
"""
import json
import os
import sys

import cv2
import numpy as np

WIN = "boards"
NAMES = ["1 TL", "2 TR", "3 BR", "4 BL"]
LABEL = {ord("1"): "WHITE_S", ord("2"): "WHITE_L", ord("0"): "WHITE"}
OUT = "board_corners_free.json"


def load(p, d):
    return json.load(open(p, encoding="utf-8")) if os.path.exists(p) else d


def save(out):
    json.dump(out, open(OUT, "w", encoding="utf-8"), indent=1)


def fit(img, mw=1500, mh=880):
    s = min(mw / img.shape[1], mh / img.shape[0], 1.0)
    return s, cv2.resize(img, None, fx=s, fy=s)


def pick_corners(img, box):
    x0, y0, x1, y1 = box
    m = max(40, int(0.5 * max(x1 - x0, y1 - y0)))
    X0, Y0 = max(0, x0 - m), max(0, y0 - m)
    X1, Y1 = min(img.shape[1], x1 + m), min(img.shape[0], y1 + m)
    s = min(1400 / (X1 - X0), 850 / (Y1 - Y0), 8.0)
    view = cv2.resize(img[Y0:Y1, X0:X1], None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
    pts = []

    def cb(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((X0 + x / s, Y0 + y / s))

    cv2.setMouseCallback(WIN, cb)
    while True:
        v = view.copy()
        P = [None if p is None else (int((p[0] - X0) * s), int((p[1] - Y0) * s)) for p in pts]
        vis = [p for p in P if p is not None]
        if len(vis) > 1:
            cv2.polylines(v, [np.array(vis)], len(P) == 4 and len(vis) == 4, (0, 255, 255), 1, cv2.LINE_AA)
        for k, p in enumerate(P):
            if p is None:
                cv2.putText(v, NAMES[k] + " hidden", (10, 60 + 28 * k), 0, 0.7, (0, 165, 255), 2)
            else:
                cv2.drawMarker(v, p, (0, 0, 255), cv2.MARKER_CROSS, 22, 2)
                cv2.putText(v, NAMES[k], (p[0] + 6, p[1] - 6), 0, 0.7, (0, 0, 255), 2)
        nxt = NAMES[len(P)] if len(P) < 4 else ("Enter" if len(vis) >= 3 else "need >=3: z")
        cv2.rectangle(v, (0, 0), (v.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(v, f"next: {nxt}   x=hidden z=undo Enter=ok Esc=cancel", (8, 21), 0, 0.6, (255, 255, 255), 1)
        cv2.imshow(WIN, v)
        c = cv2.waitKey(30) & 0xFF
        if c == ord("z") and pts:
            pts.pop()
        elif c == ord("x") and len(pts) < 4:
            pts.append(None)
        elif c in (13, 32) and len(pts) == 4 and sum(p is not None for p in pts) >= 3:
            v2 = v.copy()
            cv2.rectangle(v2, (0, 0), (v2.shape[1], 30), (0, 0, 120), -1)
            cv2.putText(v2, "which board?  1=small(44cm)  2=large(45.5cm)  0=unknown", (8, 21), 0, 0.6, (255, 255, 255), 1)
            cv2.imshow(WIN, v2)
            while True:
                k = cv2.waitKey(0) & 0xFF
                if k in LABEL:
                    return [None if p is None else [float(p[0]), float(p[1])] for p in pts], LABEL[k]
                if k == 27:
                    break
        elif c == 27:
            return None, None


def main():
    imgs = load("images.json", None)
    if imgs is None:
        sys.exit("images.json 이 없다(이 폴더에서 실행)")
    out = load(OUT, {})
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    i = 0
    while 0 <= i < len(imgs):
        it = imgs[i]
        key = f"{it['scene']}/{it['cam']}"
        img = cv2.imread(it["image"])
        guide = img.copy()
        if it.get("mask") and os.path.exists(it["mask"]):
            m = cv2.imread(it["mask"], 0) > 0
            guide[~m] = (guide[~m] * 0.35).astype(np.uint8)
        s, _ = fit(img)
        drag = {}

        def cb(ev, x, y, *_):
            if ev == cv2.EVENT_LBUTTONDOWN:
                drag.update(p0=(x, y), p1=(x, y), on=True)
            elif ev == cv2.EVENT_MOUSEMOVE and drag.get("on"):
                drag["p1"] = (x, y)
            elif ev == cv2.EVENT_LBUTTONUP and drag.get("on"):
                drag.update(p1=(x, y), on=False, done=True)

        go = None
        while go is None:
            cv2.setMouseCallback(WIN, cb)
            _, v = fit(guide)
            for b in out.get(key, []):
                q = np.array([p for p in b["uv"] if p is not None]) * s
                cv2.polylines(v, [q.astype(np.int32)], True, (0, 255, 0), 2)
                cv2.putText(v, b["board"], tuple(q[0].astype(int)), 0, 0.6, (0, 255, 0), 2)
            if drag.get("on") or drag.get("done"):
                cv2.rectangle(v, drag["p0"], drag["p1"], (0, 255, 255), 1)
            hud = f"[{i + 1}/{len(imgs)}] {key}  boards={len(out.get(key, []))}   drag=select board  n=next b=back u=undo q=quit"
            cv2.rectangle(v, (0, 0), (v.shape[1], 30), (0, 0, 0), -1)
            cv2.putText(v, hud, (8, 21), 0, 0.6, (255, 255, 255), 1)
            cv2.imshow(WIN, v)
            c = cv2.waitKey(30) & 0xFF
            if drag.get("done"):
                (a, b_), (c_, d) = drag["p0"], drag["p1"]
                drag.clear()
                if abs(c_ - a) > 5 and abs(d - b_) > 5:
                    box = [int(min(a, c_) / s), int(min(b_, d) / s), int(max(a, c_) / s), int(max(b_, d) / s)]
                    uv, lab = pick_corners(img, box)
                    if uv is not None:
                        out.setdefault(key, []).append({"board": lab, "uv": uv})
                        save(out)
            elif c == ord("u") and out.get(key):
                out[key].pop()
                save(out)
            elif c == ord("n"):
                out.setdefault(key, [])
                save(out)
                go = 1
            elif c == ord("b"):
                go = -1
            elif c in (ord("q"), 27):
                go = 0
        if go == 0:
            break
        i += go
        i = max(i, 0)
    save(out)
    cv2.destroyAllWindows()
    n = sum(len(v) for v in out.values())
    print(f"저장: {OUT}  (판 {n}개, 이미지 {len(out)}/{len(imgs)})")


if __name__ == "__main__":
    main()
