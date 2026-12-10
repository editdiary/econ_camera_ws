"""판 꼭짓점 4개 클릭 도구(노트북용, numpy+opencv 만 필요, Windows/Linux 공용).

실행:  python pick_board_corners.py            (tasks.json 이 있는 폴더에서)
작업 목록(tasks.json)의 판을 하나씩 확대해 보여 준다. 판 꼭짓점을
  ① 좌상 → ② 우상 → ③ 우하 → ④ 좌하  (이미지에 보이는 대로, 시계 방향)
순서로 클릭한다. 판 '바깥 테두리' 꼭짓점이다(무늬·인쇄 영역 아님).

가려진 꼭짓점은 추정해서 찍지 말고 x 로 '가려짐' 표시(그 차례를 건너뜀). 3개 이상 보이면 사용 가능.

키:  좌클릭=점 찍기   x=이 꼭짓점 가려짐   z=마지막 점 취소   Enter/Space=저장 후 다음(4점일 때)
     s=이 판 건너뛰기(가려짐·잘림)   b=이전 판으로   q/Esc=저장 후 종료
결과는 매 판마다 board_corners.json 에 저장된다. 다시 실행하면 이어서 한다.
"""
import json
import os
import sys

import cv2
import numpy as np

WIN = "board corners"
MAX_W, MAX_H = 1400, 850
NAMES = ["1 TL", "2 TR", "3 BR", "4 BL"]


def load(path, default):
    return json.load(open(path, encoding="utf-8")) if os.path.exists(path) else default


def crop_view(img, box):
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    m = max(60, int(0.6 * max(w, h)))
    X0, Y0 = max(0, x0 - m), max(0, y0 - m)
    X1, Y1 = min(img.shape[1], x1 + m), min(img.shape[0], y1 + m)
    s = min(MAX_W / (X1 - X0), MAX_H / (Y1 - Y0), 6.0)
    return X0, Y0, s, cv2.resize(img[Y0:Y1, X0:X1], None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)


def main():
    tasks = load("tasks.json", None)
    if tasks is None:
        sys.exit("tasks.json 이 없다(이 폴더에서 실행)")
    out = load("board_corners.json", {})          # key "scene/cam/board" → {"uv":..} 또는 {"skip":true}
    i = next((k for k, t in enumerate(tasks) if f"{t['scene']}/{t['cam']}/{t['board']}" not in out), len(tasks))
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    state = {"pts": []}

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(state["pts"]) < 4:
            state["pts"].append((state["X0"] + x / state["s"], state["Y0"] + y / state["s"]))

    cv2.setMouseCallback(WIN, on_mouse)
    while 0 <= i < len(tasks):
        t = tasks[i]
        key = f"{t['scene']}/{t['cam']}/{t['board']}"
        img = cv2.imread(t["image"])
        X0, Y0, s, view = crop_view(img, t["box"])
        state.update(X0=X0, Y0=Y0, s=s, pts=[None if p is None else tuple(p) for p in out.get(key, {}).get("uv", [])])
        while True:
            v = view.copy()
            P = [None if p is None else (int((p[0] - X0) * s), int((p[1] - Y0) * s)) for p in state["pts"]]
            vis = [p for p in P if p is not None]
            if len(vis) > 1:
                cv2.polylines(v, [np.array(vis)], len(P) == 4 and len(vis) == 4, (0, 255, 255), 1, cv2.LINE_AA)
            for k, p in enumerate(P):
                if p is None:
                    cv2.putText(v, NAMES[k] + " hidden", (10, 60 + 28 * k), 0, 0.7, (0, 165, 255), 2)
                    continue
                cv2.drawMarker(v, p, (0, 0, 255), cv2.MARKER_CROSS, 22, 2)
                cv2.putText(v, NAMES[k], (p[0] + 6, p[1] - 6), 0, 0.7, (0, 0, 255), 2)
            nxt = NAMES[len(P)] if len(P) < 4 else ("Enter=save" if len(vis) >= 3 else "need >=3 visible: z")
            hud = f"[{i + 1}/{len(tasks)}] {key}  ({t.get('size', '')})  next: {nxt}   x=hidden z=undo s=skip b=back q=quit"
            cv2.rectangle(v, (0, 0), (v.shape[1], 30), (0, 0, 0), -1)
            cv2.putText(v, hud, (8, 21), 0, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(WIN, v)
            c = cv2.waitKey(30) & 0xFF
            if c == ord("z") and state["pts"]:
                state["pts"].pop()
            elif c == ord("x") and len(state["pts"]) < 4:
                state["pts"].append(None)
            elif c in (13, 32) and len(state["pts"]) == 4 and sum(p is not None for p in state["pts"]) >= 3:
                out[key] = {"uv": [None if p is None else list(map(float, p)) for p in state["pts"]]}
                i += 1
                break
            elif c == ord("s"):
                out[key] = {"skip": True}
                i += 1
                break
            elif c == ord("b"):
                i = max(0, i - 1)
                break
            elif c in (ord("q"), 27):
                i = -1
                break
        json.dump(out, open("board_corners.json", "w", encoding="utf-8"), indent=1)
    cv2.destroyAllWindows()
    done = sum("uv" in v for v in out.values())
    print(f"저장: board_corners.json  (클릭 {done}개, 건너뜀 {sum('skip' in v for v in out.values())}개 / 전체 {len(tasks)})")


if __name__ == "__main__":
    main()
