"""Finds things in a picture with a trained model as ONNX. OpenCV runs it, so nothing else has to be installed."""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

# The 80 classes of COCO, in the order of the models.
NAMES = ("person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant stop_sign parking_meter bench bird cat dog "
         "horse sheep cow elephant bear zebra giraffe backpack umbrella handbag tie suitcase frisbee skis snowboard sports_ball kite "
         "baseball_bat baseball_glove skateboard surfboard tennis_racket bottle wine_glass cup fork knife spoon bowl banana apple sandwich "
         "orange broccoli carrot hot_dog pizza donut cake chair couch potted_plant bed dining_table toilet tv laptop mouse remote keyboard "
         "cell_phone microwave oven toaster sink refrigerator book clock vase scissors teddy_bear hair_drier toothbrush").split()
SIDE = 640
SAME = 0.45  # two boxes that share more than this are one thing


@dataclass(frozen=True)
class Thing:
    kind: str
    score: float
    box: tuple[float, float, float, float]  # x0, y0, x1, y1 in pixels of the picture
    joints: np.ndarray | None = None  # 17 of COCO: x, y in pixels, and how sure from 0 to 1


def shrink(img, centred: bool):
    """The picture on a grey square: (square, scale, left, top)."""
    h, w = img.shape[:2]
    k = min(SIDE / w, SIDE / h)
    nw, nh = round(w * k), round(h * k)
    left, top = ((SIDE - nw) // 2, (SIDE - nh) // 2) if centred else (0, 0)
    square = np.full((SIDE, SIDE, 3), 114, np.uint8)
    square[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_LINEAR)
    return square, k, left, top


def distinct(boxes, scores, kinds, least):
    if not len(boxes):
        return []
    corners = [[x0, y0, x1 - x0, y1 - y0] for x0, y0, x1, y1 in boxes.tolist()]
    return list(np.array(cv2.dnn.NMSBoxesBatched(corners, scores.tolist(), kinds.tolist(), least, SAME)).ravel())


class Yolox:
    """YOLOX of Megvii, Apache-2.0: https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx"""

    def __init__(self, net, least=0.15):
        self.net, self.least = net, least
        cells = []
        for stride in (8, 16, 32):
            n = SIDE // stride
            y, x = np.mgrid[:n, :n]
            cells.append(np.stack([x.ravel(), y.ravel(), np.full(n * n, stride)], 1))
        self.cells = np.concatenate(cells).astype(np.float32)

    def find(self, img) -> list[Thing]:
        square, k, *_ = shrink(img, centred=False)
        self.net.setInput(square.astype(np.float32).transpose(2, 0, 1)[None])
        out = self.net.forward().reshape(-1, 85)
        every = out[:, 5:] * out[:, 4:5]
        kind = every.argmax(1)
        score = every[np.arange(len(every)), kind]
        keep = score > self.least
        out, kind, score, cells = out[keep], kind[keep], score[keep], self.cells[keep]
        middle, half = (out[:, :2] + cells[:, :2]) * cells[:, 2:], np.exp(out[:, 2:4]) * cells[:, 2:] / 2
        boxes = np.concatenate([middle - half, middle + half], 1) / k
        return ordered(Thing(NAMES[kind[i]], float(score[i]), tuple(map(float, boxes[i]))) for i in distinct(boxes, score, kind, self.least))


class LibreYolo:
    """LibreYOLO26, Apache-2.0, as its library exports it: https://github.com/LibreYOLO/libreyolo26

    With a "-pose" model every person comes with their joints.
    """

    def __init__(self, net, least=0.15):
        self.net, self.least = net, least
        self.names = list(net.getUnconnectedOutLayersNames())

    def find(self, img) -> list[Thing]:
        square, k, left, top = shrink(img, centred=True)
        self.net.setInput(square[..., ::-1].astype(np.float32).transpose(2, 0, 1)[None] / 255)
        out = dict(zip(self.names, self.net.forward(self.names)))
        boxes, every, joints = out["boxes"][0], out["scores"][0], out.get("keypoints")
        kind = every.argmax(1)
        score = every[np.arange(len(every)), kind]
        keep = score > self.least
        boxes, kind, score = (boxes[keep] - [left, top, left, top]) / k, kind[keep], score[keep]
        if joints is not None:
            joints = joints[0][keep].astype(float)
            joints[..., :2] = (joints[..., :2] - [left, top]) / k
        return ordered(Thing(NAMES[kind[i]], float(score[i]), tuple(map(float, boxes[i])), None if joints is None else joints[i])
                       for i in distinct(boxes, score, kind, self.least))


def ordered(things):
    return sorted(things, key=lambda t: -t.score)


def load(path):
    """The right one for the file, told by the names of what it gives out."""
    net = cv2.dnn.readNetFromONNX(str(path))
    return (LibreYolo if "boxes" in net.getUnconnectedOutLayersNames() else Yolox)(net)
