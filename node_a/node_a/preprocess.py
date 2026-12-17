import cv2
import numpy as np

IMAGE_WIDTH = 96
IMAGE_HEIGHT = 64


def preprocess_bgr(frame):
    """OpenCV 컬러 프레임을 CNN 입력으로 변환한다."""
    height, width = frame.shape[:2]
    scale = min(IMAGE_WIDTH / width, IMAGE_HEIGHT / height)
    resized_width = max(1, round(width * scale))
    resized_height = max(1, round(height * scale))

    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    resized = cv2.resize(
        rgb, (resized_width, resized_height), interpolation=cv2.INTER_AREA
    )

    canvas = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype=np.uint8)
    left = (IMAGE_WIDTH - resized_width) // 2
    top = (IMAGE_HEIGHT - resized_height) // 2
    canvas[top:top + resized_height, left:left + resized_width] = resized

    return canvas.astype(np.float32) / 255.0


def load_image(path):
    frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError(f"이미지를 읽을 수 없습니다: {path}")
    return preprocess_bgr(frame)
