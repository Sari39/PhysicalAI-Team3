"""원시 IMU 샘플을 분리한 뒤 k-NN과 MLP를 같은 조건으로 평가한다."""

import argparse
from collections import Counter
import csv
import os
from pathlib import Path
import tempfile
import time

import numpy as np

from gesture_features import AXES, HOP, WIN, features, windows
from mlp import MLP


NODE_DIR = Path(__file__).resolve().parents[1]
LABELS = ("idle", "shake", "circle", "tap")


def recordings(path):
    """파일, 제스처, 타임스탬프 초기화 경계를 넘어 윈도우가 생기지 않게 한다."""
    with path.open(newline="", encoding="utf-8-sig") as file:
        reader = csv.DictReader(file)
        required = {"label", "t", *AXES}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f"{path}: label, t와 IMU 6축 열이 필요합니다.")
        samples = []
        current_label, previous_t = None, None
        for row in reader:
            label, stamp = row["label"].strip().lower(), float(row["t"])
            if label not in LABELS:
                raise ValueError(f"{path}:{reader.line_num}: 알 수 없는 동작 {label!r}")
            if samples and (label != current_label or stamp <= previous_t):
                yield current_label, np.asarray(samples)
                samples = []
            samples.append([float(row[axis]) for axis in AXES])
            current_label, previous_t = label, stamp
        if samples:
            yield current_label, np.asarray(samples)


def append_windows(target_x, target_y, label, samples):
    for window in windows(samples):
        feature = features(window)
        if not np.isfinite(feature).all():
            raise ValueError(f"{label}: 유한하지 않은 IMU 특징값을 확인하세요.")
        target_x.append(feature)
        target_y.append(LABELS.index(label))


def dataset(train_paths, test_paths):
    x_train, y_train, x_test, y_test = [], [], [], []
    for path in train_paths:
        for label, samples in recordings(path):
            if test_paths:
                train_samples = samples
            else:
                n_windows = max(0, 1 + (len(samples) - WIN) // HOP)
                n_train = int(n_windows * 0.7)
                if not n_train:
                    raise ValueError(f"{path}: {label} 녹화가 너무 짧습니다.")
                # 마지막 훈련 윈도우가 끝난 위치에서 원시 신호를 나눈다.
                cut = (n_train - 1) * HOP + WIN
                train_samples = samples[:cut]
                append_windows(x_test, y_test, label, samples[cut:])
            append_windows(x_train, y_train, label, train_samples)
    for path in test_paths:
        for label, samples in recordings(path):
            append_windows(x_test, y_test, label, samples)

    groups = [("평가", y_test)]
    if train_paths:
        groups.insert(0, ("학습", y_train))
    for group, labels in groups:
        counts = Counter(labels)
        missing = [label for i, label in enumerate(LABELS) if not counts[i]]
        if missing:
            raise ValueError(f"{group} 데이터에 충분한 윈도우가 없는 동작: {', '.join(missing)}")
        print(f"{group} 윈도우 {len(labels)}개 | " +
              ", ".join(f"{label}={counts[i]}" for i, label in enumerate(LABELS)))
    return tuple(np.asarray(part) for part in (x_train, y_train, x_test, y_test))


def report(name, predict, x_test, y_test):
    start = time.perf_counter()
    guesses = np.array([predict(feature) for feature in x_test])
    ms = 1e3 * (time.perf_counter() - start) / len(y_test)
    correct = int(np.count_nonzero(guesses == y_test))
    matrix = np.zeros((len(LABELS), len(LABELS)), dtype=int)
    np.add.at(matrix, (y_test, guesses), 1)
    print(f"\n{name}: {correct}/{len(y_test)} = {100 * correct / len(y_test):.2f}%")
    print(f"특징 벡터당 추론 {ms:.3f} ms (특징 추출 제외)")
    print("혼동행렬 (행: 정답, 열: 예측)")
    print(" " * 10 + "".join(f"{label:>8}" for label in LABELS))
    for label, row in zip(LABELS, matrix):
        print(f"{label:>10}" + "".join(f"{value:>8}" for value in row))


def save_model(net, path):
    """파일이 완성된 뒤 공개하고, 같은 이름의 기존 모델은 그대로 둔다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w+b", dir=path.parent,
                                     prefix=".gesture_model_") as temp:
        net.save(temp, classes=LABELS)
        temp.flush()
        os.link(temp.name, path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", nargs="+", type=Path)
    parser.add_argument("--test", nargs="+", type=Path, default=[],
                        help="학습 CSV와 별도로 수집한 평가 녹화")
    model_options = parser.add_mutually_exclusive_group()
    model_options.add_argument("--save-model", type=Path,
                               help="학습한 MLP를 기존 파일을 덮어쓰지 않고 새 .npz에 저장")
    model_options.add_argument("--eval-model", type=Path,
                               help="이미 저장된 MLP를 재학습 없이 --test CSV로 평가")
    args = parser.parse_args()
    test_paths = [path.resolve() for path in args.test]
    if args.eval_model is not None:
        if args.train is not None or not test_paths:
            parser.error("--eval-model은 --test와 함께 사용하세요. --train은 생략하세요.")
        print(f"저장된 MLP: {args.eval_model.resolve()}")
        print("평가 CSV:", ", ".join(path.name for path in test_paths))
        try:
            _, _, x_test, y_test = dataset([], test_paths)
            net, classes = MLP.load(args.eval_model)
            if classes is None or len(classes) != len(LABELS) or set(classes) != set(LABELS):
                raise ValueError("모델 클래스에 idle, shake, circle, tap이 각각 하나씩 필요합니다.")
            if net.sizes[0] != x_test.shape[1] or net.sizes[-1] != len(classes):
                raise ValueError("모델 입력 특징 수 또는 출력 클래스 수가 평가 데이터와 다릅니다.")
        except (OSError, ValueError, KeyError) as error:
            parser.error(str(error))
        class_indices = [LABELS.index(label) for label in classes]
        report("저장된 MLP", lambda feature: class_indices[int(net.predict(feature)[0])],
               x_test, y_test)
        return

    if args.save_model is not None:
        if args.save_model.suffix != ".npz":
            parser.error("--save-model 경로의 확장자는 .npz여야 합니다.")
        if args.save_model.exists() or args.save_model.is_symlink():
            parser.error(f"모델 파일이 이미 있습니다: {args.save_model}. 새 이름을 지정하세요.")
    train_paths = args.train or [NODE_DIR / "data/gesture_person1_v3.csv"]
    train_paths = [path.resolve() for path in train_paths]
    all_paths = train_paths + test_paths
    if len(set(all_paths)) != len(all_paths):
        parser.error("동일한 CSV를 중복 사용하거나 학습·평가에 동시에 넣을 수 없습니다.")

    print(f"평가 방식: {'별도 녹화 파일' if test_paths else '녹화 내부의 비중첩 시계열 분할'}")
    print("학습 CSV:", ", ".join(path.name for path in train_paths))
    if test_paths:
        print("평가 CSV:", ", ".join(path.name for path in test_paths))
    try:
        x_train, y_train, x_test, y_test = dataset(train_paths, test_paths)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if len(y_train) < 5:
        parser.error("k=5를 평가하려면 학습 윈도우가 5개 이상 필요합니다.")

    mean = x_train.mean(axis=0)
    scale = x_train.std(axis=0) + 1e-9
    normalized = (x_train - mean) / scale

    def predict_knn(feature):
        distances = np.sum((normalized - (feature - mean) / scale) ** 2, axis=1)
        neighbors = np.argsort(distances)[:5]
        return np.bincount(y_train[neighbors]).argmax()

    net = MLP([x_train.shape[1], 32, 16, len(LABELS)], seed=0)
    # 기존 MLP.fit()은 훈련 데이터에 한해서 평균·표준편차를 계산한다.
    net.fit(x_train, y_train, epochs=150, lr=0.02, batch=16, verbose=0)
    report("k-NN (k=5)", predict_knn, x_test, y_test)
    report("MLP", lambda feature: int(net.predict(feature)[0]), x_test, y_test)
    if args.save_model is not None:
        try:
            save_model(net, args.save_model)
        except OSError as error:
            parser.exit(1, f"모델 저장 실패: {error}\n")
        print(f"\n평가에 사용한 MLP 모델 저장: {args.save_model}")


if __name__ == "__main__":
    main()
