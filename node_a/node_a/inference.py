from time import perf_counter

import numpy as np
from ai_edge_litert.interpreter import Interpreter

from preprocess import preprocess_bgr


class Classifier:
    def __init__(self, model_path):
        self.model = Interpreter(model_path=str(model_path))
        self.model.allocate_tensors()
        self.input = self.model.get_input_details()[0]
        self.output = self.model.get_output_details()[0]

    def predict(self, frame):
        sample = preprocess_bgr(frame)[np.newaxis, ...]

        if self.input["dtype"] == np.int8:
            scale, zero = self.input["quantization"]
            sample = np.clip(
                np.rint(sample / scale) + zero, -128, 127
            ).astype(np.int8)

        self.model.set_tensor(self.input["index"], sample)
        start = perf_counter()
        self.model.invoke()
        infer_ms = (perf_counter() - start) * 1000

        scores = self.model.get_tensor(self.output["index"])[0]
        if self.output["dtype"] == np.int8:
            scale, zero = self.output["quantization"]
            scores = (scores.astype(np.float32) - zero) * scale

        return scores, infer_ms
