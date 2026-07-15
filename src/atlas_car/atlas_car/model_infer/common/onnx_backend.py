import os
from typing import List, Optional

import numpy as np


class OnnxInferSession:
    """Unified ONNX inference backend wrapper."""

    def __init__(
        self,
        model_path: str,
        providers: Optional[List[str]] = None,
    ) -> None:
        self.model_path = model_path
        self.providers = providers or ["CPUExecutionProvider"]
        self.session = None

    def load(self) -> None:
        try:
            import onnxruntime as ort
        except Exception as exc:
            raise RuntimeError(f"onnxruntime import failed: {exc}") from exc

        # TODO: Add Ascend/CANN/ACL provider bridge when finalized.
        session_options = ort.SessionOptions()
        self.session = ort.InferenceSession(
            self.model_path,
            sess_options=session_options,
            providers=self.providers,
        )

    def infer(self, input_tensor: np.ndarray) -> List[np.ndarray]:
        if self.session is None:
            raise RuntimeError("OnnxInferSession not loaded")
        input_name = self.get_input_name()
        output_names = self.get_output_names()
        outputs = self.session.run(output_names, {input_name: input_tensor})
        return outputs

    def get_input_name(self) -> str:
        if self.session is None:
            raise RuntimeError("OnnxInferSession not loaded")
        return self.session.get_inputs()[0].name

    def get_output_names(self) -> List[str]:
        if self.session is None:
            raise RuntimeError("OnnxInferSession not loaded")
        return [item.name for item in self.session.get_outputs()]


class OmInferSession:
    """Ascend .om inference via ais_bench runtime."""

    def __init__(self, model_path: str, device_id: int = 0) -> None:
        self.model_path = model_path
        self.device_id = int(device_id)
        self.session = None

    def load(self) -> None:
        try:
            from ais_bench.infer.interface import InferSession
        except Exception as exc:
            raise RuntimeError(f"ais_bench import failed: {exc}") from exc
        self.session = InferSession(self.device_id, self.model_path)

    def infer(self, input_tensor: np.ndarray) -> List[np.ndarray]:
        if self.session is None:
            raise RuntimeError("OmInferSession not loaded")
        tensor = np.ascontiguousarray(input_tensor)
        outputs = self.session.infer([tensor])
        if isinstance(outputs, (list, tuple)):
            return list(outputs)
        return [outputs]

    def get_input_name(self) -> str:
        return "input_0"

    def get_output_names(self) -> List[str]:
        return []


def create_infer_session(
    model_path: str,
    backend: str = "auto",
    providers: Optional[List[str]] = None,
    device_id: int = 0,
):
    mode = (backend or "auto").strip().lower()
    if mode == "auto":
        ext = os.path.splitext(model_path)[1].lower()
        if ext == ".om":
            mode = "om"
        else:
            mode = "onnxruntime"

    if mode in {"onnxruntime", "onnx"}:
        return OnnxInferSession(model_path=model_path, providers=providers)
    if mode in {"om", "ais_bench", "acl"}:
        # TODO: optional direct ACL runtime backend can be added here.
        return OmInferSession(model_path=model_path, device_id=device_id)
    raise ValueError(f"Unsupported backend: {backend}")
