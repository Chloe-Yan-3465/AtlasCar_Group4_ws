from typing import List


def load_labels(label_path: str) -> List[str]:
    labels: List[str] = []
    with open(label_path, "r", encoding="utf-8") as f:
        for line in f:
            name = line.strip()
            if name:
                labels.append(name)
    return labels

from typing import List


def load_labels(label_path: str) -> List[str]:
    labels: List[str] = []
    with open(label_path, "r", encoding="utf-8") as f:
        for line in f:
            name = line.strip()
            if name:
                labels.append(name)
    return labels

