import argparse
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from tqdm import tqdm

from model3 import Lanenet

resampling = getattr(Image, "Resampling", Image)
RESAMPLE_BILINEAR = getattr(resampling, "BILINEAR", 2)
RESAMPLE_NEAREST = getattr(resampling, "NEAREST", 0)

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp"}


def load_image(path):
    return np.asarray(Image.open(path).convert("RGB"))


def preprocess(image, size):
    pil_image = Image.fromarray(image)
    resized = pil_image.resize(size, RESAMPLE_BILINEAR)
    arr = np.asarray(resized, dtype=np.float32) / 127.5 - 1.0
    tensor = torch.from_numpy(arr).permute(2, 0, 1).unsqueeze(0)
    return tensor


def save_image(path, image):
    Image.fromarray(image.astype(np.uint8)).save(path)


def predict_binary(model, image, device, size):
    tensor = preprocess(image, size).to(device)
    with torch.no_grad():
        binary_logits, _ = model(tensor)
        pred = torch.argmax(binary_logits, dim=1).squeeze(0).cpu().numpy().astype(np.uint8)
    pred_image = Image.fromarray(pred)
    pred_image = pred_image.resize((image.shape[1], image.shape[0]), RESAMPLE_NEAREST)
    return np.asarray(pred_image, dtype=np.uint8)


def overlay(image, pred, alpha=0.55):
    color = np.zeros_like(image)
    color[pred > 0] = (0, 255, 0)
    return np.clip(image.astype(np.float32) + color.astype(np.float32) * alpha, 0, 255).astype(np.uint8)


def load_state_dict(path, device):
    try:
        return torch.load(path, map_location=device, weights_only=True)
    except TypeError:
        return torch.load(path, map_location=device)


def main():
    project_root = Path(__file__).resolve().parents[1]
    default_data = project_root / "datasets" / "labelme14"
    default_model = project_root / "output_model" / "lanenet_best_psq.model"
    default_output = project_root / "output_model" / "labelme14_psq_eval"

    parser = argparse.ArgumentParser()
    parser.add_argument("--data-root", default=str(default_data))
    parser.add_argument("--model", default=str(default_model))
    parser.add_argument("--output-dir", default=str(default_output))
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--resize-width", type=int, default=512)
    parser.add_argument("--resize-height", type=int, default=256)
    parser.add_argument("--alpha", type=float, default=0.55)
    args = parser.parse_args()

    data_root = Path(args.data_root)
    output_dir = Path(args.output_dir)
    pred_dir = output_dir / "pred_mask"
    overlay_dir = output_dir / "overlay_pred"
    pred_dir.mkdir(parents=True, exist_ok=True)
    overlay_dir.mkdir(parents=True, exist_ok=True)

    image_paths = sorted(p for p in data_root.iterdir() if p.suffix.lower() in IMAGE_EXTS)
    if not image_paths:
        raise FileNotFoundError(f"No images found in {data_root}")

    device = torch.device(args.device)
    model = Lanenet(2, 4).to(device)
    state_dict = load_state_dict(args.model, device)
    model.load_state_dict(state_dict)
    model.eval()

    for image_path in tqdm(image_paths, desc="infer labelme14"):
        image = load_image(image_path)
        pred = predict_binary(model, image, device, (args.resize_width, args.resize_height))
        save_image(pred_dir / f"{image_path.stem}.png", pred * 255)
        save_image(overlay_dir / f"{image_path.stem}.jpg", overlay(image, pred, args.alpha))

    print(f"Saved outputs to: {output_dir}")


if __name__ == "__main__":
    main()