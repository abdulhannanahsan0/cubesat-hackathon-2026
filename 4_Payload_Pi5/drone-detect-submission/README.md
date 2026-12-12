# Drone Vehicle Detection

Real-time vehicle detection in drone RGB imagery using a lightweight YOLOv8n model, trained on VisDrone2019-DET and deployed on Raspberry Pi 5 via ONNX FP32 inference.

---

## Results

| Metric | Value |
|---|---|
| Val mAP50 | **0.881** |
| Val mAP50-95 | 0.600 |
| Precision | 0.897 |
| Recall | 0.782 |
| Test mAP50 | 0.839 |
| Test mAP50-95 | 0.526 |
| Laptop 4-thread FPS, Ryzen 9 8945HX (ONNX FP32 640px, inference only) | 37.3 FPS |
| Laptop end-to-end FPS, i7-8650U (letterbox + inference + NMS) | 8.0 FPS (measured 8 Oct) |
| **Pi 5 FPS** | **not yet measured** — run `python infer_onnx.py --mode benchmark --images <dir>` on the Pi |

The earlier "~14.9 FPS on Pi 5" was the Ryzen number ÷ 2.5, not a measurement. Published
Pi 5 figures for YOLOv8n ONNX at 640 px are typically below 10 FPS, so the ≥ 10 FPS target
needs a real benchmark. If it falls short, re-export `best.pt` with `format=ncnn` (the
fastest Pi CPU backend) or at `imgsz=480`, then benchmark again.

The metrics above are VisDrone val/test. The brief asks for the final evaluation on the
team's own 40–50 m imagery: label it in YOLO format and run `evaluate.py` (see below).

---

## Model

- **Architecture:** YOLOv8n (nano) — 3.0M parameters, 8.1 GFLOPs
- **Training data:** VisDrone2019-DET Task 1 (6,189 train / 519 val / 1,564 test images)
- **Class:** Single class — `vehicle` (car, van, truck, bus)
- **Training:** 150 epochs, imgsz=960, AdamW, AMP FP16, RTX 5060 Laptop GPU (13.6h)
- **Deployment format:** ONNX FP32, 640px input, 12.3MB

---

## Hardware

| Role | Spec |
|---|---|
| Training | Lenovo/custom, AMD Ryzen 9 8945HX, 16GB DDR5, NVIDIA RTX 5060 Laptop 8GB |
| Deployment | Raspberry Pi 5, Cortex-A76 quad-core @ 2.4GHz, 4GB RAM, no NPU |

---

## File Structure

```
drone-detect/
├── deploy/                         ← Pi 5 deployment package
│   ├── infer_onnx.py               ← inference script (benchmark / image / camera)
│   ├── best_640_fp32.onnx          ← model weights (12.3MB)
│   ├── requirements.txt
│   └── README.md                   ← this file
├── data/visdrone_yolo/             ← converted YOLO dataset
├── exports/                        ← all exported models
├── runs/yolov8n_vehicle_960/       ← training run + best.pt weights
└── scripts/                        ← dataset conversion utilities
```

---

## Installation (Raspberry Pi 5)

```bash
# Python 3.11 recommended
sudo apt update && sudo apt install -y python3-pip libgomp1 libglib2.0-0

pip install -r requirements.txt
```

---

## Usage (updated)

```bash
python infer_onnx.py --mode benchmark --images test_images/ --json pi5_benchmark.json   # measured FPS + device info
python infer_onnx.py --mode image --image flight_photo.jpg                                # -> _det.jpg + .json
python infer_onnx.py --mode image --image photos/ --output annotated/                     # whole folder
python infer_onnx.py --mode camera --seconds 30 --save-dir frames/                        # headless on the Pi
python evaluate.py --images local_40m/images --labels local_40m/labels --compare          # P, R, mAP50, mAP50-95
python gsd.py --alt 40 50 --hfov <measured HFOV>                                          # metres per pixel, px on target
```

Changes from the first version:
* **Letterbox pre-processing** (aspect-preserving, as Ultralytics trains/validates) instead
  of stretching every frame to 640×640; `--resize stretch` keeps the old behaviour and
  `evaluate.py --compare` measures which is better on the local data.
* Paths default to files beside the script (the old Windows `C:\projects\…` paths broke on the Pi).
* Camera mode is headless by default (`opencv-python-headless` has no `imshow`).
* Benchmark reports end-to-end and inference-only FPS, p95 latency, board, CPU and temperature.
* `detector.detect_tiled()` runs on overlapping tiles: at 50 m a 64 MP frame resized to
  640 px leaves a person ~4 px wide; 3×3 tiles give ~10 px (`gsd.py --tiles 3`).
* Onboard integration: `sat_payload/imaging/object_detector.py` runs the detector on every
  Task 3 capture. The downlinked product is the annotated image; the detections go in its
  metadata and appear on the ground's payload-chain page.

## Usage (original)

### Benchmark (200 test images)
```bash
python infer_onnx.py --mode benchmark --model best_640_fp32.onnx
```

### Single image
```bash
python infer_onnx.py --mode image --model best_640_fp32.onnx --image path/to/image.jpg --output result.jpg
```

### Live camera
```bash
python infer_onnx.py --mode camera --model best_640_fp32.onnx --camera 0
```

---

## Inference Details

- **Runtime:** ONNX Runtime CPUExecutionProvider, 4 threads, `ORT_ENABLE_ALL` optimization
- **Input:** BGR image → RGB, letterbox resize to 640×640, normalized to [0,1], NCHW float32
- **Output shape:** `(1, 5, 8400)` — coordinates in 640px pixel space (not normalized)
- **Postprocessing:** scale coords to original image size, NMS at IOU=0.45, conf threshold 0.25
- **Average detections:** ~20 vehicles/image on VisDrone test set

---

## Dataset

VisDrone2019-DET (Task 1 — Object Detection in Images).  
Source: https://github.com/VisDrone/VisDrone-Dataset

Converted from VisDrone format to YOLO format. Filtered to vehicle classes only (car=4, van=5, truck=6, bus=9). Minimum box size 8px. Images with zero vehicle annotations excluded.

| Split | Images | Boxes |
|---|---|---|
| Train | 6,189 | 181,267 |
| Val | 519 | 16,135 |
| Test | 1,564 | 37,641 |

---

## Why ONNX FP32?

INT8 quantization was evaluated extensively but gave **no speed benefit** on ARM Cortex-A76 without platform-specific INT8 kernel support. ONNX dynamic INT8 preserved accuracy but ran 19x slower than FP32. ONNX FP32 is the optimal format for this deployment target.