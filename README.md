# Line Follower Robot with Traffic Sign Recognition (Raspberry Pi 5)

## Computer Vision / dissertation extension

**Checkpoint 2 — Model preparation:** [architecture, training, evaluation,
plots and resumable checkpoints](cv3/MODEL.md).

The project is being extended with pedestrian and vehicle detection, traffic-sign
classification and reactive motion decisions. The existing robot code is the
bachelor-project baseline.

**Checkpoint 1 — Dataset and DataLoader:** the GTSRB traffic-sign classification
pipeline is implemented in [`cv3/`](cv3/README.md), with reproducible train/val/test
manifests, preprocessing, training-only augmentation and three PyTorch DataLoaders.
This is the sign-classification component described in the project proposal;
YOLO object detection and BDD100K adaptation are separate subsequent steps.

Quick verification from the repository root (Python 3.11+):

```bash
python -m pip install -r cv3/requirements.txt
python -m cv3.prepare_data --download
python -m cv3.check_data --full
```

See the [data verification report](cv3/reports/data_check.json),
[split metadata](cv3/splits/gtsrb/metadata.json) and
[validation examples](cv3/reports/val_preview.jpg).

## Bachelor-project baseline

This repository contains the source code and documentation for my bachelor diploma project:  
**"Sistem mecatronic de tip line follower cu recunoaștere a semnelor de circulație bazat pe platforma Raspberry Pi"**.

The system is a small autonomous robot that follows a line using QTR reflectance sensors and interprets traffic signs using a YOLOv8 neural network running on a Raspberry Pi 5.

Features

- Autonomous **line following** using QTR sensors + PID control  
- Real-time **YOLOv8 traffic sign recognition** (71 classes)  
- **Raspberry Pi 5** + Pi Camera V2  
- Flask Web Interface for live streaming  
- Custom 3D-printed PLA chassis  
- 7.4V 3000 mAh Li-Po battery providing ~1 hour of autonomy

  System Architecture

 Hardware
- Raspberry Pi 5 (4GB RAM + 128GB SSD)  
- QTR reflectance sensor array  
- DC motors + L298N driver  
- Pi Camera V2  
- Step-down regulator  
- Li-Po 7.4V battery  
- Custom 3D printed chassis  

 Software
- Python 3  
- PID control for steering  
- QTR sensor processing  
- YOLOv8 inference  
- Flask Web UI  
- Image acquisition pipeline
