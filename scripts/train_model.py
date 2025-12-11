#!/usr/bin/env python3
"""
YOLOv8 Model Training Pipeline
Train custom object detection models for the Nav2 Detection system.

Usage:
    # Train a new model
    python3 train_model.py --data dataset.yaml --epochs 100

    # Resume training
    python3 train_model.py --resume runs/detect/train/weights/last.pt

    # Train with specific model size
    python3 train_model.py --data dataset.yaml --model yolov8s.pt --epochs 50

    # Export trained model
    python3 train_model.py --export runs/detect/train/weights/best.pt --format onnx
"""

import argparse
import os
import sys
from pathlib import Path
import yaml
import shutil


def check_dependencies():
    """Check if required packages are installed."""
    try:
        from ultralytics import YOLO
        import torch
        import cv2
        return True
    except ImportError as e:
        print(f"Missing dependency: {e}")
        print("\nInstall dependencies with:")
        print("  pip3 install ultralytics opencv-python torch torchvision")
        return False


def create_sample_dataset_yaml(output_path: str):
    """Create a sample dataset.yaml configuration."""
    sample_config = {
        'path': '/path/to/dataset',  # dataset root dir
        'train': 'images/train',      # train images (relative to 'path')
        'val': 'images/val',          # val images (relative to 'path')
        'test': 'images/test',        # test images (optional)

        'names': {
            0: 'box',
            1: 'bottle',
            2: 'cup',
            3: 'person',
            4: 'pallet',
        }
    }

    with open(output_path, 'w') as f:
        yaml.dump(sample_config, f, default_flow_style=False)

    print(f"Created sample dataset configuration: {output_path}")
    print("\nDataset structure should be:")
    print("  dataset/")
    print("  ├── images/")
    print("  │   ├── train/")
    print("  │   │   ├── image1.jpg")
    print("  │   │   └── ...")
    print("  │   └── val/")
    print("  │       ├── image1.jpg")
    print("  │       └── ...")
    print("  └── labels/")
    print("      ├── train/")
    print("      │   ├── image1.txt  (YOLO format: class x_center y_center width height)")
    print("      │   └── ...")
    print("      └── val/")
    print("          ├── image1.txt")
    print("          └── ...")


def train_model(
    data_yaml: str,
    model: str = 'yolov8n.pt',
    epochs: int = 100,
    imgsz: int = 640,
    batch: int = 16,
    device: str = '',
    workers: int = 8,
    project: str = 'runs/detect',
    name: str = 'train',
    resume: bool = False,
    patience: int = 50,
    save_period: int = -1,
    **kwargs
):
    """
    Train YOLOv8 model.

    Args:
        data_yaml: Path to dataset YAML configuration
        model: Model to use (yolov8n/s/m/l/x.pt or path to checkpoint)
        epochs: Number of training epochs
        imgsz: Input image size
        batch: Batch size
        device: CUDA device ('' for auto, '0', '0,1', 'cpu')
        workers: Number of data loading workers
        project: Save results to project/name
        name: Experiment name
        resume: Resume training from last checkpoint
        patience: Early stopping patience (epochs)
        save_period: Save checkpoint every x epochs (-1 for disabled)
    """
    from ultralytics import YOLO

    # Validate dataset config exists
    if not os.path.exists(data_yaml):
        print(f"Error: Dataset config not found: {data_yaml}")
        print("\nCreate a sample config with: python3 train_model.py --create-sample")
        return None

    print(f"Loading model: {model}")
    yolo = YOLO(model)

    print(f"\nStarting training...")
    print(f"  Dataset: {data_yaml}")
    print(f"  Epochs: {epochs}")
    print(f"  Image size: {imgsz}")
    print(f"  Batch size: {batch}")
    print(f"  Device: {device or 'auto'}")

    # Train the model
    results = yolo.train(
        data=data_yaml,
        epochs=epochs,
        imgsz=imgsz,
        batch=batch,
        device=device if device else None,
        workers=workers,
        project=project,
        name=name,
        resume=resume,
        patience=patience,
        save_period=save_period,
        verbose=True,
        **kwargs
    )

    print(f"\nTraining complete!")
    print(f"Results saved to: {results.save_dir}")
    print(f"Best model: {results.save_dir}/weights/best.pt")

    return results


def validate_model(model_path: str, data_yaml: str, **kwargs):
    """Validate a trained model."""
    from ultralytics import YOLO

    print(f"Validating model: {model_path}")

    model = YOLO(model_path)
    results = model.val(data=data_yaml, **kwargs)

    print("\nValidation Results:")
    print(f"  mAP50: {results.box.map50:.4f}")
    print(f"  mAP50-95: {results.box.map:.4f}")

    return results


def export_model(
    model_path: str,
    format: str = 'onnx',
    imgsz: int = 640,
    half: bool = False,
    **kwargs
):
    """
    Export model to different formats.

    Supported formats:
        - onnx: ONNX format (recommended for deployment)
        - torchscript: TorchScript format
        - engine: TensorRT engine (NVIDIA GPUs)
        - openvino: OpenVINO IR format (Intel)
        - tflite: TensorFlow Lite
    """
    from ultralytics import YOLO

    print(f"Exporting model: {model_path}")
    print(f"  Format: {format}")
    print(f"  Image size: {imgsz}")
    print(f"  Half precision: {half}")

    model = YOLO(model_path)
    export_path = model.export(
        format=format,
        imgsz=imgsz,
        half=half,
        **kwargs
    )

    print(f"\nExported model: {export_path}")
    return export_path


def predict_demo(model_path: str, source: str, **kwargs):
    """Run inference demo on images/video."""
    from ultralytics import YOLO

    print(f"Running inference with: {model_path}")
    print(f"Source: {source}")

    model = YOLO(model_path)
    results = model.predict(
        source=source,
        save=True,
        **kwargs
    )

    print(f"\nResults saved to: {results[0].save_dir}")
    return results


def main():
    parser = argparse.ArgumentParser(
        description='YOLOv8 Training Pipeline for Nav2 Detection',
        formatter_class=argparse.RawDescriptionHelpFormatter
    )

    # Mode selection
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        '--train', action='store_true',
        help='Train a model (default)'
    )
    mode_group.add_argument(
        '--validate', action='store_true',
        help='Validate a trained model'
    )
    mode_group.add_argument(
        '--export', type=str, metavar='MODEL',
        help='Export model to different format'
    )
    mode_group.add_argument(
        '--predict', type=str, metavar='SOURCE',
        help='Run inference on images/video'
    )
    mode_group.add_argument(
        '--create-sample', action='store_true',
        help='Create sample dataset.yaml configuration'
    )

    # Training arguments
    parser.add_argument(
        '--data', type=str, default='dataset.yaml',
        help='Path to dataset YAML configuration'
    )
    parser.add_argument(
        '--model', type=str, default='yolov8n.pt',
        help='Model to use (yolov8n/s/m/l/x.pt or checkpoint path)'
    )
    parser.add_argument(
        '--epochs', type=int, default=100,
        help='Number of training epochs'
    )
    parser.add_argument(
        '--imgsz', type=int, default=640,
        help='Input image size'
    )
    parser.add_argument(
        '--batch', type=int, default=16,
        help='Batch size'
    )
    parser.add_argument(
        '--device', type=str, default='',
        help='CUDA device (0, 0,1, cpu, or empty for auto)'
    )
    parser.add_argument(
        '--workers', type=int, default=8,
        help='Number of data loading workers'
    )
    parser.add_argument(
        '--project', type=str, default='runs/detect',
        help='Save results to project/name'
    )
    parser.add_argument(
        '--name', type=str, default='train',
        help='Experiment name'
    )
    parser.add_argument(
        '--resume', action='store_true',
        help='Resume training from last checkpoint'
    )
    parser.add_argument(
        '--patience', type=int, default=50,
        help='Early stopping patience (epochs)'
    )

    # Export arguments
    parser.add_argument(
        '--format', type=str, default='onnx',
        choices=['onnx', 'torchscript', 'engine', 'openvino', 'tflite'],
        help='Export format'
    )
    parser.add_argument(
        '--half', action='store_true',
        help='Use FP16 half precision for export'
    )

    # Other arguments
    parser.add_argument(
        '--conf', type=float, default=0.25,
        help='Confidence threshold for predictions'
    )

    args = parser.parse_args()

    # Check dependencies
    if not check_dependencies():
        sys.exit(1)

    # Execute requested mode
    if args.create_sample:
        create_sample_dataset_yaml('dataset_sample.yaml')

    elif args.export:
        export_model(
            model_path=args.export,
            format=args.format,
            imgsz=args.imgsz,
            half=args.half
        )

    elif args.validate:
        validate_model(
            model_path=args.model,
            data_yaml=args.data,
            imgsz=args.imgsz,
            batch=args.batch,
            device=args.device if args.device else None
        )

    elif args.predict:
        predict_demo(
            model_path=args.model,
            source=args.predict,
            imgsz=args.imgsz,
            conf=args.conf,
            device=args.device if args.device else None
        )

    else:
        # Default: train
        train_model(
            data_yaml=args.data,
            model=args.model,
            epochs=args.epochs,
            imgsz=args.imgsz,
            batch=args.batch,
            device=args.device,
            workers=args.workers,
            project=args.project,
            name=args.name,
            resume=args.resume,
            patience=args.patience
        )


if __name__ == '__main__':
    main()
