#!/usr/bin/env python3
"""Train the landing pad detector."""
import argparse

from ultralytics import YOLO

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", default="config/landing_pad.yaml", help="dataset description")
    parser.add_argument("--weights", default="yolo11n-obb.pt", help="pretrained weights")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default=None, help="e.g. 0 or cpu")
    args = vars(parser.parse_args())
    YOLO(args.pop("weights")).train(**args)
