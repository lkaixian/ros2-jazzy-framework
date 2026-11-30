#!/usr/bin/env python3
"""Bake a YOLO-World vocabulary into a weights file, so object_detection_node (OBJECT_WORLD_MODEL) needs no CLIP on the robot.

The vocabulary is the stock detector's classes (yolo26s.pt, COCO) plus the extra prompts, so every label the macros and the LLM
already use stays valid. Needs the CLIP package once, here only: pip install git+https://github.com/ultralytics/CLIP.git
(set_classes also downloads the 338 MB CLIP ViT-B/32 weights into ./weights/clip).

  python3 tools/bake_world.py yolov8x-worldv2.pt models/yolov8x-worldv2-bag.pt 'black paper bag'
"""
import argparse


def vocabulary(base, extra):
    """base class names + the comma-separated extra prompts, in order, without duplicates or blanks."""
    return [w for w in dict.fromkeys([*base, *(w.strip() for w in extra.split(','))]) if w]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('world', help='YOLO-World weights, e.g. yolov8x-worldv2.pt (downloaded when missing)')
    ap.add_argument('out', help='baked weights; keep "-world" in the name')
    ap.add_argument('extra', help="comma-separated prompts, e.g. 'black paper bag'")
    ap.add_argument('--base', default='yolo26s.pt', help='detector whose classes are kept (default yolo26s.pt)')
    a = ap.parse_args()
    from ultralytics import YOLO, YOLOWorld
    names = vocabulary(YOLO(a.base).names.values(), a.extra)
    m = YOLOWorld(a.world)
    m.set_classes(names)
    m.save(a.out)
    print(f'{a.out}: {len(names)} classes, the last {names[-3:]}')


if __name__ == '__main__':
    main()
