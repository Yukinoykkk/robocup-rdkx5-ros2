"""Pre/postprocessing for the supplied YOLO11 detection ONNX export."""
import cv2
import numpy as np


def prepare_image(frame, width, height):
    source_h, source_w = frame.shape[:2]
    scale = min(width / source_w, height / source_h)
    resized_w, resized_h = round(source_w * scale), round(source_h * scale)
    left, top = (width - resized_w) // 2, (height - resized_h) // 2
    image = np.full((height, width, 3), 114, dtype=np.uint8)
    image[top:top + resized_h, left:left + resized_w] = cv2.resize(frame, (resized_w, resized_h))
    tensor = np.ascontiguousarray(image[:, :, ::-1].transpose(2, 0, 1), dtype=np.float32)
    tensor /= 255.0
    return tensor[None], (resized_w / source_w, resized_h / source_h, left, top)


def decode_detections(output, names, transform, source_w, source_h, threshold, iou_threshold):
    output = np.asarray(output)
    expected = 4 + len(names)
    if output.ndim != 3 or output.shape[0] != 1 or output.shape[1] != expected:
        raise ValueError(f'Expected YOLO11 output [1, {expected}, N], got {output.shape}')
    predictions = output[0].T
    classes = predictions[:, 4:].argmax(axis=1)
    scores = predictions[np.arange(len(predictions)), 4 + classes]
    keep = np.isfinite(predictions).all(axis=1) & (scores >= threshold)
    predictions, classes, scores = predictions[keep], classes[keep], scores[keep]
    if not len(scores):
        return []
    boxes = predictions[:, :4].copy()
    boxes[:, :2] -= boxes[:, 2:] / 2
    boxes[:, 2:] += boxes[:, :2]
    sx, sy, left, top = transform
    boxes[:, [0, 2]] = np.clip((boxes[:, [0, 2]] - left) / sx, 0, source_w)
    boxes[:, [1, 3]] = np.clip((boxes[:, [1, 3]] - top) / sy, 0, source_h)
    # Suppress only boxes of the same class; coordinates are in the source image.
    selected = []
    for class_id in np.unique(classes):
        order = np.flatnonzero(classes == class_id)
        order = order[np.argsort(-scores[order])]
        while order.size and len(selected) < 100:
            index = int(order[0])
            order = order[1:]
            area = np.prod(np.maximum(0, boxes[index, 2:] - boxes[index, :2]))
            if area <= 0:
                continue
            selected.append(index)
            if not order.size:
                break
            intersection = np.prod(np.maximum(0, np.minimum(boxes[index, 2:], boxes[order, 2:]) -
                                             np.maximum(boxes[index, :2], boxes[order, :2])), axis=1)
            other_area = np.prod(np.maximum(0, boxes[order, 2:] - boxes[order, :2]), axis=1)
            iou = intersection / np.maximum(area + other_area - intersection, 1e-9)
            order = order[iou <= iou_threshold]
    selected.sort(key=lambda i: -scores[i])
    detections = []
    for i in selected:
        box = boxes[i]
        detections.append({
            'class_id': int(classes[i]), 'name': names[int(classes[i])],
            'confidence': float(scores[i]), 'bbox': box.tolist(),
            'x_min': float(box[0]), 'y_min': float(box[1]),
            'x_max': float(box[2]), 'y_max': float(box[3]),
            'area_px2': float(max(0.0, box[2] - box[0]) * max(0.0, box[3] - box[1])),
            'center_x': float((box[0] + box[2]) * 0.5),
            'center_y': float((box[1] + box[3]) * 0.5)})
    return detections
