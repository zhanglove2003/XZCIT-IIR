#!/usr/bin/env python3
"""Generate a pixel-aligned Nav2 KeepoutFilter PGM mask from a red-line annotated map.
根据红线标注图生成与原始地图像素级对齐的 Nav2 KeepoutFilter 禁行掩膜 PGM。
"""

import argparse
from pathlib import Path
import sys
import cv2
import numpy as np
import yaml


def rotate_image(img: np.ndarray, angle: int) -> np.ndarray:
    """Rotate image by a right-angle multiple (0, 90, 180, 270 degrees clockwise).
    按直角倍数（顺时针 0、90、180、270 度）旋转图像。
    """
    if angle == 0:
        return img
    if angle == 90:
        return cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    if angle == 180:
        return cv2.rotate(img, cv2.ROTATE_180)
    if angle == 270:
        return cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    raise ValueError(f"Unsupported rotation angle: {angle}. Use 0, 90, 180, or 270.")


def extract_red_mask(bgr: np.ndarray) -> np.ndarray:
    """Extract pure red annotation strokes in HSV space while rejecting orange markers.
    在 HSV 空间提取纯红色标注线条，同时过滤橙色小车箭头等偏橙色标记。
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    # Keep hue strictly near 0 and 180 so orange robot markers (H ~ 15-25) are excluded.
    # 将色相严格限制在 0 与 180 附近，以排除橙色小车箭头（H 约 15-25）。
    lower_red_1 = np.array([0, 120, 100], dtype=np.uint8)
    upper_red_1 = np.array([10, 255, 255], dtype=np.uint8)
    lower_red_2 = np.array([170, 120, 100], dtype=np.uint8)
    upper_red_2 = np.array([180, 255, 255], dtype=np.uint8)

    mask = cv2.inRange(hsv, lower_red_1, upper_red_1) | cv2.inRange(hsv, lower_red_2, upper_red_2)

    # Remove tiny isolated red speckles with morphological opening.
    # 通过形态学开运算去除孤立的红色小噪点。
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return mask


def build_feature_valid_mask(bgr: np.ndarray, red_mask: np.ndarray) -> np.ndarray:
    """Mask out red strokes and dark UI overlay buttons before feature extraction.
    在特征提取前屏蔽红色线条和深色网页按钮覆盖层。
    """
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    valid = np.full(gray.shape, 255, dtype=np.uint8)

    # Exclude dilated red strokes so annotations do not interfere with wall keypoints.
    # 排除膨胀后的红线区域，避免标注线条干扰真实墙体特征点。
    dilate_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
    valid[cv2.dilate(red_mask, dilate_kernel) > 0] = 0

    # Exclude screenshot border margins where dark navigation arrows/toolbars sit.
    # 排除截图边缘深色翻页按钮与底部工具栏所在的区域。
    h, w = gray.shape
    ui_dark = gray < 45
    border_zone = np.zeros_like(ui_dark)
    border_zone[:, : int(w * 0.10)] = True
    border_zone[:, int(w * 0.90) :] = True
    border_zone[int(h * 0.88) :, :] = True
    border_zone[: int(h * 0.05), :] = True
    valid[ui_dark & border_zone] = 0
    return valid


def register_annotated_to_orig(
    orig_gray: np.ndarray, ann_bgr: np.ndarray, ann_valid_mask: np.ndarray
) -> tuple[np.ndarray, int, int]:
    """Estimate a 2D similarity transform (scale + rotation + translation) via RANSAC.
    使用 RANSAC 估计二维相似变换矩阵（缩放 + 旋转 + 平移），避免透视畸变。
    """
    ann_gray = cv2.cvtColor(ann_bgr, cv2.COLOR_BGR2GRAY)

    # Prefer SIFT for scale-invariant map alignment; fall back to ORB if SIFT is unavailable.
    # 优先使用 SIFT 实现尺度不变地图配准；若环境缺少 SIFT 则回退至 ORB。
    if hasattr(cv2, "SIFT_create"):
        detector = cv2.SIFT_create(nfeatures=4000)
        norm_type = cv2.NORM_L2
    else:
        detector = cv2.ORB_create(nfeatures=4000)
        norm_type = cv2.NORM_HAMMING

    kp_ann, des_ann = detector.detectAndCompute(ann_gray, ann_valid_mask)
    kp_orig, des_orig = detector.detectAndCompute(orig_gray, None)

    if des_ann is None or des_orig is None or len(kp_ann) < 10 or len(kp_orig) < 10:
        raise RuntimeError("Insufficient keypoints detected for automatic map registration.")

    matcher = cv2.BFMatcher(norm_type)
    knn_matches = matcher.knnMatch(des_ann, des_orig, k=2)

    # Apply Lowe's ratio test to keep high-confidence wall correspondences.
    # 应用 Lowe 比率测试保留高置信度的墙体对应点。
    good_matches = [m for m, n in knn_matches if m.distance < 0.75 * n.distance]
    if len(good_matches) < 8:
        raise RuntimeError(f"Too few good feature matches ({len(good_matches)}).")

    pts_ann = np.float32([kp_ann[m.queryIdx].pt for m in good_matches]).reshape(-1, 1, 2)
    pts_orig = np.float32([kp_orig[m.trainIdx].pt for m in good_matches]).reshape(-1, 1, 2)

    matrix, inliers = cv2.estimateAffinePartial2D(
        pts_ann,
        pts_orig,
        method=cv2.RANSAC,
        ransacReprojThreshold=3.0,
        maxIters=5000,
        confidence=0.995,
    )
    if matrix is None or inliers is None:
        raise RuntimeError("RANSAC failed to estimate affine similarity transform.")

    inlier_count = int(inliers.sum())
    return matrix, inlier_count, len(good_matches)


def build_keepout_pgm(warped_red: np.ndarray, close_px: int) -> np.ndarray:
    """Convert a closed red boundary into a Nav2 trinary keepout PGM (0=keepout, 254=free).
    将闭合红线边界转换为 Nav2 三值禁行掩膜 PGM（0=禁行，254=可通行）。
    """
    h, w = warped_red.shape

    # Close small gaps in the red loop so flood-fill does not leak into the interior.
    # 闭合红线中的微小缺口，防止泛洪填充渗入允许通行区域内部。
    ksize = max(3, close_px | 1)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ksize, ksize))
    boundary = cv2.morphologyEx(warped_red, cv2.MORPH_CLOSE, kernel)

    # Pad by 1 pixel so flood-fill from (0, 0) reaches the entire exterior region.
    # 四周扩展 1 像素边框，确保从 (0, 0) 出发的泛洪填充覆盖全部外侧区域。
    padded = cv2.copyMakeBorder(boundary, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    ff_mask = np.zeros((h + 4, w + 4), dtype=np.uint8)
    exterior = padded.copy()
    cv2.floodFill(exterior, ff_mask, (0, 0), 128)
    exterior = exterior[1:-1, 1:-1]

    # Interior pixels remain 0 in `exterior` (neither red boundary nor flood-filled outside).
    # 在 exterior 中仍为 0 的像素即为红线内部区域（既非红线也非外侧泛洪区）。
    allowed_interior = exterior == 0

    # Nav2 trinary map convention: 0 = lethal keepout, 254 = free/allowed.
    # Nav2 三值地图约定：0 = 致命禁行区，254 = 允许通行自由区。
    keepout_pgm = np.zeros((h, w), dtype=np.uint8)
    keepout_pgm[allowed_interior] = 254
    return keepout_pgm


def write_keepout_yaml(orig_yaml_path: Path, out_yaml_path: Path, pgm_filename: str) -> None:
    """Write keepout YAML preserving exact resolution and origin from the original map.
    生成禁行掩膜 YAML，严格沿用原地图的分辨率（resolution）与原点（origin）。
    """
    with orig_yaml_path.open("r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)

    meta["image"] = pgm_filename
    meta["mode"] = "trinary"
    meta["negate"] = 0
    meta["occupied_thresh"] = 0.65
    meta["free_thresh"] = 0.196

    with out_yaml_path.open("w", encoding="utf-8", newline="\n") as f:
        yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)


def save_overlay_preview(
    orig_gray: np.ndarray, warped_red: np.ndarray, keepout_pgm: np.ndarray, preview_path: Path
) -> None:
    """Save a visual overlay image to verify pixel alignment before deploying to the robot.
    保存可视化叠加预览图，用于上板部署前人工核验像素对齐精度。
    """
    preview = cv2.cvtColor(orig_gray, cv2.COLOR_GRAY2BGR)
    # Tint keepout zone with semi-transparent red and draw the aligned red border in green.
    # 将禁行区叠加半透明红色遮罩，并将配准后的红线边界以绿色高亮显示。
    keepout_zone = keepout_pgm == 0
    tint = preview.copy()
    tint[keepout_zone] = (tint[keepout_zone] * 0.55 + np.array([0, 0, 115])).astype(np.uint8)
    preview = tint
    preview[warped_red > 0] = (0, 220, 0)
    cv2.imwrite(str(preview_path), preview)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate Nav2 KeepoutFilter PGM from red-line map.")
    parser.add_argument("--orig", required=True, type=Path, help="Original map PGM (deployed)")
    parser.add_argument("--orig-yaml", required=True, type=Path, help="Original map YAML")
    parser.add_argument("--annotated", required=True, type=Path, help="Red-line annotated image")
    parser.add_argument("--out-dir", required=True, type=Path, help="Output directory")
    parser.add_argument("--rotate", type=int, default=180, choices=[0, 90, 180, 270], help="Clockwise rotation")
    parser.add_argument("--close-px", type=int, default=7, help="Morphological close kernel size in px")
    args = parser.parse_args()

    orig_gray = cv2.imread(str(args.orig), cv2.IMREAD_GRAYSCALE)
    if orig_gray is None:
        print(f"ERROR: Failed to read original PGM: {args.orig}", file=sys.stderr)
        return 1

    ann_bgr = cv2.imread(str(args.annotated), cv2.IMREAD_COLOR)
    if ann_bgr is None:
        print(f"ERROR: Failed to read annotated image: {args.annotated}", file=sys.stderr)
        return 1

    ann_rot = rotate_image(ann_bgr, args.rotate)
    red_mask = extract_red_mask(ann_rot)
    valid_mask = build_feature_valid_mask(ann_rot, red_mask)

    matrix, inliers, total_matches = register_annotated_to_orig(orig_gray, ann_rot, valid_mask)
    scale = float(np.hypot(matrix[0, 0], matrix[0, 1]))
    rot_deg = float(np.degrees(np.arctan2(matrix[1, 0], matrix[0, 0])))
    print(f"[INFO] Registration succeeded: inliers={inliers}/{total_matches}, scale={scale:.4f}, residual_rot={rot_deg:.2f} deg")

    h, w = orig_gray.shape
    warped_red = cv2.warpAffine(red_mask, matrix, (w, h), flags=cv2.INTER_NEAREST, borderValue=0)
    keepout_pgm = build_keepout_pgm(warped_red, args.close_px)

    free_ratio = float(np.mean(keepout_pgm == 254)) * 100.0
    print(f"[INFO] Output size={w}x{h} (matches original), allowed_area={free_ratio:.1f}%")
    if free_ratio < 5.0 or free_ratio > 95.0:
        print("[WARN] Allowed area ratio looks unusual; inspect keepout_overlay_preview.png and adjust --close-px.", file=sys.stderr)

    args.out_dir.mkdir(parents=True, exist_ok=True)
    stem = args.orig.stem
    out_pgm = args.out_dir / f"{stem}_keepout.pgm"
    out_yaml = args.out_dir / f"{stem}_keepout.yaml"
    out_preview = args.out_dir / f"{stem}_keepout_preview.png"

    cv2.imwrite(str(out_pgm), keepout_pgm)
    write_keepout_yaml(args.orig_yaml, out_yaml, out_pgm.name)
    save_overlay_preview(orig_gray, warped_red, keepout_pgm, out_preview)

    print(f"[OK] Saved: {out_pgm}")
    print(f"[OK] Saved: {out_yaml}")
    print(f"[OK] Saved preview: {out_preview}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
