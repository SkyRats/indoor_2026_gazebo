"""Metric depth from a rectified stereo pair, with left/right consistency."""
import cv2
import numpy as np


class StereoDepth:
    def __init__(self, disparities, block_size):
        if disparities % 16 or disparities <= 0 or block_size % 2 != 1:
            raise ValueError('disparities must be a positive multiple of 16; block size odd')
        options = dict(numDisparities=disparities, blockSize=block_size,
                       P1=8*block_size**2, P2=32*block_size**2,
                       uniquenessRatio=10, speckleWindowSize=50, speckleRange=2,
                       disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        self.left = cv2.StereoSGBM_create(minDisparity=0, **options)
        self.right = cv2.StereoSGBM_create(minDisparity=-disparities, **options)

    def compute(self, left, right, left_p, right_p, minimum, maximum):
        if left.shape != right.shape or left.ndim != 2:
            raise ValueError('stereo images must have the same mono geometry')
        lp, rp = np.asarray(left_p).reshape(3, 4), np.asarray(right_p).reshape(3, 4)
        if not np.allclose(lp[:, :3], rp[:, :3], atol=1e-3) or lp[0, 0] <= 0:
            raise ValueError('rectified stereo intrinsics must agree')
        fx_baseline = lp[0, 3]-rp[0, 3]
        if fx_baseline <= 0:
            raise ValueError('stereo baseline must be positive')
        disparity = self.left.compute(left, right).astype(np.float32)/16
        reverse = self.right.compute(right, left).astype(np.float32)/16
        yy, xx = np.indices(left.shape)
        right_x = np.rint(xx-disparity).astype(np.int32)
        inside = (right_x >= 0) & (right_x < left.shape[1])
        matched = reverse[yy, np.clip(right_x, 0, left.shape[1]-1)]
        valid = inside & (disparity > 0) & (np.abs(disparity+matched) <= 1.0)
        depth = np.full(left.shape, np.nan, np.float32)
        depth[valid] = fx_baseline/disparity[valid]
        depth[(depth < minimum) | (depth > maximum)] = np.nan
        # Validity score, not a calibrated probability or ZED SDK confidence.
        confidence = np.where(np.isfinite(depth), 0.0, 100.0).astype(np.float32)
        return depth, confidence
