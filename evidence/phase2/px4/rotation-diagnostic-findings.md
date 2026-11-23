# Optical-flow centered-rotation diagnostic

Image-only diagnostic using the actual linked pinned OpticalFlow library. These synthetic transformations are **not flight evidence** and do not establish hardware PMW3901 behavior. No library or PX4 change was made.

The fixture uses a large source image and tightly packed100×100 center crop, avoiding synthetic black-border intrusion. The focal length matches the Phase2 camera:50/tan(.733038/2)=130.254px. A20-frame stationary warmup precedes each90degree image turn;10 stationary frames afterward capture the limiter's final publication. Translation-only and combined controls use known center displacement from successive image transforms. Each case runs in a fresh process because the pinned tracker/limiter have static state. Seeds71/72 and principal points49.5/50 are recorded.

The original output fields sum publications labelledmotion; the complete_motion_plus_settle block includes the final delayed publication and covers the complete commanded turn/control sequence. The table uses the latter error norm. Quality ranges refer to motion publications; all counted measurements meet the unchanged100 threshold.

| Case | Degrees per frame | Motion quality range | Integrated center-flow error(rad) |
|---|---:|---:|---:|
| still | 0 | 255–255 | 0.000000 |
| translation | 0 | 159–248 | 0.001466 |
| yaw1 | 1 | 172–255 | 0.220976 |
| yaw2 | 2 | 179–248 | 0.197922 |
| yaw2-center50 | 2 | 191–248 | 0.216568 |
| yaw2-seed72 | 2 | 185–242 | 0.261476 |
| combined | 1 | 159–248 | 0.256316 |
| yaw-negative | -1 | 172–236 | 0.170200 |
| yaw-quarter | 0.25 | 153–242 | 0.195968 |
| yaw-half | 0.5 | 153–248 | 0.203803 |
| floor-yaw1 | 1 | 178–248 | 0.195945 |
| floor-translation | 0 | 146–236 | 0.000566 |

Stationary control gives exactly zero flow. Pure rotation has zero true focal-point translation, yet the library reports large, high-quality translation. The actual floor PNG transformed as an image shows the same defect. Slowing rotation reduces instantaneous error but leaves a similar integrated bias across the fixed angle.

Source explanation:flow_opencv.cpp computes the mean of tracked feature displacements, then axiswise confidence clipping and another mean. For a centered rotationp'=c+R(p-c), the resulting mean displacement is(R-I)(mean(p)-c), which vanishes only for a centroid exactly atc. Tracking losses, asymmetric texture and confidence filtering change that centroid. The tracker's20-feature,4×4bin initialization does not guarantee centroid symmetry. This is distinct from the already-recorded zero-variance comparison patch.

A principled image-only correction is a robust motion-model fit to valid previous/current feature correspondences, evaluated at the calibrated principal point:c'=H(c), flow=c'-c. A similarity/affine fit handles this in-plane test; a planar homography additionally represents perspective changes of the floor. Model choice needs validation against real roll/pitch, translation, mixed motion and perspective/noise. Preserve actual roll/pitch-induced center motion for EKF gyro compensation; do not zero all rotational flow. Require adequate geometric spread and inlier support and bounded reprojection residual. Missing/degenerate/blank data must remain invalid. No simulator pose/velocity or hidden geometry is needed.

This demonstrates a real measurement defect consistent with the yaw-flight drift. It does not prove the defect accounts for every observed flight error or certify a proposed correction. The failed yaw run remains failed; no Phase2 acceptance follows from these fixtures. Exact compile commands, library/source/texture hashes and linkage are inrotation-diagnostic-summary.json; per-publication measurements and PNGs retain therotation-diagnostic-prefix.
