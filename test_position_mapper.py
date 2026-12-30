import cv2

from youbot_control.color_reader.position_mapper import PositionMapper


image = cv2.imread("/tmp/color_camera_test.png")

mapper = PositionMapper()

regions = mapper.extract_rois(image)

preview = mapper.draw_rois(image)

cv2.imwrite(
    "/tmp/tile_rois_preview.png",
    preview
)

for tile_name, roi in regions.items():

    cv2.imwrite(
        f"/tmp/{tile_name}.png",
        roi
    )

    print(
        f"{tile_name}: ROI extracted successfully "
        f"{roi.shape}"
    )

print("All eight ROIs extracted successfully.")