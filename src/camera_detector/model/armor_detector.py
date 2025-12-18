from model.armor_light_classifier import ArmorLightClassifier
from model.digit_classifier.predictor import DigitClassifier
import PIL
import cv2


class_names = [
    "B1",
    "B2",
    "B3",
    "B4",
    "BS",
    "R1",
    "R2",
    "R3",
    "R4",
    "RS",
    "G1",
    "G2",
    "G3",
    "G4",
    "GS",  # dead
]

class TwoStepArmorDetectorClassifier:
    """A two-step armor detector and classifier that first detects armor plates
    1. The first step uses an armor detector to find the positions of armor plates in the image. Also returns the colors.
    2. The second step crops the detected armor plates and classifies them using a digit classifier.
    """

    def __init__(self, armor_detector_model, digit_classifier_model):
        """
        Initialize the TwoStepArmorDetectorClassifier with armor detector and digit classifier models.

        Args:
            armor_detector_model: The model used for detecting armor plates.
            digit_classifier_model: The model used for classifying the detected armor plates.
        """
        self.armor_detector_model = armor_detector_model
        self.digit_classifier = digit_classifier_model

    @classmethod
    def from_config(cls, config):
        from model.yolov12.predictor import Predictor

        original_armor_detector = Predictor(
            model_path=config["armor_detector"]["weights_path"],
            img_size=config["armor_detector"]["img_size"],
            max_det=config["armor_detector"]["max_det"],
            conf_thres=config["armor_detector"]["conf_thres"],
            iou_thres=config["armor_detector"]["iou_thres"],
        )
        digit_classifier = DigitClassifier(
            model_type=config["armor_detector"]["digit_model_type"],
            weights_path=config["armor_detector"]["digit_weights_path"],
        )

        armor_detector = TwoStepArmorDetectorClassifier(
            armor_detector_model=original_armor_detector,
            digit_classifier_model=digit_classifier,
        )
        return armor_detector

    def predict_batch(self, imgs):
        """
        保持与YOLOv5Detector相同的接口

        Args:
            imgs: List of numpy arrays (images)

        Returns:
            tuple: (detections_list, annotated_images_list)
                - detections_list: List[List[tuple(class_id, xyxy, confidence)]]
                - annotated_images_list: List of annotated images
        """
        import time

        start = time.time()
        raw_detections_list, annotated_images_list = (
            self.armor_detector_model.predict_batch(imgs)
        )
        print(f"Time for armor position detection: {time.time() - start:.4f} seconds")

        # Step 2: 收集所有装甲板区域
        all_armor_crops = []
        all_detection_info = []

        for img_idx, (img, raw_detections) in enumerate(zip(imgs, raw_detections_list)):
            if not raw_detections:  # 如果没有检测到装甲板
                continue

            # 提取装甲板区域
            for detection in raw_detections:
                color_id, xyxy, confidence = detection
                x1, y1, x2, y2 = map(int, xyxy)

                # 裁剪装甲板区域
                crop = img[y1:y2, x1:x2]
                if crop.size > 0:  # 确保裁剪区域有效
                    all_armor_crops.append(crop)
                    all_detection_info.append((img_idx, xyxy, confidence, color_id))

        # Step 3: 一起分类所有装甲板
        enhanced_detections_list = [[] for _ in imgs]  # 初始化结果列表
        if all_armor_crops:
            # 批量分类所有装甲板
            pattern_indexes, digit_confs = self.digit_classifier.predict_batch(
                [PIL.Image.fromarray(img).convert("RGB") for img in all_armor_crops],
                return_names=False,
            )
            for (img_idx, xyxy, yolo_conf, color_id), pattern_id, digit_conf in zip(
                all_detection_info, pattern_indexes, digit_confs
            ):
                if pattern_id == 5:  # 前哨站
                    continue  
                if color_id == 0:  # dead
                    armor_id = pattern_id + 10
                elif color_id == 1:  # red
                    armor_id = pattern_id + 5
                else:  # blue
                    armor_id = pattern_id

                max_digit_conf = max(digit_conf)
                enhanced_detections_list[img_idx].append(
                    (armor_id, xyxy, max_digit_conf)
                )
        return enhanced_detections_list, annotated_images_list


    def predict(self, img):
        """
        单张图像预测，保持接口一致性
        """
        detections_list, annotated_images_list = self.predict_batch([img])
        return detections_list[0], annotated_images_list[0]

