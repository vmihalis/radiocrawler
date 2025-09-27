import cv2
import numpy as np
import time
import threading
from collections import deque
from typing import Optional, Tuple, List, Dict, Any
import json
import os

class VisualOdometry:
    """
    Visual Odometry/SLAM system for Picrawler robot.
    Provides pose estimation using camera input with extensible sensor fusion framework.
    """

    def __init__(self,
                 camera_matrix: Optional[np.ndarray] = None,
                 distortion_coeffs: Optional[np.ndarray] = None,
                 feature_detector: str = 'ORB',
                 max_features: int = 1000,
                 trajectory_buffer_size: int = 1000):

        # Camera calibration parameters (default values for typical RPi camera)
        if camera_matrix is None:
            self.camera_matrix = np.array([[640, 0, 320],
                                         [0, 640, 240],
                                         [0, 0, 1]], dtype=np.float32)
        else:
            self.camera_matrix = camera_matrix

        if distortion_coeffs is None:
            self.distortion_coeffs = np.zeros((4, 1), dtype=np.float32)
        else:
            self.distortion_coeffs = distortion_coeffs

        # Feature detection setup
        self.feature_detector_type = feature_detector
        self.max_features = max_features
        self._setup_feature_detector()

        # Pose tracking
        self.current_pose = np.eye(4, dtype=np.float32)  # 4x4 transformation matrix
        self.pose_history = deque(maxlen=trajectory_buffer_size)
        self.trajectory_3d = deque(maxlen=trajectory_buffer_size)

        # Frame tracking
        self.previous_frame = None
        self.previous_keypoints = None
        self.previous_descriptors = None
        self.frame_count = 0

        # State management
        self.is_initialized = False
        self.tracking_quality = 0.0
        self.lost_tracking = False

        # Threading
        self.processing_lock = threading.Lock()
        self.is_running = False

        # Sensor fusion framework (extensible for IMU, encoders, etc.)
        self.sensor_data = {}
        self.sensor_callbacks = {}

        # SLAM mapping (simple landmark tracking)
        self.landmarks = {}
        self.landmark_id_counter = 0

        # Configuration
        self.config = {
            'min_match_threshold': 10,
            'ransac_threshold': 1.0,
            'tracking_quality_threshold': 0.3,
            'keyframe_distance_threshold': 0.5,
            'scale_factor': 1.0  # Monocular scale recovery
        }

    def _setup_feature_detector(self):
        """Initialize the feature detector based on specified type."""
        if self.feature_detector_type == 'ORB':
            self.detector = cv2.ORB_create(nfeatures=self.max_features)
        elif self.feature_detector_type == 'SIFT':
            self.detector = cv2.SIFT_create(nfeatures=self.max_features)
        elif self.feature_detector_type == 'SURF':
            self.detector = cv2.xfeatures2d.SURF_create()
        else:
            raise ValueError(f"Unsupported feature detector: {self.feature_detector_type}")

        # Feature matcher
        if self.feature_detector_type == 'ORB':
            self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        else:
            self.matcher = cv2.BFMatcher(cv2.NORM_L2, crossCheck=True)

    def register_sensor(self, sensor_name: str, callback_func):
        """Register a sensor data callback for fusion."""
        self.sensor_callbacks[sensor_name] = callback_func
        self.sensor_data[sensor_name] = None

    def update_sensor_data(self, sensor_name: str, data: Any):
        """Update sensor data for fusion."""
        if sensor_name in self.sensor_data:
            self.sensor_data[sensor_name] = data

    def process_frame(self, frame: np.ndarray, timestamp: float = None) -> Dict[str, Any]:
        """
        Process a single frame for visual odometry.

        Args:
            frame: Input camera frame (BGR format)
            timestamp: Frame timestamp (optional)

        Returns:
            Dictionary containing pose estimation results
        """
        if timestamp is None:
            timestamp = time.time()

        with self.processing_lock:
            return self._process_frame_internal(frame, timestamp)

    def _process_frame_internal(self, frame: np.ndarray, timestamp: float) -> Dict[str, Any]:
        """Internal frame processing logic."""
        result = {
            'pose': self.current_pose.copy(),
            'tracking_quality': self.tracking_quality,
            'is_lost': self.lost_tracking,
            'frame_count': self.frame_count,
            'timestamp': timestamp
        }

        # Convert to grayscale for feature detection
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Detect features and compute descriptors
        keypoints, descriptors = self.detector.detectAndCompute(gray, None)

        if not self.is_initialized:
            # Initialize tracking with first frame
            self.previous_frame = gray.copy()
            self.previous_keypoints = keypoints
            self.previous_descriptors = descriptors
            self.is_initialized = True
            self.frame_count = 1

            # Store initial pose
            self.pose_history.append((timestamp, self.current_pose.copy()))
            self.trajectory_3d.append([0, 0, 0])

            result['is_initialized'] = True
            return result

        # Match features with previous frame
        if descriptors is not None and self.previous_descriptors is not None:
            matches = self._match_features(descriptors, self.previous_descriptors)

            if len(matches) >= self.config['min_match_threshold']:
                # Estimate pose change
                pose_change = self._estimate_pose_change(keypoints, self.previous_keypoints, matches)

                if pose_change is not None:
                    # Update current pose
                    self.current_pose = self.current_pose @ pose_change

                    # Calculate tracking quality
                    self.tracking_quality = min(1.0, len(matches) / (self.max_features * 0.5))
                    self.lost_tracking = False

                    # Store pose in history
                    self.pose_history.append((timestamp, self.current_pose.copy()))

                    # Extract translation for 3D trajectory
                    translation = self.current_pose[:3, 3]
                    self.trajectory_3d.append(translation.tolist())

                    # Update landmarks (simple mapping)
                    self._update_landmarks(keypoints, descriptors, matches)

                else:
                    self.tracking_quality = 0.0
                    self.lost_tracking = True
            else:
                self.tracking_quality = 0.0
                self.lost_tracking = True

        # Update for next frame
        self.previous_frame = gray.copy()
        self.previous_keypoints = keypoints
        self.previous_descriptors = descriptors
        self.frame_count += 1

        # Apply sensor fusion if available
        self._apply_sensor_fusion(result, timestamp)

        result.update({
            'pose': self.current_pose.copy(),
            'tracking_quality': self.tracking_quality,
            'is_lost': self.lost_tracking,
            'num_features': len(keypoints),
            'num_matches': len(matches) if 'matches' in locals() else 0
        })

        return result

    def _match_features(self, desc1: np.ndarray, desc2: np.ndarray) -> List:
        """Match features between current and previous frame."""
        if desc1 is None or desc2 is None:
            return []

        try:
            matches = self.matcher.match(desc1, desc2)
            # Sort matches by distance (quality)
            matches = sorted(matches, key=lambda x: x.distance)
            return matches
        except cv2.error:
            return []

    def _estimate_pose_change(self, kp1: List, kp2: List, matches: List) -> Optional[np.ndarray]:
        """Estimate pose change between frames using essential matrix."""
        if len(matches) < 8:  # Minimum for essential matrix
            return None

        # Extract matched points
        pts1 = np.float32([kp1[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
        pts2 = np.float32([kp2[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)

        # Find essential matrix
        E, mask = cv2.findEssentialMat(pts1, pts2, self.camera_matrix,
                                      method=cv2.RANSAC,
                                      prob=0.999,
                                      threshold=self.config['ransac_threshold'])

        if E is None:
            return None

        # Recover pose from essential matrix
        _, R, t, mask = cv2.recoverPose(E, pts1, pts2, self.camera_matrix)

        # Create transformation matrix
        transform = np.eye(4, dtype=np.float32)
        transform[:3, :3] = R
        transform[:3, 3] = (t * self.config['scale_factor']).flatten()

        return transform

    def _update_landmarks(self, keypoints: List, descriptors: np.ndarray, matches: List):
        """Update landmark map (simple version)."""
        # This is a simplified landmark tracking - can be extended
        for match in matches[:50]:  # Limit to best matches
            kp = keypoints[match.queryIdx]
            # Store landmark with 2D position and descriptor
            landmark_id = f"lm_{self.landmark_id_counter}"
            self.landmarks[landmark_id] = {
                'position_2d': kp.pt,
                'descriptor': descriptors[match.queryIdx] if descriptors is not None else None,
                'last_seen': time.time()
            }
            self.landmark_id_counter += 1

    def _apply_sensor_fusion(self, result: Dict, timestamp: float):
        """Apply sensor fusion with other sensors (IMU, encoders, etc.)."""
        # Placeholder for sensor fusion implementation
        # This can be extended to integrate IMU data, wheel encoders, etc.

        for sensor_name, callback in self.sensor_callbacks.items():
            if self.sensor_data[sensor_name] is not None:
                try:
                    fused_data = callback(self.sensor_data[sensor_name], result, timestamp)
                    result[f'{sensor_name}_fusion'] = fused_data
                except Exception as e:
                    print(f"Sensor fusion error for {sensor_name}: {e}")

    def get_current_pose(self) -> np.ndarray:
        """Get the current robot pose as 4x4 transformation matrix."""
        with self.processing_lock:
            return self.current_pose.copy()

    def get_position(self) -> Tuple[float, float, float]:
        """Get current position as (x, y, z) tuple."""
        pose = self.get_current_pose()
        return tuple(pose[:3, 3])

    def get_trajectory(self) -> List[List[float]]:
        """Get the full trajectory as list of [x, y, z] positions."""
        with self.processing_lock:
            return list(self.trajectory_3d)

    def get_pose_history(self) -> List[Tuple[float, np.ndarray]]:
        """Get pose history as list of (timestamp, pose_matrix) tuples."""
        with self.processing_lock:
            return list(self.pose_history)

    def reset_tracking(self):
        """Reset the visual odometry system."""
        with self.processing_lock:
            self.current_pose = np.eye(4, dtype=np.float32)
            self.pose_history.clear()
            self.trajectory_3d.clear()
            self.previous_frame = None
            self.previous_keypoints = None
            self.previous_descriptors = None
            self.is_initialized = False
            self.tracking_quality = 0.0
            self.lost_tracking = False
            self.frame_count = 0
            self.landmarks.clear()
            self.landmark_id_counter = 0

    def save_trajectory(self, filepath: str):
        """Save trajectory to JSON file."""
        trajectory_data = {
            'trajectory_3d': list(self.trajectory_3d),
            'pose_history': [(ts, pose.tolist()) for ts, pose in self.pose_history],
            'landmarks': self.landmarks,
            'config': self.config
        }

        with open(filepath, 'w') as f:
            json.dump(trajectory_data, f, indent=2)

    def load_trajectory(self, filepath: str):
        """Load trajectory from JSON file."""
        if not os.path.exists(filepath):
            return False

        try:
            with open(filepath, 'r') as f:
                data = json.load(f)

            self.trajectory_3d = deque(data['trajectory_3d'], maxlen=self.trajectory_3d.maxlen)

            pose_history = []
            for ts, pose_list in data['pose_history']:
                pose_history.append((ts, np.array(pose_list, dtype=np.float32)))
            self.pose_history = deque(pose_history, maxlen=self.pose_history.maxlen)

            if pose_history:
                self.current_pose = pose_history[-1][1].copy()

            self.landmarks = data.get('landmarks', {})
            self.config.update(data.get('config', {}))

            return True
        except Exception as e:
            print(f"Error loading trajectory: {e}")
            return False