import cv2
import numpy as np
import os
import glob
import json
from typing import Optional, Tuple, List

class CameraCalibration:
    """
    Camera calibration utility for Picrawler visual odometry.
    Provides intrinsic camera parameter estimation for accurate pose tracking.
    """

    def __init__(self, checkerboard_size: Tuple[int, int] = (9, 6), square_size: float = 2.0):
        """
        Initialize camera calibration.

        Args:
            checkerboard_size: (width, height) of checkerboard pattern
            square_size: Size of checkerboard squares in cm
        """
        self.checkerboard_size = checkerboard_size
        self.square_size = square_size

        # Prepare object points for checkerboard
        self.objp = np.zeros((checkerboard_size[0] * checkerboard_size[1], 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:checkerboard_size[0], 0:checkerboard_size[1]].T.reshape(-1, 2)
        self.objp *= square_size

        # Storage for calibration points
        self.objpoints = []  # 3D points in real world space
        self.imgpoints = []  # 2D points in image plane

        # Calibration results
        self.camera_matrix = None
        self.distortion_coeffs = None
        self.rvecs = None
        self.tvecs = None
        self.calibration_error = None

    def add_calibration_image(self, image: np.ndarray) -> bool:
        """
        Add a calibration image to the dataset.

        Args:
            image: Calibration image containing checkerboard pattern

        Returns:
            True if pattern was found and added, False otherwise
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Find checkerboard corners
        ret, corners = cv2.findChessboardCorners(gray, self.checkerboard_size, None)

        if ret:
            # Refine corner positions
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners_refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

            self.objpoints.append(self.objp)
            self.imgpoints.append(corners_refined)

            return True

        return False

    def calibrate_from_images(self, image_folder: str, image_pattern: str = "*.jpg") -> bool:
        """
        Calibrate camera from a folder of images.

        Args:
            image_folder: Folder containing calibration images
            image_pattern: Pattern to match image files

        Returns:
            True if calibration successful, False otherwise
        """
        image_paths = glob.glob(os.path.join(image_folder, image_pattern))

        if len(image_paths) == 0:
            print(f"No images found in {image_folder} with pattern {image_pattern}")
            return False

        successful_images = 0

        for image_path in image_paths:
            image = cv2.imread(image_path)
            if image is None:
                continue

            if self.add_calibration_image(image):
                successful_images += 1
                print(f"Added calibration image: {os.path.basename(image_path)}")

        print(f"Successfully processed {successful_images}/{len(image_paths)} images")

        if successful_images < 10:
            print("Warning: Less than 10 images used for calibration. Results may be inaccurate.")

        return self.perform_calibration()

    def calibrate_live(self, capture_count: int = 20) -> bool:
        """
        Perform live calibration using camera feed.

        Args:
            capture_count: Number of calibration images to capture

        Returns:
            True if calibration successful, False otherwise
        """
        try:
            from vilib import Vilib
            import time

            # Start camera
            Vilib.camera_start(vflip=False, hflip=False)
            Vilib.display(local=True, web=False)
            time.sleep(1)

            captured = 0
            print(f"Live calibration: Position checkerboard and press SPACE to capture ({capture_count} images needed)")
            print("Press 'q' to quit early and calibrate with current images")

            while captured < capture_count:
                # Get current frame
                frame = Vilib.img.copy()

                # Check for checkerboard
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                ret, corners = cv2.findChessboardCorners(gray, self.checkerboard_size, None)

                # Display frame with overlay
                display_frame = frame.copy()
                if ret:
                    cv2.drawChessboardCorners(display_frame, self.checkerboard_size, corners, ret)
                    cv2.putText(display_frame, "Pattern found - Press SPACE to capture",
                              (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                else:
                    cv2.putText(display_frame, "Position checkerboard pattern",
                              (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

                cv2.putText(display_frame, f"Captured: {captured}/{capture_count}",
                          (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

                cv2.imshow('Calibration', display_frame)

                key = cv2.waitKey(1) & 0xFF
                if key == ord(' ') and ret:
                    if self.add_calibration_image(frame):
                        captured += 1
                        print(f"Captured image {captured}/{capture_count}")
                        time.sleep(0.5)  # Prevent multiple captures

                elif key == ord('q'):
                    break

            cv2.destroyAllWindows()
            Vilib.camera_close()

            if captured >= 5:
                return self.perform_calibration()
            else:
                print("Not enough images captured for calibration")
                return False

        except ImportError:
            print("vilib not available for live calibration")
            return False

    def perform_calibration(self) -> bool:
        """
        Perform camera calibration using collected points.

        Returns:
            True if calibration successful, False otherwise
        """
        if len(self.objpoints) < 5:
            print("Not enough calibration points. Need at least 5 images.")
            return False

        # Get image dimensions from first image
        if len(self.imgpoints) > 0:
            image_size = (len(self.imgpoints[0][0]), len(self.imgpoints[0]))

        # Perform calibration
        ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            self.objpoints, self.imgpoints, image_size, None, None)

        if ret:
            self.camera_matrix = camera_matrix
            self.distortion_coeffs = dist_coeffs
            self.rvecs = rvecs
            self.tvecs = tvecs

            # Calculate reprojection error
            total_error = 0
            for i in range(len(self.objpoints)):
                imgpoints2, _ = cv2.projectPoints(self.objpoints[i], rvecs[i], tvecs[i],
                                                camera_matrix, dist_coeffs)
                error = cv2.norm(self.imgpoints[i], imgpoints2, cv2.NORM_L2) / len(imgpoints2)
                total_error += error

            self.calibration_error = total_error / len(self.objpoints)

            print(f"Calibration successful!")
            print(f"RMS reprojection error: {self.calibration_error:.4f}")
            print(f"Camera matrix:\n{camera_matrix}")
            print(f"Distortion coefficients:\n{dist_coeffs.flatten()}")

            return True

        print("Calibration failed")
        return False

    def save_calibration(self, filepath: str):
        """Save calibration parameters to file."""
        if self.camera_matrix is None:
            print("No calibration data to save")
            return

        calibration_data = {
            'camera_matrix': self.camera_matrix.tolist(),
            'distortion_coeffs': self.distortion_coeffs.tolist(),
            'calibration_error': float(self.calibration_error),
            'checkerboard_size': self.checkerboard_size,
            'square_size': float(self.square_size),
            'num_images': len(self.objpoints)
        }

        with open(filepath, 'w') as f:
            json.dump(calibration_data, f, indent=2)

        print(f"Calibration saved to {filepath}")

    def load_calibration(self, filepath: str) -> bool:
        """Load calibration parameters from file."""
        try:
            with open(filepath, 'r') as f:
                data = json.load(f)

            self.camera_matrix = np.array(data['camera_matrix'], dtype=np.float32)
            self.distortion_coeffs = np.array(data['distortion_coeffs'], dtype=np.float32)
            self.calibration_error = data.get('calibration_error', 0.0)

            print(f"Calibration loaded from {filepath}")
            print(f"RMS error: {self.calibration_error:.4f}")
            return True

        except Exception as e:
            print(f"Error loading calibration: {e}")
            return False

    def undistort_image(self, image: np.ndarray) -> np.ndarray:
        """
        Undistort an image using calibration parameters.

        Args:
            image: Input distorted image

        Returns:
            Undistorted image
        """
        if self.camera_matrix is None or self.distortion_coeffs is None:
            print("No calibration data available")
            return image

        return cv2.undistort(image, self.camera_matrix, self.distortion_coeffs)

    def get_optimal_camera_matrix(self, image_size: Tuple[int, int], alpha: float = 1.0):
        """
        Get optimal camera matrix for undistortion.

        Args:
            image_size: (width, height) of images
            alpha: Free scaling parameter (0=no invalid pixels, 1=all pixels retained)

        Returns:
            Tuple of (optimal_camera_matrix, roi)
        """
        if self.camera_matrix is None or self.distortion_coeffs is None:
            return None, None

        optimal_matrix, roi = cv2.getOptimalNewCameraMatrix(
            self.camera_matrix, self.distortion_coeffs, image_size, alpha, image_size)

        return optimal_matrix, roi