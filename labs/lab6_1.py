"""
Lab 6 Part 1: AprilTag Detection and Pose Estimation Test Script
Tests the integration of RealSense camera with AprilTag detection and pose estimation.
"""

import sys
import os

# Add the shared robot and vision modules to the PYTHONPATH
sys.path.append(os.path.join(os.path.dirname(__file__), '../pick_and_place'))
sys.path.append(os.path.join(os.path.dirname(__file__), '../pick_and_place/classes'))

# Required imports
import numpy as np
import cv2
#import lab6_prelab as pre
from Realsense import Realsense
from AprilTags import AprilTags

def main():
    try:
        # Initialize RealSense camera
        rs = Realsense()
        intrinsics = rs.get_intrinsics()
        
        # Initialize AprilTag detector
        at = AprilTags()
        
        # Tag size in millimeters (measure your actual tag size)
        TAG_SIZE = 40.0  # Adjust this to match your tag size
        
        # Counter for controlling print frequency
        counter = 0
        
        while True:
            counter += 1
            # 1. Get color frame from RealSense camera
            color_frame, _ = rs.get_frames()
            
            # 2. Detect AprilTags in the frame
            tags = at.detect_tags(color_frame)
            
            # 3. For each detected tag:
            #    - Draw tag detection on image
            #    - Get pose estimation using get_tag_pose()
            #    - Print every 10 frames:
            #      * Tag ID
            #      * Distance
            #      * Orientation (roll, pitch, yaw)
            #      * Position (x, y, z)
            # YOUR CODE HERE
            for tag in tags:
                at.draw_tags(color_frame, tag)
                R_and_t = at.get_tag_pose(tag.corners, intrinsics, TAG_SIZE)
                t = R_and_t[1]
                R = R_and_t[0]
                distance = np.linalg.norm(t)
                orientation = cv2.RQDecomp3x3(R)[0]
                if counter%10 == 0:                
                    print("Tag ID:", tag.tag_id)
                    print("Distance (in mm):", distance)
                    print("Orientation angles (in degrees):")
                    print(orientation)
                    print("XYZ Coordinates (in mm):")
                    print(t[:3])

            # 4. Display the image
            # YOUR CODE HERE
            cv2.imshow('Image', color_frame)
            # Exit when 'q' is pressed
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
              
    finally:
        # Cleanup
        rs.stop()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()