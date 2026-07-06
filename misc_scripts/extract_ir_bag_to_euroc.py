#!/usr/bin/env python3

import os
import sys
import rosbag
import cv2
import numpy as np

if len(sys.argv) != 3:
    print("Usage: python3 extract_ir_bag_to_euroc.py BAG_PATH OUT_DIR")
    sys.exit(1)

bag_path = os.path.expanduser(sys.argv[1])
out_dir = os.path.expanduser(sys.argv[2])

image_topic = "/usb_cam/image_raw"
imu_topic = "/imu/data"

cam_data_dir = os.path.join(out_dir, "mav0", "cam0", "data")
imu_dir = os.path.join(out_dir, "mav0", "imu0")

os.makedirs(cam_data_dir, exist_ok=True)
os.makedirs(imu_dir, exist_ok=True)

timestamps_path = os.path.join(out_dir, "timestamps.txt")
cam_csv_path = os.path.join(out_dir, "mav0", "cam0", "data.csv")
imu_csv_path = os.path.join(imu_dir, "data.csv")

image_count = 0
imu_count = 0

with rosbag.Bag(bag_path, "r") as bag, \
     open(timestamps_path, "w") as ts_file, \
     open(cam_csv_path, "w") as cam_csv, \
     open(imu_csv_path, "w") as imu_csv:

    cam_csv.write("#timestamp [ns],filename\n")
    imu_csv.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],")
    imu_csv.write("a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")

    for topic, msg, t in bag.read_messages(topics=[image_topic, imu_topic]):

        if topic == image_topic:
            stamp = msg.header.stamp if msg.header.stamp.to_nsec() != 0 else t
            ns = stamp.to_nsec()

            h = msg.height
            w = msg.width
            enc = msg.encoding.lower()
            step = msg.step

            raw = np.frombuffer(msg.data, dtype=np.uint8)

            if enc == "rgb8":
                row = raw.reshape(h, step)
                img = row[:, :w * 3].reshape(h, w, 3)
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

            elif enc == "bgr8":
                row = raw.reshape(h, step)
                img = row[:, :w * 3].reshape(h, w, 3)

            elif enc == "mono8":
                row = raw.reshape(h, step)
                img = row[:, :w]

            else:
                print(f"Unsupported image encoding: {msg.encoding}")
                continue

            filename = f"{ns}.png"
            out_img_path = os.path.join(cam_data_dir, filename)

            cv2.imwrite(out_img_path, img)

            ts_file.write(f"{ns}\n")
            cam_csv.write(f"{ns},{filename}\n")

            image_count += 1

        elif topic == imu_topic:
            stamp = msg.header.stamp if msg.header.stamp.to_nsec() != 0 else t
            ns = stamp.to_nsec()

            gx = msg.angular_velocity.x
            gy = msg.angular_velocity.y
            gz = msg.angular_velocity.z

            ax = msg.linear_acceleration.x
            ay = msg.linear_acceleration.y
            az = msg.linear_acceleration.z

            imu_csv.write(f"{ns},{gx},{gy},{gz},{ax},{ay},{az}\n")
            imu_count += 1

print("Done.")
print(f"Images saved: {image_count}")
print(f"IMU rows saved: {imu_count}")
print(f"Output folder: {out_dir}")
print(f"Timestamps file: {timestamps_path}")
