#!/usr/bin/env python3
"""Emit an optional ROS 1 FAST-LIVO2 patch for unfiltered, acquisition-stamped world clouds."""
from argparse import ArgumentParser
from difflib import unified_diff
from pathlib import Path
import sys


def patch(text):
    replacements = [
        (
            "void LIVMapper::initializeSubscribersAndPublishers(",
            "namespace { ros::Publisher meic_cloud_unfiltered; }\n\n"
            "void LIVMapper::initializeSubscribersAndPublishers(",
        ),
        (
            '  pubLaserCloudFullRes = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100);',
            '  pubLaserCloudFullRes = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100);\n'
            '  meic_cloud_unfiltered = nh.advertise<sensor_msgs::PointCloud2>("/meic/cloud_unfiltered", 4);',
        ),
        (
            "  *pcl_w_wait_pub = *laserCloudWorld;",
            "  if (meic_cloud_unfiltered.getNumSubscribers() > 0)\n"
            "  {\n"
            "    sensor_msgs::PointCloud2 cloud;\n"
            "    pcl::toROSMsg(*laserCloudWorld, cloud);\n"
            '    cloud.header.frame_id = "camera_init";\n'
            "    cloud.header.stamp.fromSec(LidarMeasures.last_lio_update_time);\n"
            "    meic_cloud_unfiltered.publish(cloud);\n"
            "  }\n"
            "  *pcl_w_wait_pub = *laserCloudWorld;",
        ),
        (
            "  odomAftMapped.header.stamp = ros::Time::now(); //.ros::Time()fromSec(last_timestamp_lidar);",
            "  odomAftMapped.header.stamp.fromSec(LidarMeasures.last_lio_update_time);",
        ),
    ]
    for old, new in replacements:
        if text.count(old) != 1 or new in text:
            raise ValueError("Unsupported or already patched FAST-LIVO2 source. Use a clean compatible checkout.")
        text = text.replace(old, new, 1)
    return text


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    args = parser.parse_args()
    path = "src/LIVMapper.cpp"
    try:
        original = (args.checkout / path).read_text(encoding="utf-8")
        result = patch(original)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    sys.stdout.writelines(unified_diff(
        original.splitlines(keepends=True), result.splitlines(keepends=True),
        f"a/{path}", f"b/{path}"))


if __name__ == "__main__":
    main()
