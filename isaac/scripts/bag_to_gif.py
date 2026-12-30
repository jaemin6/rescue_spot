"""녹화한 LiDAR 점이 쌓이며 건물이 드러나는 GIF를 만든다.

사용법: 먼저 위치 추정을 채점하며 추정한 위치를 저장한다 (docs/03_slam.md 9절).
    source /opt/ros/humble/setup.bash
    python3 bag_to_gif.py <녹화 폴더> <추정 위치.npy> <저장할 파일.gif>

점은 정답이 아니라 LiDAR가 추정한 위치에 놓는다. 다만 출발할 때의 위치와 자세는 녹화에 있는 정답에
맞춘다. LiDAR는 출발할 때 몸이 기운 것을 몰라서, 맞추지 않으면 건물 전체가 그만큼 기운다.
안이 보이도록 천장과 앞쪽 벽은 그리지 않는다.
"""

import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import rosbag2_py
from PIL import Image, ImageDraw, ImageFont
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy

WIDTH, HEIGHT = 900, 500
FPS = 12
SCANS_PER_FRAME = 7     # 스캔 20개가 1초
VOXEL = 0.06            # 쌓은 점을 이 간격으로 솎는다 (m)
LIDAR_HEIGHT = 0.20     # 몸통에서 LiDAR까지 (m)
SPAWN_HEIGHT = 0.8      # 녹화의 높이 0은 바닥에서 이만큼 위다 (m)
TURN, TILT = np.radians(-22), np.radians(38)   # 보는 방향
CENTER, SCALE = np.array([8.0, 1.5, 1.4]), 46  # 화면 가운데에 둘 곳(m)과 1 m의 화소 수
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def read_topic(bag, topic, kind):
    """녹화에서 한 토픽의 (시각, 메시지)를 차례로 꺼낸다."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next():
        msg = deserialize_message(reader.read_next()[1], kind)
        yield msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg


def match_start(bag, odom):
    """추정한 위치와 자세를 옮겨, 출발할 때가 정답과 같아지게 한다. (위치, 자세)를 돌려준다."""
    pose = min(read_topic(bag, "/ground_truth/odom", Odometry), key=lambda item: abs(item[0] - odom[0, 0]))[1].pose.pose
    p, q = pose.position, pose.orientation
    rotation = Rotation.from_quat(odom[:, 4:])
    align = Rotation.from_quat([q.x, q.y, q.z, q.w]) * rotation[0].inv()
    return align.apply(odom[:, 1:4] - odom[0, 1:4]) + [p.x, p.y, p.z + SPAWN_HEIGHT], align * rotation


def visible(p):
    """앞쪽 방과 천장을 뺀다. 1층 천장은 2.5~2.75 m, 2층은 지붕 아래까지만 그린다."""
    ceiling = (p[:, 2] > 2.45) & (p[:, 2] < 2.72) & ~((p[:, 0] > 9) & (p[:, 0] < 13.6) & (p[:, 1] > 4.1))
    return (p[:, 1] > -1.4) & (p[:, 1] < 6.3) & (p[:, 0] > -1.5) & (p[:, 0] < 18) & (p[:, 2] > -0.2) & (p[:, 2] < 4.6) & ~ceiling


def project(p):
    """3D 점을 화면 좌표와 깊이로 바꾼다. 깊이가 클수록 멀다."""
    q = p - CENTER
    x = q[:, 0] * np.cos(TURN) - q[:, 1] * np.sin(TURN)
    away = q[:, 0] * np.sin(TURN) + q[:, 1] * np.cos(TURN)
    up = q[:, 2] * np.cos(TILT) + away * np.sin(TILT)
    depth = away * np.cos(TILT) - q[:, 2] * np.sin(TILT)
    return WIDTH / 2 + SCALE * x, HEIGHT / 2 - SCALE * up, depth


def height_color(z):
    """낮으면 파랑, 높으면 노랑."""
    stops = np.array([[38, 70, 160], [30, 150, 170], [90, 190, 110], [245, 205, 70]], float)
    return np.stack([np.interp(z, [0, 1.2, 2.6, 4.0], stops[:, i]) for i in range(3)], axis=1)


def draw(cloud, scan, path, seconds, font):
    image = np.full((HEIGHT, WIDTH, 3), (14, 17, 23), np.uint8)
    x, y, depth = project(cloud)
    order = np.argsort(-depth)   # 먼 점부터 그려 가까운 점이 덮게 한다
    x, y = x[order].astype(int), y[order].astype(int)
    inside = (x >= 0) & (x < WIDTH - 1) & (y >= 0) & (y < HEIGHT - 1)
    image[y[inside], x[inside]] = height_color(cloud[order][inside, 2]) * 0.8
    x, y, _ = project(scan)      # 지금 스캔은 밝게
    x, y = x.astype(int), y.astype(int)
    inside = (x >= 0) & (x < WIDTH - 1) & (y >= 0) & (y < HEIGHT - 1)
    image[y[inside], x[inside]] = (235, 240, 245)

    picture = Image.fromarray(image)
    pen = ImageDraw.Draw(picture)
    x, y, _ = project(path)
    if len(path) > 1:
        pen.line(list(zip(x, y)), fill=(255, 90, 60), width=3)
    pen.ellipse([x[-1] - 7, y[-1] - 7, x[-1] + 7, y[-1] + 7], fill=(255, 90, 60), outline=(255, 255, 255), width=2)
    pen.text((18, 12), "LiDAR로 그리는 무너진 건물", font=font, fill=(235, 240, 245))
    pen.text((18, 40), f"{seconds:4.1f}초   Spot 높이 {path[-1, 2]:.1f} m", font=font, fill=(160, 170, 185))
    return picture


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", type=Path)
    parser.add_argument("odom", type=Path)
    parser.add_argument("gif", type=Path)
    args = parser.parse_args()

    odom = np.load(args.odom)   # 시각, 위치 3개, 자세(쿼터니언) 4개
    positions, rotations = match_start(args.bag, odom)
    font = ImageFont.truetype(FONT, 18, index=1)
    cloud, path, frames = np.empty((0, 3)), [], 0
    with tempfile.TemporaryDirectory() as folder:
        for seconds, msg in read_topic(args.bag, "/points", PointCloud2):
            i = np.abs(odom[:, 0] - seconds).argmin()
            if abs(odom[i, 0] - seconds) > 0.01:   # 위치를 구하지 못한 스캔
                continue
            points = read_points_numpy(msg, ("x", "y", "z")).astype(float)
            points = points[np.linalg.norm(points, axis=1) > 0.7]   # Spot의 몸
            position = positions[i]
            world = rotations[i].apply(points + [0, 0, LIDAR_HEIGHT]) + position
            world = world[visible(world)]
            path.append(position)
            cloud = np.concatenate([cloud, world])
            if len(path) % SCANS_PER_FRAME == 0:
                cloud = cloud[np.unique(np.round(cloud / VOXEL).astype(int), axis=0, return_index=True)[1]]
                draw(cloud, world, np.array(path), seconds, font).save(f"{folder}/{frames:04d}.png")
                frames += 1
        # 마지막 장면은 2초 머문다. 색을 64개로 줄여 파일을 작게 한다
        look = "tpad=stop_mode=clone:stop_duration=2,split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse=dither=none"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", f"{folder}/%04d.png",
                        "-filter_complex", look, str(args.gif)], check=True)
    print(f"{args.gif}: {frames}장, {args.gif.stat().st_size / 1e6:.1f} MB")


main()
