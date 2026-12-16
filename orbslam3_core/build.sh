#!/usr/bin/env bash
set -e

# Start Modify
# Always build from the directory containing this script.
cd "$(dirname "$0")"
# End Modify

# Start Modify
# cv_bridge (ROS 2 Humble) is built against the system OpenCV 4.5.x in /usr.
# ORB-SLAM3 must use the same OpenCV to avoid an ABI mismatch when cv::Mat
# crosses the library boundary.
OPENCV_DIR_HINT=/usr/lib/x86_64-linux-gnu/cmake/opencv4
if [ ! -f "${OPENCV_DIR_HINT}/OpenCVConfig.cmake" ]; then
  OPENCV_DIR_HINT=""
fi
OPENCV_CMAKE_ARG=""
if [ -n "${OPENCV_DIR_HINT}" ]; then
  OPENCV_CMAKE_ARG="-DOpenCV_DIR=${OPENCV_DIR_HINT}"
fi
# End Modify

echo "Configuring and building Thirdparty/DBoW2 ..."

cd Thirdparty/DBoW2
mkdir -p build
cd build
# Start Modify
cmake .. -DCMAKE_BUILD_TYPE=Release ${OPENCV_CMAKE_ARG}
# End Modify
make -j

cd ../../g2o

echo "Configuring and building Thirdparty/g2o ..."

mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j

cd ../../Sophus

echo "Configuring and building Thirdparty/Sophus ..."

mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j

cd ../../../

echo "Uncompress vocabulary ..."

cd Vocabulary
# Start Modify
# This branch vendors the extracted ORBvoc.txt (gitignored) instead of the
# tarball, so only untar when the vocabulary is not present yet.
if [ ! -f ORBvoc.txt ] && [ -f ORBvoc.txt.tar.gz ]; then
  tar -xf ORBvoc.txt.tar.gz
fi
# End Modify
cd ..

echo "Configuring and building ORB_SLAM3 ..."

mkdir -p build
cd build
# Start Modify
cmake .. -DCMAKE_BUILD_TYPE=Release ${OPENCV_CMAKE_ARG}
# Build only the core shared library; the ROS 2 wrapper does not need the
# example executables, so skip them to keep the build fast.
make -j4 ORB_SLAM3
# End Modify
