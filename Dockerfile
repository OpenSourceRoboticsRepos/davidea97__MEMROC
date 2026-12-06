# MEMROC (IROS 2024) - Multi-Eye to Mobile RObot Calibration, replication image.
#
# The authors' synthetic/real dataset (Google Drive) is access-restricted, so the
# demo generates a synthetic dataset in the same format (3 front-facing cameras on a
# mobile robot, 5x4 checkerboard with 10 cm squares, planar odometry, per-camera
# point clouds with the ground) with known ground truth, runs MEMROC and Joint-MEMROC,
# and reports camera-to-robot / camera-to-camera errors (plus an OpenCV hand-eye baseline).
#
# Build:
#   docker build --progress=plain -t osrr/davidea97__memroc:demo .
# Run the default demo (CPU only, headless, ~1-3 min):
#   docker run --rm --cpus=3 --name osrr_memroc osrr/davidea97__memroc:demo
# Full sweep (image count 10/25/50/100, odometry noise lambda 0/5/10):
#   docker run --rm --cpus=3 --name osrr_memroc osrr/davidea97__memroc:demo /opt/memroc/docker/run_demo.sh sweep
# Run on your own data in the MEMROC layout (see README):
#   docker run --rm --cpus=3 -v <data>:/data osrr/davidea97__memroc:demo /opt/memroc/build/MEMROC /data/<sequence>/
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git \
        libceres-dev libeigen3-dev libopencv-dev libpcl-dev libyaml-cpp-dev bc \
        python3 python3-numpy python3-opencv python3-yaml \
    && rm -rf /var/lib/apt/lists/*

ENV OMP_NUM_THREADS=3
WORKDIR /opt/memroc
COPY CMakeLists.txt ./
COPY include ./include
COPY src ./src
# Upstream hard-codes options.num_threads = 20 for Ceres; cap it (env MEMROC_THREADS, default 3)
# on the copy inside the image only.
# Ubuntu 22.04 PCL 1.12 headers need the VTK include dir, which upstream CMakeLists does not add.
RUN ls -d /usr/include/vtk-9.1 && sed -i 's/options.num_threads = 20;/options.num_threads = (getenv("MEMROC_THREADS") ? atoi(getenv("MEMROC_THREADS")) : 3);/' \
        src/MobileHandEyeCalibrator.cpp \
    && grep -c 'MEMROC_THREADS' src/MobileHandEyeCalibrator.cpp \
    && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-I/usr/include/vtk-9.1" && make -j3
COPY docker ./docker
RUN chmod +x docker/*.sh
CMD ["/opt/memroc/docker/run_demo.sh"]
