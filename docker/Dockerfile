FROM nvidia/cuda:12.8.1-cudnn-devel-ubuntu22.04
LABEL maintainer="Pallab Maji <pallab.maji@gahanai.com>"

ENV DEBIAN_FRONTEND=noninteractive

# Install basic utilities and build tools
RUN apt-get update && apt-get install -y \
    locales \
    curl \
    gnupg2 \
    lsb-release \
    build-essential \
    cmake \
    git \
    wget \
    unzip \
    yasm \
    pkg-config \
    libswscale-dev \
    libtbb2 \
    libtbb-dev \
    libjpeg-dev \
    libpng-dev \
    libtiff-dev \
    libavformat-dev \
    libpq-dev \
    python3-pip \
    python3-dev \
    python3-venv \
    software-properties-common \
    # GUI support libraries for OpenCV
    libgtk-3-dev \
    libgtk2.0-dev \
    libgtkglext1-dev \
    libvtk9-dev \
    libgl1-mesa-glx \
    libglu1-mesa-dev \
    freeglut3-dev \
    mesa-utils \
    x11-apps \
    libxcb-xinerama0 \
    && rm -rf /var/lib/apt/lists/*

# Set locale
RUN locale-gen en_US en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
ENV LANG=en_US.UTF-8

# Install ROS 2 Humble
RUN add-apt-repository universe && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null && \
    apt-get update && apt-get install -y \
    ros-humble-desktop-full \
    ros-humble-perception-pcl \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-rosbag2-storage-mcap \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Install Python packages
# ouster-sdk: Ouster Lidar
# scikit-image, pandas, numpy: Data processing
RUN pip3 install --no-cache-dir \
    numpy \
    scipy \
    matplotlib \
    pandas \
    scikit-image \
    ouster-sdk \
    open3d

# Build OpenCV with CUDA support
# This step can take a significant amount of time
ARG OPENCV_VERSION=4.10.0
WORKDIR /tmp
RUN wget -O opencv.zip https://github.com/opencv/opencv/archive/${OPENCV_VERSION}.zip && \
    wget -O opencv_contrib.zip https://github.com/opencv/opencv_contrib/archive/${OPENCV_VERSION}.zip && \
    unzip opencv.zip && \
    unzip opencv_contrib.zip && \
    mkdir -p opencv-${OPENCV_VERSION}/build && \
    cd opencv-${OPENCV_VERSION}/build && \
    cmake -D CMAKE_BUILD_TYPE=RELEASE \
        -D CMAKE_INSTALL_PREFIX=/usr/local \
        -D OPENCV_EXTRA_MODULES_PATH=../../opencv_contrib-${OPENCV_VERSION}/modules \
        -D WITH_CUDA=ON \
        -D WITH_CUDNN=ON \
        -D OPENCV_DNN_CUDA=ON \
        -D WITH_CUBLAS=1 \
        -D ENABLE_FAST_MATH=1 \
        -D CUDA_FAST_MATH=1 \
        # Adjust CUDA_ARCH_BIN for your specific GPU architecture if needed. 
        # 7.5=Turing, 8.0=Ampere, 8.6=Ampere(GeForce), 8.9=Ada
        -D CUDA_ARCH_BIN=7.5,8.0,8.6,8.9 \
        -D WITH_TBB=ON \
        # Enable GUI support
        -D WITH_GTK=ON \
        -D WITH_GTK_2_X=ON \
        -D WITH_OPENGL=ON \
        -D WITH_VTK=ON \
        # Python bindings
        -D BUILD_opencv_python3=ON \
        -D HAVE_opencv_python3=ON \
        -D PYTHON3_EXECUTABLE=$(which python3) \
        -D PYTHON3_NUMPY_INCLUDE_DIRS=$(python3 -c "import numpy; print(numpy.get_include())") \
        -D BUILD_EXAMPLES=OFF \
        -D BUILD_TESTS=OFF \
        -D BUILD_PERF_TESTS=OFF \
        .. && \
    make -j$(nproc) && \
    make install && \
    ldconfig && \
    cd /tmp && \
    rm -rf opencv*

RUN pip install --upgrade pip "setuptools<80" wheel "numpy<2"

# Source ROS setup
ENV SHELL=/bin/bash
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc

# Note: For GUI applications (OpenCV imshow, Open3D visualization):
# - Ensure X11 forwarding is enabled (run_docker.sh handles this)
# - Run: xhost +local:docker (before starting container)
# - Environment variables DISPLAY and QT_X11_NO_MITSHM=1 must be set
# - Volume mount: -v /tmp/.X11-unix:/tmp/.X11-unix

WORKDIR /workspace

CMD ["/bin/bash"]
