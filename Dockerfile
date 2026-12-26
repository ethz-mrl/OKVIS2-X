# FindAnything / OKVIS2-X (no ROS): open-vocabulary mapping on Replica, with the
# evaluation of Table I. (For development and for the RealSense bring-up, see
# docker/Dockerfile.dev and docker/Dockerfile.deploy.)
#
# Prepare (submodules; three URLs in .gitmodules need an SSH key, this uses
# HTTPS instead):
#   git -c url.https://github.com/.insteadOf=git@github.com: \
#       submodule update --init --recursive
#   docker build -t okvis2x .
#   docker build -t okvis2x-data -f docker/Dockerfile.data .
#
# Fetch the public inputs (12 GB for the 8 scenes; or name some scenes) and make
# the stereo sequences (CPU, 40 GB of PNG files):
#   python3 docker/fetch_replica.py <data>/replica_src
#   docker run --rm --user $(id -u):$(id -g) -v <data>:/data okvis2x-data
#   docker run --rm --user $(id -u):$(id -g) -v <data>:/data okvis2x \
#       python3 docker/fetch_groundtruth.py /data/gt
# (If Google Drive answers "Quota exceeded", docker/make_groundtruth.py rebuilds
# similar clouds (stand-ins) in /data/gt_rebuilt from the Semantic-NeRF renderings.)
#
# Run FindAnything and the authors' evaluation (needs an NVIDIA GPU, 8 GB):
#   docker run --rm --gpus all --user $(id -u):$(id -g) -v <data>:/data okvis2x
# Accuracy of each class in the finished maps (CPU):
#   docker run --rm -v <data>:/data okvis2x python3 docker/per_class.py
FROM nvidia/cuda:12.6.3-base-ubuntu22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get -o Acquire::Retries=10 update \
 && apt-get -o Acquire::Retries=10 install -y --no-install-recommends \
      aria2 build-essential ca-certificates cmake curl git ninja-build \
      libatlas-base-dev libboost-dev libboost-filesystem-dev libeigen3-dev \
      libgeographic-dev libgoogle-glog-dev libopencv-dev libpcl-dev \
      libsuitesparse-dev libtbb-dev python3-dev python3-pip unzip \
      xauth xvfb \
 && rm -rf /var/lib/apt/lists/*
RUN apt-get -o Acquire::Retries=10 update \
 && apt-get -o Acquire::Retries=10 install -y --no-install-recommends \
      cuda-nvcc-12-6 cuda-cudart-dev-12-6 cuda-nvrtc-dev-12-6 cuda-nvtx-12-6 \
 && rm -rf /var/lib/apt/lists/*

# LibTorch: the pip wheel holds the same C++ libraries (C++11 ABI) and also
# serves the Python evaluation.
RUN pip3 install --no-cache-dir --retries 20 pip==25.2 setuptools==75.8.0 wheel==0.45.1
RUN pip3 install --no-cache-dir --retries 20 --resume-retries 50 \
      nvidia-cudnn-cu12==9.5.1.17 nvidia-cublas-cu12==12.6.4.1
RUN pip3 install --no-cache-dir --retries 20 --resume-retries 50 \
      nvidia-cusparse-cu12==12.5.4.2 nvidia-cusolver-cu12==11.7.1.2 \
      nvidia-cufft-cu12==11.3.0.4 nvidia-nccl-cu12==2.26.2
RUN pip3 install --no-cache-dir --retries 20 --resume-retries 50 \
      --index-url https://download.pytorch.org/whl/cu126 torch==2.7.1+cu126
RUN pip3 install --no-cache-dir --retries 20 --resume-retries 50 \
      numpy==1.26.4 scipy==1.13.1 pandas==2.2.3 plyfile==1.0.3 h5py==3.12.1 \
      plotly==5.24.1 opencv-python-headless==4.10.0.84 open3d-cpu==0.19.0
# CMake looks for the unversioned names of the CUDA libraries of the wheels.
RUN set -e; site=/usr/local/lib/python3.10/dist-packages/nvidia; \
    for lib in cublas/lib/libcublas cublas/lib/libcublasLt cufft/lib/libcufft \
               cusparse/lib/libcusparse cusolver/lib/libcusolver; do \
      ln -s "$(ls $site/$lib.so.* | head -n 1)" \
            "/usr/local/cuda/lib64/$(basename $lib).so"; \
    done; \
    [ -e /usr/local/cuda/lib64/libnvToolsExt.so ] \
      || ln -s /usr/local/cuda/lib64/libnvToolsExt.so.1 /usr/local/cuda/lib64/libnvToolsExt.so
ENV PATH=/usr/local/cuda/bin:$PATH \
    Torch_DIR=/usr/local/lib/python3.10/dist-packages/torch/share/cmake/Torch \
    TORCH_CUDA_ARCH_LIST="7.5;8.0;8.6;8.9"

# Pretrained networks. CMakeLists.txt accepts them when their hash is right;
# its own downloads stop after 60 to 500 s, too short for a slow connection.
WORKDIR /okvis/build
RUN printf '%s\n' \
      'https://webshare.cvg.cit.tum.de/g/srl-models/findanything/vl-vision-model.pt' \
      ' checksum=sha-256=fbd6423f00f9389a3c9ada9d5b49205ac935afcc6a32230d2c061f057e3907fa' \
      > /tmp/list \
 && aria2c -x 8 -s 8 -k 4M -m 50 --retry-wait=5 --console-log-level=warn -i /tmp/list
RUN printf '%s\n' \
      'https://webshare.cvg.cit.tum.de/g/srl-models/findanything/esam-model-original.pt' \
      ' checksum=sha-256=428d6c0409fffa6f9b5ce713ca635d22b2f4800817c1e4daed323d5c2e38735e' \
      'https://webshare.cvg.cit.tum.de/g/srl-models/findanything/esam-model-fast.pt' \
      ' checksum=sha-256=dd76bfa171b70ea580be5361c04f936051f1be5780e57e369c310c8610c24d0f' \
      > /tmp/list \
 && aria2c -x 4 -s 4 -k 4M -m 50 --retry-wait=5 --console-log-level=warn -i /tmp/list
RUN printf '%s\n' \
      'https://webshare.cvg.cit.tum.de/g/srl-models/unimatch/stereo-mix-sigma.pt' \
      ' checksum=sha-256=33e7016865560adca17e4402624abfa495d0016ea0a6fb3091c18ed73f439165' \
      'https://webshare.cvg.cit.tum.de/g/srl-models/unimatch/stereo-indoor-sigma.pt' \
      ' checksum=sha-256=75d3a68b0a18e8ff1b20ac1e4b75a094d595c57cf52482485d4e8049782fe4c8' \
      'https://webshare.cvg.cit.tum.de/g/srl-models/mvs/mvs-sigma.pt' \
      ' checksum=sha-256=1f37ee7499b1b38dfdb11208b859cf02c127e5f120e9db3ed34847ff14eb6633' \
      ' out=mvs-model.pt' \
      > /tmp/list \
 && aria2c -x 4 -s 4 -k 4M -m 50 --retry-wait=5 --console-log-level=warn -i /tmp/list

# The PyTorch headers include cublas.h, cusparse.h, ... and its libraries need
# libnvJitLink: use those of the wheels.
RUN for lib in cublas cusparse cusolver cufft; do \
      cp -rn "/usr/local/lib/python3.10/dist-packages/nvidia/$lib/include/." \
             /usr/local/cuda/include/; \
    done \
 && ls -d /usr/local/lib/python3.10/dist-packages/nvidia/*/lib > /etc/ld.so.conf.d/nvidia-wheels.conf \
 && ldconfig

# Evaluation helpers at the commits of eval/findanything/setup_eval_dependencies.sh
RUN git clone -q https://github.com/concept-graphs/concept-graphs.git /opt/eval/conceptgraphs \
 && git -C /opt/eval/conceptgraphs checkout -q 93277a02bd89171f8121e84203121cf7af9ebb5d \
 && git clone -q https://github.com/krrish94/chamferdist.git /opt/chamferdist \
 && git -C /opt/chamferdist checkout -q ee753899b583bdc06bd2505dc162fd54ba0c6c5b \
 && cd /opt/chamferdist \
 && FORCE_CUDA=1 CUDA_HOME=/usr/local/cuda MAX_JOBS=2 \
    pip3 install --no-cache-dir --no-build-isolation . \
 && rm -rf /opt/chamferdist

# FindAnything
WORKDIR /okvis
COPY CMakeLists.txt package.xml LICENSE ./
COPY cmake cmake
COPY external external
COPY supereight2 supereight2
COPY resources resources
COPY okvis_apps okvis_apps
COPY okvis_ceres okvis_ceres
COPY okvis_common okvis_common
COPY okvis_cv okvis_cv
COPY okvis_deep_learning okvis_deep_learning
COPY okvis_frontend okvis_frontend
COPY okvis_kinematics okvis_kinematics
COPY okvis_mapping okvis_mapping
COPY okvis_multisensor_processing okvis_multisensor_processing
COPY okvis_ros2 okvis_ros2
COPY okvis_time okvis_time
COPY okvis_timing okvis_timing
COPY okvis_util okvis_util
ARG JOBS=2
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_ROS2=OFF \
      -DHAVE_LIBREALSENSE=OFF -DUSE_NN=ON -DUSE_GPU=ON -DUSE_COLIDMAP=ON \
 && cmake --build build -j "$JOBS" --target okvis_deep_learning
RUN cmake --build build -j "$JOBS" --target \
      okvis2x_app_language_synchronous okvis2x_app_synchronous okvis_app_synchronous

COPY config config
COPY eval eval
COPY docker docker
RUN unzip -q eval/findanything/text_queries.zip -d /opt/eval

RUN useradd --create-home demo
USER demo
ENV HOME=/tmp OMP_NUM_THREADS=2 PYTHONPATH=/opt/eval
CMD ["python3", "docker/run_demo.py"]
