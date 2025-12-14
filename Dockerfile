FROM ubuntu:18.04

WORKDIR /workspace

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    python3.7 \
    python3-pip \
    libgl1 \
    libglib2.0-0 \
    libsdl2-2.0-0 \
    libjpeg8 \
    libtiff5 \
    libpng16-16 \
    wget \
    unzip \
    && rm -rf /var/lib/apt/lists/*

RUN python3.7 -m pip install --upgrade pip
RUN python3.7 -m pip install numpy pygame==2.1.3 opencv-python

ENV PYTHONPATH=/workspace/carla-0.9.15-py3.7-linux-x86_64.egg

CMD ["bash"]
